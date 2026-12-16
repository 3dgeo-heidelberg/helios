#include <algorithm>
#include <cctype>
#include <cmath>
#include <fstream>
#include <iterator>
#include <limits>
#include <map>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <boost/lexical_cast.hpp>
#include <logger_core.hpp>

#include "MaterialsFileReader.h"

namespace {

using Tokens = std::vector<std::string>;

std::optional<double>
weight(std::string const& token)
{
  double value;
  if (boost::conversion::try_lexical_convert(token, value) &&
      std::isfinite(value) && value >= 0 && value <= 1)
    return value;
  return std::nullopt;
}

std::optional<double>
redChannel(Tokens const& property)
{
  // Wavefront supports a single grey value or a complete RGB triple.
  if (property.size() != 2 && property.size() != 4)
    return std::nullopt;
  for (size_t i = 2; i < property.size(); ++i) {
    double component;
    if (!boost::conversion::try_lexical_convert(property[i], component) ||
        !std::isfinite(component))
      return std::nullopt;
  }
  return weight(property[1]);
}

struct Scattering
{
  std::optional<double> kd;
  std::optional<double> ks;
  Tokens diffuse;
  Tokens specular;

  double resolve(Material const& material) const
  {
    // Allow roundoff when the decimal inputs are exactly at the boundary.
    constexpr double tolerance = 1e-6 + std::numeric_limits<double>::epsilon();
    if (kd && ks && std::abs(*kd + *ks - 1.0) > tolerance) {
      std::ostringstream error;
      error << "helios_kd (" << *kd << ") and helios_ks (" << *ks
            << ") must sum to 1";
      throw std::invalid_argument(error.str());
    }
    if (ks)
      return *ks;
    if (kd)
      return 1.0 - *kd;
    if (material.isDirectionIndependent || specular.empty())
      return 0.0;

    // Defer RGB interpretation until all explicit overrides are known.
    auto const s = redChannel(specular);
    auto const d = redChannel(diffuse);
    double inferred = 0.0;
    std::ostringstream message;
    message << "Material '" << material.name << "' in '" << material.matFilePath
            << "': ";
    if (!s || (!diffuse.empty() && !d)) {
      message << "Invalid or unsupported Wavefront " << (!s ? "Ks" : "Kd")
              << " colour. Using Lambertian scattering";
    } else {
      message << "Using Wavefront red channels (Ks.R=" << *s;
      if (d)
        message << ", Kd.R=" << *d;
      message << ")";
      if (d && *d + *s == 0.0)
        message << ". Both are zero. Using Lambertian scattering";
      else
        inferred = d ? *s / (*d + *s) : *s;
    }
    message << " (kd=" << 1.0 - inferred << ", ks=" << inferred
            << "). Visible-light colours may be unsuitable for the laser "
               "wavelength. Specify helios_kd or helios_ks explicitly.";
    LOG_WARN(message.str());
    return inferred;
  }
};

} // namespace

std::map<std::string, std::shared_ptr<Material>>
MaterialsFileReader::loadMaterials(std::string filePathString)
{
  std::ifstream ifs;
  Material newMat;
  std::map<std::string, std::shared_ptr<Material>> newMats;
  Scattering scattering;
  auto finishMaterial = [&]() {
    if (newMat.matFilePath.empty())
      return;
    newMat.ks = scattering.resolve(newMat);
    newMat.validate();
    newMats[newMat.name] = std::make_shared<Material>(newMat);
  };

  LOG_DEBUG("Reading materials from .mtl file '" + filePathString + "'");
  std::string line;

  try {
    ifs = std::ifstream(filePathString, std::ifstream::binary);
    if (!ifs.is_open()) {
      std::stringstream ss;
      ss << "Failed to open materials file: " << filePathString;
      throw std::runtime_error(ss.str());
    }
    while (getline(ifs, line)) {
      std::istringstream input(line.substr(0, line.find('#')));
      Tokens lineParts{ std::istream_iterator<std::string>(input),
                        std::istream_iterator<std::string>() };
      if (lineParts.empty())
        continue;

      // ####### BEGIN Wavefront .mtl standard attributes #########
      if (lineParts[0] == "newmtl" && lineParts.size() >= 2) {
        finishMaterial();
        scattering = {};
        newMat = Material();
        newMat.matFilePath = filePathString;
        newMat.name = lineParts[1];
      } else if (lineParts[0] == "Kd") {
        scattering.diffuse = lineParts;
      } else if (lineParts[0] == "Ks") {
        scattering.specular = lineParts;
      } else if (lineParts[0] == "Ns" && lineParts.size() >= 2) {
        // Read specular exponent
        newMat.specularExponent = boost::lexical_cast<double>(lineParts[1]);
      } else if (lineParts[0] == "map_Kd" && lineParts.size() >= 2) {
        newMat.map_Kd = lineParts[1];
      }
      // ####### END Wavefront .mtl standard attributes #########

      // ######### BEGIN HELIOS-specific additions to the wavefront .mtl
      // standard #########
      else if (lineParts[0] == "helios_ks" || lineParts[0] == "helios_kd") {
        auto const& key = lineParts[0];
        if (lineParts.size() != 2)
          throw std::invalid_argument("Expected one value for " + key);
        auto const value = weight(lineParts[1]);
        if (!value)
          throw std::invalid_argument(
            key + " must be finite and in [0, 1], got " + lineParts[1]);
        if (key == "helios_ks")
          scattering.ks = value;
        else
          scattering.kd = value;
      } else if (lineParts[0] == "helios_is_direction_independent") {
        if (lineParts.size() < 2)
          throw std::invalid_argument("Missing direction-independent flag");

        auto value = lineParts[1];
        std::transform(value.begin(),
                       value.end(),
                       value.begin(),
                       [](unsigned char c) { return std::tolower(c); });

        if (value != "true" && value != "false" && value != "1" && value != "0")
          throw std::invalid_argument(
            "Invalid direction-independent flag for " + newMat.name);

        newMat.isDirectionIndependent = value == "true" || value == "1";
      } else if (lineParts[0] == "helios_reflectance" &&
                 lineParts.size() >= 2) {
        newMat.reflectance = boost::lexical_cast<double>(lineParts[1]);
      }

      else if (lineParts[0] == "helios_isGround" && lineParts.size() >= 2) {
        transform(lineParts[1].begin(),
                  lineParts[1].end(),
                  lineParts[1].begin(),
                  ::tolower);
        newMat.isGround = lineParts[1] == "true" || lineParts[1] == "1";
      }

      else if (lineParts[0] == "helios_useVertexColors" &&
               lineParts.size() >= 2) {
        newMat.useVertexColors = boost::lexical_cast<bool>(lineParts[1]);
      } else if (lineParts[0] == "helios_classification" &&
                 lineParts.size() >= 2) {
        newMat.classification = boost::lexical_cast<int>(lineParts[1]);
      } else if (lineParts[0] == "helios_spectra" && lineParts.size() >= 2) {
        newMat.spectra = lineParts[1];
      }
      // ######### END HELIOS-specific additions to the wavefront .mtl standard
      // #########
    }

    finishMaterial();
    std::stringstream ss;
    ss << newMats.size() << " material(s) loaded.";
    LOG_DEBUG(ss.str());
  } catch (std::exception& e) {
    throw std::runtime_error("Error reading materials file '" + filePathString +
                             "' (material " + newMat.name + "): " + e.what());
  }
  ifs.close();

  return newMats;
}
