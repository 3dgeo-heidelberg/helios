#pragma once

#include <filems/util/LasIntensitySettings.h>
#include <helios_version.h>

#include <glm/glm.hpp>
#include <laswriter.hpp>
#include <logger_core.hpp>

#include <memory>
#include <sstream>
#include <string>

namespace helios {
namespace filems {

/**
 * @author Alberto M. Esmoris Pena
 * @version 1.0
 * @brief Class representing the specification defining a LasWriter
 *  (not the writer itself)
 * @see filems::LasSyncFileWriter
 * @see filems::MultiLasSyncFileWriter
 */
class LasWriterSpec
{
public:
  // ***  ATTRIBUTES  *** //
  // ******************** //
  /**
   * @brief LASwriter opener. Used to instantiate LASwriter lw.
   */
  LASwriteOpener lwOpener;
  /**
   * @brief Header definition for the LAS file.
   */
  LASheader lwHeader;
  /**
   * @brief LASpoint used to build different points which shall be
   * written to LAS output file.
   */
  LASpoint lp;
  /**
   * @brief Scale factor for coordinates
   *
   * \f[
   *  X_{coord} = \left( {X_{record} \cdot X_{scale}} \right) + X_{offset}
   * \f]
   */
  double scaleFactor;
  /**
   * @brief Inverse of the scale factor
   *
   * \f[
   *  \frac{1}{\textrm{scaleFactor}}
   * \f]
   */
  double scaleFactorInverse = 0.0;
  /**
   * @brief Offset for coordinates
   *
   * \f[
   *  X_{coord} = \left( {X_{record} \cdot X_{scale}} \right) + X_{offset}
   * \f]
   */
  glm::dvec3 offset;
  LasIntensitySettings intensity;
  /**
   * @brief Index of echo width attribute in LAS header definition
   */
  I32 ewAttrIdx = -1;
  /**
   * @brief Index of full wave index attribute in LAS header definition
   */
  I32 fwiAttrIdx = -1;
  /**
   * @brief Index of hit object ID attribute in LAS header definition
   */
  I32 hoiAttrIdx = -1;
  /**
   * @brief Index of helios amplitude attribute in LAS header definition
   */
  I32 ampAttrIdx = -1;
  /**
   * @brief Echo width attribute start (LAS extra bytes format)
   */
  I32 ewAttrStart = -1;
  /**
   * @brief Full wave index attribute start (LAS extra bytes format)
   */
  I32 fwiAttrStart = -1;
  /**
   * @brief Hit object ID attribute start (LAS extra bytes format)
   */
  I32 hoiAttrStart = -1;
  /**
   * @brief Helios amplitude attribute start (LAS extra bytes format)
   */
  I32 ampAttrStart = -1;
  bool writeHitObjectClass = false;
  I32 hocAttrIdx = -1;
  I32 hocAttrStart = -1;

  // ***  CONSTRUCTION / DESTRUCTION  *** //
  // ************************************ //
  /**
   * @brief Default constructor for LasWriterSpec
   */
  LasWriterSpec() = default;
  /**
   * @brief LAS writer specification constructor
   * @param compress Specify if use compressed LAS format (LAZ) or not (pure
   *  LAS)
   * @see LasWriterSpec::scaleFactor
   * @see LasWriterSpec::ofset
   */
  explicit LasWriterSpec(const std::string& path,
                         double const scaleFactor = 0.0001,
                         glm::dvec3 const offset = glm::dvec3(0, 0, 0),
                         LasIntensitySettings intensity = {},
                         bool const writeHitObjectClass = false)
    : scaleFactor(scaleFactor)
    , offset(offset)
    , intensity(intensity)
    , writeHitObjectClass(writeHitObjectClass)
  {
  }
  /**
   * @brief Copy constructor. It must be overridden to prevent segmentation
   *  fault when copying the LAS attributes such as the LASpoint
   * @see LasWriterSpec::lp
   */
  LasWriterSpec(LasWriterSpec const& lws)
  {
    scaleFactor = lws.scaleFactor;
    scaleFactorInverse = lws.scaleFactorInverse;
    offset = lws.offset;
    intensity = lws.intensity;
    ewAttrIdx = lws.ewAttrIdx;
    fwiAttrIdx = lws.fwiAttrIdx;
    hoiAttrIdx = lws.hoiAttrIdx;
    ampAttrIdx = lws.ampAttrIdx;
    ewAttrStart = lws.ewAttrStart;
    fwiAttrStart = lws.fwiAttrStart;
    hoiAttrStart = lws.hoiAttrStart;
    ampAttrStart = lws.ampAttrStart;
    writeHitObjectClass = lws.writeHitObjectClass;
    hocAttrIdx = lws.hocAttrIdx;
    hocAttrStart = lws.hocAttrStart;
  }
  virtual ~LasWriterSpec() = default;

  // ***   C R A F T I N G   *** //
  // *************************** //
  /**
   * @brief Craft the header of the LAS File for version 1.0
   */
  void craft()
  {
    // Prepare
    std::stringstream ss;
    scaleFactorInverse = 1.0 / scaleFactor;

    // Build header
    ss << "HELIOS++V" << HELIOS_VERSION;
    std::string ssStr = ss.str();
    size_t n = ssStr.length();
    if (n > 31)
      n = 31;
    memcpy(lwHeader.generating_software, ssStr.c_str(), sizeof(char) * n);
    lwHeader.generating_software[n] = 0;
    ss.str("");
    lwHeader.version_major = U8(1);
    lwHeader.version_minor = U8(0); // las version 1.0
    time_t now = time(0);
    tm* gmtm = gmtime(&now);
    lwHeader.file_creation_day = gmtm->tm_yday;
    lwHeader.file_creation_year = 1900 + gmtm->tm_year;
    lwHeader.point_data_format = 1;
    lwHeader.point_data_record_length = 28;
    lwHeader.x_scale_factor = scaleFactor;
    lwHeader.y_scale_factor = scaleFactor;
    lwHeader.z_scale_factor = scaleFactor;
    lwHeader.x_offset = F64(offset.x);
    lwHeader.y_offset = F64(offset.y);
    lwHeader.z_offset = F64(offset.z);
    lwHeader.global_encoding = 0;
  }
  /**
   * @brief Craft the header of the LAS File for version 1.4
   */
  void craft14()
  {
    // Craft LAS 1.0 version
    craft();

    // Update Header to 1.4 specification
    lwHeader.version_minor = U8(4);

    // Update Point Data Format to support new return number / classes; see
    // LAS 1.4 specification
    lwHeader.point_data_format = 6;
    lwHeader.point_data_record_length = 30;

    // Set the byte size for LAS 1.4 header block
    lwHeader.header_size = 375;

    // Set the offset to data point byte value for LAS 1.4
    lwHeader.offset_to_point_data = 375;
  }

  // ***  EXTRA ATTRIBUTES  *** //
  // ************************** //
  /**
   * @brief Creation of extra attributes to be added to each record
   */
  void addExtraAttributes()
  {
    I32 ewType = 9;  // double
    I32 fwiType = 5; // int
    I32 hoiType = 5; // int
    I32 ampType = 9; // double
    LASattribute ewAttr(ewType, "echo_width", "Helios++ echo width");
    LASattribute fwiAttr(fwiType, "fullwaveIndex", "Helios++ fullwave index");
    LASattribute hoiAttr(hoiType, "hitObjectId", "Helios++ hit object ID");
    LASattribute ampAttr(
      ampType, "heliosAmplitude", "Received peak power (nW)");
    ewAttrIdx = lwHeader.add_attribute(ewAttr);
    fwiAttrIdx = lwHeader.add_attribute(fwiAttr);
    hoiAttrIdx = lwHeader.add_attribute(hoiAttr);
    ampAttrIdx = lwHeader.add_attribute(ampAttr);
    if (writeHitObjectClass) {
      LASattribute hocAttr(
        LAS_ATTRIBUTE_U16, "hitObjectClass", "Helios++ hit object class");
      hocAttrIdx = lwHeader.add_attribute(hocAttr);
      if (hocAttrIdx < 0)
        throw std::runtime_error("Cannot add LAS hitObjectClass attribute");
    }
    if (ampAttrIdx < 0 || ewAttrIdx < 0 || fwiAttrIdx < 0 || hoiAttrIdx < 0)
      throw std::runtime_error("Cannot add LAS extra attributes");

    lwHeader.update_extra_bytes_vlr();
    lwHeader.point_data_record_length += lwHeader.get_attributes_size();
    ewAttrStart = lwHeader.get_attribute_start(ewAttrIdx);
    fwiAttrStart = lwHeader.get_attribute_start(fwiAttrIdx);
    hoiAttrStart = lwHeader.get_attribute_start(hoiAttrIdx);
    ampAttrStart = lwHeader.get_attribute_start(ampAttrIdx);

    if (writeHitObjectClass)
      hocAttrStart = lwHeader.get_attribute_start(hocAttrIdx);

    auto const json = intensity.metadata();
    auto data = std::make_unique<U8[]>(json.size());
    std::copy(json.begin(), json.end(), data.get());
    // LASheader takes ownership of the VLR data.
    lwHeader.add_vlr("HELIOS++",
                     1,
                     static_cast<U16>(json.size()),
                     data.release(),
                     false,
                     "LAS intensity encoding");
  }

  // ***  INIT LAS POINT  *** //
  // ************************ //
  /**
   * @brief Initialize the LAS point structure with data from header
   */
  void initLASPoint()
  {
    lp.init(&lwHeader,
            lwHeader.point_data_format,
            lwHeader.point_data_record_length,
            0);
  }

  // ***  MAKE WRITER  *** //
  // ********************* //
  /**
   * @brief Build a LAS writer from this specification
   * @return Built LAS writer from current state of specification
   */
  std::shared_ptr<LASwriter> makeWriter(std::string const& path,
                                        bool const compress)
  {
    // Create LAS writer from specification
    lwOpener.set_file_name(path.c_str());
    if (compress)
      lwOpener.set_format(LAS_TOOLS_FORMAT_LAZ);
    else
      lwOpener.set_format(LAS_TOOLS_FORMAT_LAS);
    return std::shared_ptr<LASwriter>(lwOpener.open(&lwHeader));
  }

  // ***  F I N I S H   *** //
  // ********************** //
  /**
   * @brief Remove and release everything that has been initialized in the
   *  process of building the writer from the specification
   * @see filems::LasSyncFileWriter::finish
   */
  void finish()
  {
    // Removing an attribute shifts the remaining indices.
    if (hocAttrIdx >= 0)
      lwHeader.remove_attribute(hocAttrIdx);
    lwHeader.remove_attribute(ampAttrIdx);
    lwHeader.remove_attribute(hoiAttrIdx);
    lwHeader.remove_attribute(fwiAttrIdx);
    lwHeader.remove_attribute(ewAttrIdx);
  }
};

}
}
