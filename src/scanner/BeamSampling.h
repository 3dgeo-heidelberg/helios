#pragma once

#include <maths/Rotation.h>
#include <optional>
#include <string>
#include <variant>
#include <vector>

enum class BeamSamplingMethod
{
  Polar,
  Cartesian
};
std::string
toString(BeamSamplingMethod method);
BeamSamplingMethod
parseBeamSamplingMethod(std::string const& value);

/** Normalize a finite beam rotation to [0, 2*pi), including positive zero. */
double
normalizeBeamRotation(double radians);

// Radii are measured at referencePosition_m. A missing axis is inferred.
struct BeamOriginShift
{
  bool enabled = false;
  double referencePosition_m = 0.0;
  std::optional<double> radiusX_m, radiusY_m;
  double apexDepth(double divergenceX_rad, double divergenceY_rad) const;
};

struct BeamGeometry
{
  double divergenceX_rad; // Full divergence angles.
  double divergenceY_rad;
  double rotation_rad = 0.0; // Positive rotation moves local right toward up.
  double apexDepth_m = 0.0;  // Distance behind the physical emitter.
};

struct BeamSamplingSettings
{
  BeamSamplingMethod method = BeamSamplingMethod::Polar;
  int quality = 3;
  double cutoff = 2.0;
  void validate() const;
};

struct BeamSamplingKey
{
  BeamGeometry beam;
  BeamSamplingSettings settings;
  bool operator==(BeamSamplingKey const& other) const
  {
    /* Every input affecting geometry or power shares belongs to the cache key.
     */
    return beam.divergenceX_rad == other.beam.divergenceX_rad &&
           beam.divergenceY_rad == other.beam.divergenceY_rad &&
           beam.rotation_rad == other.beam.rotation_rad &&
           beam.apexDepth_m == other.beam.apexDepth_m &&
           settings.method == other.settings.method &&
           settings.quality == other.settings.quality &&
           settings.cutoff == other.settings.cutoff;
  }
};

struct PolarCell
{
  double rho;
  double innerRho;
  double outerRho;
};

// Bounds and sample coordinates in normalized transverse slopes.
struct CartesianCell
{
  double u, v;
  double uMin, uMax, vMin, vMax;
};

using SubrayCell = std::variant<PolarCell, CartesianCell>;
struct Subray
{
  Rotation rotation;
  double angle_rad;
  // Fraction of whole-beam Gaussian power, without renormalization.
  double share;
  double areaFactor; // Transverse patch area per squared axial distance from
                     // the apex.
  SubrayCell cell;
  glm::dvec3 launchOffset_m{ 0.0 }; // In the emitter plane, in local axes.
};

std::vector<Subray>
makeSubrayPattern(BeamGeometry const& beam,
                  BeamSamplingSettings const& settings);
