#include <maths/EnergyModel.h>
#include <maths/MathConstants.h>
#include <scanner/ScanningDevice.h>
#include <util/HeliosException.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <maths/ModifiedPhong.h>

namespace {
// Angular reflectance response, including incidence cosine where applicable.
double
computeAngularReflectance(Material const& mat, double incidenceCosine)
{
  mat.validate();
  if (!std::isfinite(mat.reflectance))
    throw std::invalid_argument("Material reflectance must be resolved");
  if (!std::isfinite(incidenceCosine) || std::abs(incidenceCosine) > 1.0)
    throw std::invalid_argument("Incidence cosine must be in [-1, 1]");
  if (mat.isDirectionIndependent)
    return mat.reflectance;
  double const c = std::abs(incidenceCosine);
  return modifiedPhongBrdf(mat, 2.0 * c * c - 1.0) * c;
}

double
computeAtmosphericTransmission(double targetRange_m, double extinction_per_m)
{
  return std::exp(-2.0 * targetRange_m * extinction_per_m);
}
#if DATA_ANALYTICS >= 2
double
computeCrossSection(double angularReflectance, double area_m2)
{
  return PI_4 * angularReflectance * area_m2;
}
#endif
// Slant distance from the virtual apex to the forward intersection of the
// subray with a sphere centered on the physical emitter.
double
apexRange(Subray const& ray, double depth, double range)
{
  if (depth == 0)
    return range;
  double const launchRadius =
    std::hypot(ray.launchOffset_m.x, ray.launchOffset_m.z);
  // The caller and this calculation can round the same norm differently.
  double const tolerance =
    4 * std::numeric_limits<double>::epsilon() * launchRadius;
  if (!std::isfinite(range) || range < 0 || launchRadius - range > tolerance)
    throw std::invalid_argument(
      "Target range does not reach the subray launch point");
  range = std::max(range, launchRadius);
  if (launchRadius == 0)
    return depth + range;
  // The emitter's perpendicular distance to the subray line is depth *
  // sin(angle). Use the forward intersection with the sphere of radius range.
  double const perpendicular = depth * std::sin(ray.angle_rad);
  double const ratio = std::min(1.0, perpendicular / range);
  return depth * std::cos(ray.angle_rad) +
         range * std::sqrt((1.0 - ratio) * (1.0 + ratio));
}

}

EnergyModel::EnergyModel(ScanningDevice const& device)
  : sd(device)
{
}

double
EnergyModel::computeReceivedPower(
  double incidenceCosine,
  double targetRange,
  Material const& mat,
  std::size_t subrayIndex
#if DATA_ANALYTICS >= 2
  ,
  std::vector<std::vector<double>>& radiometryRecords
#endif
) const
{
  return sd.pulseAmplitude_W * computePowerRatio(incidenceCosine,
                                                 targetRange,
                                                 mat,
                                                 subrayIndex
#if DATA_ANALYTICS >= 2
                                                 ,
                                                 radiometryRecords
#endif
                               );
}

double
EnergyModel::computePowerRatio(
  double incidenceCosine,
  double targetRange,
  Material const& mat,
  std::size_t subrayIndex
#if DATA_ANALYTICS >= 2
  ,
  std::vector<std::vector<double>>& radiometryRecords
#endif
) const
{
  double const rangeSquared = targetRange * targetRange;
  double const share = sd.getSubrays().at(subrayIndex).share;
  double const angularReflectance =
    computeAngularReflectance(mat, incidenceCosine);
  double const atmosphere =
    computeAtmosphericTransmission(targetRange, sd.atmosphericExtinction);
  // sigma = 4*pi*angularReflectance*A cancels A in the extended-target
  // equation.
  double const powerRatio = PI * share * sd.cached_Dr2 * sd.efficiency *
                            atmosphere * angularReflectance /
                            (4.0 * rangeSquared);
#if DATA_ANALYTICS >= 2
  double const area = computeTargetArea(targetRange, subrayIndex);
  radiometryRecords.emplace_back(13, std::numeric_limits<double>::quiet_NaN());
  auto& record = radiometryRecords.back();
  auto const& subray = sd.getSubrays().at(subrayIndex);
  record[6] = apexRange(subray, sd.getApexDepth(), targetRange) *
              std::sin(subray.angle_rad);
  record[3] = std::acos(incidenceCosine);
  record[4] = targetRange;
  record[5] = area;
  record[7] = angularReflectance;
  record[8] = computeCrossSection(angularReflectance, area);
  record[9] = sd.pulseAmplitude_W * powerRatio;
  record[10] = 0;
  record[11] = sd.pulseAmplitude_W * share;
  record[12] = subrayIndex;
#endif
  return powerRatio;
}

double
EnergyModel::computeEmittedPower(std::size_t subrayIndex) const
{
  return sd.pulseAmplitude_W * sd.getSubrays().at(subrayIndex).share;
}

double
EnergyModel::computeTargetArea(double targetRange_m,
                               std::size_t subrayIndex) const
{
  auto const& subray = sd.getSubrays().at(subrayIndex);
  double const cosine = std::cos(subray.angle_rad);
  // Convert the emitter-centered range to apex distance. The cosine projects
  // that distance onto the beam axis, where the patch area grows quadratically.
  double const distance = apexRange(subray, sd.getApexDepth(), targetRange_m);
  return subray.areaFactor * distance * distance * cosine * cosine;
}
