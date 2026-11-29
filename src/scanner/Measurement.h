#pragma once

#include <cmath>
#include <limits>
#include <ostream>
#include <string>

#include <glm/glm.hpp>

#include <util/PrintUtils.h>

/**
 * @brief Class representing a measurement
 */
class Measurement
{

public:
  // ***  ATTRIBUTES  *** //
  // ******************** //
  /**
   * @brief Identifier of the device which generated the measurement
   */
  std::string devId;
  /**
   * @brief The index of the scanning device which generated the measurement
   */
  std::size_t devIdx;
  /**
   * @brief ID of hit object
   */
  std::string hitObjectId;
  /**
   * @biref Point position
   */
  glm::dvec3 position = glm::dvec3(0, 0, 0);
  /**
   * @brief Beam director vector
   */
  glm::dvec3 beamDirection = glm::dvec3(0, 0, 0);
  /**
   * @brief Beam origin
   */
  glm::dvec3 beamOrigin = glm::dvec3(0, 0, 0);
  /**
   * @brief Intersection distance
   */
  double distance = 0;
  /**
   * @brief Incidence angle
   */
  double incidenceAngle = 0;
  /**
   * @brief Point intensity
   */
  double intensity = 0;
  /**
   * @brief Point amplitude in dB relative to the detection threshold
   *
   * \f[
   *  A_{dB} = 10 \log_{10} \left( \frac{I}{I_{thr}} \right)
   * \f]
   *
   * \f$I\f$ is Measurement::intensity and \f$I_{thr}\f$ is the
   * receivedEnergyMin threshold of the scanning device (same units). Detected
   * points therefore have \f$A_{dB} \geq 0\f$. If the threshold is not
   * positive, the reference falls back to 1 (i.e., dB re 1 nW).
   * @see Measurement::computeAmplitudeDb
   */
  double amplitudeDb = std::numeric_limits<double>::quiet_NaN();
  /**
   * @brief Echo width
   */
  double echo_width = 0;
  /**
   * @brief Measurement return number
   */
  int returnNumber = 0;
  /**
   * @brief Pulse return number
   */
  int pulseReturnNumber = 0;
  /**
   * @brief Full wave index
   */
  int fullwaveIndex = 0;
  /**
   * @brief Point class
   */
  int classification = 0;
  /**
   * @brief Measurement GPS time
   */
  double gpsTime;
  /**
   * @brief Current leg index (only for point cloud output in Python API)
   */
  uint16_t currentLegIndex = 65535; // Default to 65535 indicating undefined

  // ***  CONSTRUCTION / DESTRUCTION  *** //
  // ************************************ //
  /**
   * @brief Default measurement constructor
   */
  Measurement() = default;
  Measurement(const Measurement& m)
  {
    devId = m.devId;
    devIdx = m.devIdx;
    hitObjectId = m.hitObjectId;
    position = glm::dvec3(m.position);
    beamDirection = glm::dvec3(m.beamDirection);
    beamOrigin = glm::dvec3(m.beamOrigin);
    distance = m.distance;
    incidenceAngle = m.incidenceAngle;
    intensity = m.intensity;
    amplitudeDb = m.amplitudeDb;
    echo_width = m.echo_width;
    returnNumber = m.returnNumber;
    pulseReturnNumber = m.pulseReturnNumber;
    fullwaveIndex = m.fullwaveIndex;
    classification = m.classification;
    gpsTime = m.gpsTime;
    currentLegIndex = m.currentLegIndex;
  }
  virtual ~Measurement() = default;

  // ***  U T I L S  *** //
  // ******************* //
  /**
   * @brief Convert an amplitude to dB relative to a reference amplitude
   * @param amplitude The amplitude (e.g., Measurement::intensity)
   * @param reference The reference amplitude (e.g., detection threshold).
   *  Non-positive or non-finite references fall back to 1.
   * @return \f$10 \log_{10}(amplitude / reference)\f$, or NaN if the
   *  amplitude is not positive
   */
  static double computeAmplitudeDb(double const amplitude,
                                   double const reference)
  {
    if (!(amplitude > 0.0))
      return std::numeric_limits<double>::quiet_NaN();
    double const ref =
      (reference > 0.0 && std::isfinite(reference)) ? reference : 1.0;
    return 10.0 * std::log10(amplitude / ref);
  }

  // ***  O P E R A T O R S  *** //
  // *************************** //
  friend std::ostream& operator<<(std::ostream& out, Measurement& m)
  {
    out << m.hitObjectId << "," << m.position << "," << m.beamDirection << ","
        << m.beamOrigin << "," << m.distance << "," << m.incidenceAngle << ","
        << m.intensity << "," << m.echo_width << "," << m.returnNumber << ","
        << m.pulseReturnNumber << "," << m.fullwaveIndex << ","
        << m.classification << "," << m.gpsTime;
    return out;
  }
};
