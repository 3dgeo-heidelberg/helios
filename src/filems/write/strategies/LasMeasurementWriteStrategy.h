#pragma once

#include <filems/write/strategies/WriteStrategy.h>
#include <scanner/Measurement.h>

#include <glm/glm.hpp>

#include <cmath>
#include <laswriter.hpp>

namespace helios {
namespace filems {

/**
 * @author Alberto M. Esmoris Pena
 * @version 1.0
 * @brief Concrete class specializing WriteStrategy to directly write
 *  measurements to a file with LAS format
 * @see filems::WriteStrategy
 * @see filems::LasSyncFileMeasurementWriter
 */
class LasMeasurementWriteStrategy
  : public WriteStrategy<Measurement const&, glm::dvec3 const&>
{
public:
  // ***  CONSTANTS  *** //
  // ******************* //
  /**
   * @brief Classification mask constant for LAS format
   */
  static const U8 CLASSIFICATION_MASK = 31;

protected:
  // ***  ATTRIBUTES  *** //
  // ******************** //
  /**
   * @brief The LASwriter to write points to LAS file.
   * @see filems::LasSyncFileMeasurementWriter::lw
   */
  LASwriter& lw;
  /**
   * @brief The LASpoint configured to build points for the desired LAS
   *  output format.
   * @see filems::LasWriterSpec::lp
   */
  LASpoint& lp;
  /**
   * @see filems::LasWriterSpec::scaleFactorInverse
   */
  double const& scaleFactorInverse;
  /**
   * @see filems::LasWriterSpec::offset
   */
  glm::dvec3 const& offset;
  /**
   * @see filems::LasWriterSpec::minIntensity
   */
  double const& minIntensity;
  /**
   * @see filems::LasWriterSpec::maxIntensity
   */
  double const& maxIntensity;
  /**
   * @see filems::LasWriterSpec::intensityCoefficient
   */
  double const& intensityCoefficient;
  /**
   * @see filems::LasWriterSpec::ewAttrStart
   */
  I32 const& ewAttrStart;
  /**
   * @see filems::LasWriterSpec::fwiAttrStart
   */
  I32 const& fwiAttrStart;
  /**
   * @see filems::LasWriterSpec::hoiAttrStart
   */
  I32 const& hoiAttrStart;
  /**
   * @see filems::LasWriterSpec::ampAttrStart
   */
  I32 const& ampAttrStart;
  /**
   * @see filems::LasWriterSpec::ampDbAttrStart
   */
  I32 const& ampDbAttrStart;

public:
  // ***  CONSTRUCTION / DESTRUCTION  *** //
  // ************************************ //
  /**
   * @brief Default constructor for LAS measurement write strategy
   * @see LasMeasurementWriteStrategy::lw
   * @see LasWriterSpec::lp
   */
  LasMeasurementWriteStrategy(LASwriter& lw,
                              LASpoint& lp,
                              double const& scaleFactorInverse,
                              glm::dvec3 const& offset,
                              double const& minIntensity,
                              double const& maxIntensity,
                              double const& intensityCoefficient,
                              I32 const& ewAttrStart,
                              I32 const& fwiAttrStart,
                              I32 const& hoiAttrStart,
                              I32 const& ampAttrStart,
                              I32 const& ampDbAttrStart)
    : lw(lw)
    , lp(lp)
    , scaleFactorInverse(scaleFactorInverse)
    , offset(offset)
    , minIntensity(minIntensity)
    , maxIntensity(maxIntensity)
    , intensityCoefficient(intensityCoefficient)
    , ewAttrStart(ewAttrStart)
    , fwiAttrStart(fwiAttrStart)
    , hoiAttrStart(hoiAttrStart)
    , ampAttrStart(ampAttrStart)
    , ampDbAttrStart(ampDbAttrStart)
  {
  }
  virtual ~LasMeasurementWriteStrategy() = default;

  // ***  WRITE STRATEGY INTERFACE  *** //
  // ********************************** //
  /**
   * @brief Write measurement to LAS file
   * @param m Measurement to be written
   * @param shift Shift for the measurement position
   * @see Measurement
   */
  void write(Measurement const& m, glm::dvec3 const& shift) override
  {
    measurementToPoint(m, shift);
    lw.write_point(&lp);
    lw.update_inventory(&lp);
  }

protected:
  // ***  UTILS  *** //
  // **************** //
  /**
   * @brief Build a LAS point from measurement data
   * @param m Measurement data itself
   * @param shift Shift for the measurement coordinates
   */
  virtual void measurementToPoint(Measurement const& m, glm::dvec3 const& shift)
  {
    // Compute shifted position (new impl. shift .las as .xyz)
    // glm::dvec3 shifted = m.position + shift - offset; // Old impl.
    glm::dvec3 const& shifted = m.position; // New, because offset=shift

    // Populate LAS point (base attributes)
    lp.set_X(I32(shifted.x * scaleFactorInverse));
    lp.set_Y(I32(shifted.y * scaleFactorInverse));
    lp.set_Z(I32(shifted.z * scaleFactorInverse));
    // LAS intensity: amplitude in dB (re detection threshold), linearly
    // mapped from [minIntensity, maxIntensity] dB onto [0, 65535]
    double intensityf = m.amplitudeDb;
    if (!(intensityf > minIntensity)) // Also catches NaN
      intensityf = minIntensity;
    if (intensityf > maxIntensity)
      intensityf = maxIntensity;
    U16 intensity =
      U16(std::lround(intensityCoefficient * (intensityf - minIntensity)));
    lp.set_intensity(intensity);

    lp.set_return_number(U8(m.returnNumber));
    lp.set_extended_return_number(U8(m.returnNumber));

    lp.set_number_of_returns(U8(m.pulseReturnNumber));
    lp.set_extended_number_of_returns(U8(m.pulseReturnNumber));

    lp.set_classification(U8(m.classification) & CLASSIFICATION_MASK);

    lp.set_gps_time(F64((m.gpsTime) / 1000000000.0));

    // Populate LAS point (extra bytes attributes)
    lp.set_attribute(ewAttrStart, F64(m.echo_width));
    lp.set_attribute(fwiAttrStart, I32(m.fullwaveIndex));
    I32 const hoi = m.hitObjectId.empty() ? 0 : I32(std::stoi(m.hitObjectId));
    lp.set_attribute(hoiAttrStart, hoi);
    lp.set_attribute(ampAttrStart, F64(m.intensity));
    lp.set_attribute(ampDbAttrStart, F64(m.amplitudeDb));
  }
};

}
}
