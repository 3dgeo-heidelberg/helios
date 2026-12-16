#pragma once

#include <filems/util/LasWriterSpec.h>
#include <filems/write/strategies/WriteStrategy.h>
#include <scanner/Measurement.h>

#include <glm/glm.hpp>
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
  LasWriterSpec& spec;

public:
  LasMeasurementWriteStrategy(LASwriter& lw, LasWriterSpec& spec)
    : lw(lw)
    , spec(spec)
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
    lw.write_point(&spec.lp);
    lw.update_inventory(&spec.lp);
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
    auto& lp = spec.lp;
    lp.set_X(I32(shifted.x * spec.scaleFactorInverse));
    lp.set_Y(I32(shifted.y * spec.scaleFactorInverse));
    lp.set_Z(I32(shifted.z * spec.scaleFactorInverse));
    auto const sample = spec.intensity.encode(m.intensity);
    lp.set_intensity(sample.intensity);

    lp.set_return_number(U8(m.returnNumber));
    lp.set_extended_return_number(U8(m.returnNumber));

    lp.set_number_of_returns(U8(m.pulseReturnNumber));
    lp.set_extended_number_of_returns(U8(m.pulseReturnNumber));

    lp.set_classification(U8(m.classification) & CLASSIFICATION_MASK);

    lp.set_gps_time(F64((m.gpsTime) / 1000000000.0));

    // Populate LAS point (extra bytes attributes)
    lp.set_attribute(spec.ewAttrStart, F64(m.echo_width));
    lp.set_attribute(spec.fwiAttrStart, I32(m.fullwaveIndex));
    I32 const hoi = m.hitObjectId.empty() ? 0 : I32(std::stoi(m.hitObjectId));
    lp.set_attribute(spec.hoiAttrStart, hoi);
    lp.set_attribute(spec.ampAttrStart, F64(m.intensity));
    lp.set_attribute(spec.dbmAttrStart, sample.dbm);
  }
};

}
}
