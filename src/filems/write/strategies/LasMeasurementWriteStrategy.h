#pragma once

#include <filems/util/LasReturnOverflowTracker.h>
#include <filems/util/LasWriterSpec.h>
#include <filems/write/strategies/WriteStrategy.h>
#include <scanner/Measurement.h>

#include <algorithm>
#include <glm/glm.hpp>
#include <laswriter.hpp>
#include <logger_core.hpp>
#include <memory>
#include <sstream>
#include <utility>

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
   * @brief Classification value for unrepresentable points in LAS format
   */
  static constexpr U8 UNREPRESENTABLE_CLASSIFICATION = 1;

protected:
  // ***  ATTRIBUTES  *** //
  // ******************** //
  /**
   * @brief The LASwriter to write points to LAS file.
   * @see filems::LasSyncFileMeasurementWriter::lw
   */
  LASwriter& lw;
  LasWriterSpec& spec;
  std::shared_ptr<LasReturnOverflowTracker> returnOverflowTracker;

  bool isWarnRaised = false;

public:
  LasMeasurementWriteStrategy(
    LASwriter& lw,
    LasWriterSpec& spec,
    std::shared_ptr<LasReturnOverflowTracker> returnOverflowTracker = nullptr)
    : lw(lw)
    , spec(spec)
    , returnOverflowTracker(std::move(returnOverflowTracker))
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
    lp.set_intensity(spec.intensity.encode(m.intensity));

    setReturnInfo(m);

    setClassification(m.classification);

    lp.set_gps_time(F64((m.gpsTime) / 1000000000.0));

    // Populate LAS point (extra bytes attributes)
    lp.set_attribute(spec.ewAttrStart, F64(m.echo_width));
    lp.set_attribute(spec.fwiAttrStart, I32(m.fullwaveIndex));
    I32 const hoi = m.hitObjectId.empty() ? 0 : I32(std::stoi(m.hitObjectId));
    lp.set_attribute(spec.hoiAttrStart, hoi);
    lp.set_attribute(spec.ampAttrStart, F64(m.intensity));
  }

  void setReturnInfo(Measurement const& m)
  {
    auto& lp = spec.lp;
    int const maxReturn = lp.extended_point_type ? 15 : 7;

    if (m.returnNumber > maxReturn || m.pulseReturnNumber > maxReturn) {
      if (returnOverflowTracker) {
        returnOverflowTracker->record(
          m.devIdx, m.fullwaveIndex, m.currentLegIndex, maxReturn);
      }
    }

    int const legacyReturn = std::clamp(m.returnNumber, 0, 7);
    int const legacyNumberOfReturns = std::clamp(m.pulseReturnNumber, 0, 7);
    lp.set_return_number(U8(legacyReturn));
    lp.set_number_of_returns(U8(legacyNumberOfReturns));

    int const extReturn = std::clamp(m.returnNumber, 0, 15);
    int const extNumberOfReturns = std::clamp(m.pulseReturnNumber, 0, 15);
    lp.set_extended_return_number(U8(extReturn));
    lp.set_extended_number_of_returns(U8(extNumberOfReturns));
  }

  void setClassification(int const classification)
  {
    int const maxClassification = spec.lp.classification_max();
    bool const isValidClassification =
      classification >= 0 && classification <= maxClassification;
    bool const isFitForHitObjectClass =
      classification >= 0 && classification <= 65535;
    if (spec.writeHitObjectClass) {
      U16 const value = isFitForHitObjectClass ? U16(classification)
                                               : UNREPRESENTABLE_CLASSIFICATION;
      spec.lp.set_attribute(spec.hocAttrStart, value);
    }

    bool const represented =
      spec.writeHitObjectClass ? isFitForHitObjectClass : isValidClassification;
    if (!represented && !isWarnRaised) {
      isWarnRaised = true;
      std::stringstream ss;
      if (spec.writeHitObjectClass) {
        ss << "Classification " << classification
           << " does not fit LAS hitObjectClass extra attribute field 0-65535."
           << " Such points are written with hitObjectClass and classification "
              "value of "
           << int(UNREPRESENTABLE_CLASSIFICATION)
           << ". XYZ and in-memory outputs keep the original value.";
      } else {
        ss << "Classification " << classification
           << " does not fit LAS classification field 0-" << maxClassification
           << ". Such points are written with classification "
           << int(UNREPRESENTABLE_CLASSIFICATION)
           << ". XYZ and in-memory outputs keep the original value. "
           << "Enable write_hit_object_class to keep values up to 65535.";
      }
      LOG_WARN(ss.str());
    }
    U8 const value = isValidClassification ? U8(classification)
                                           : UNREPRESENTABLE_CLASSIFICATION;
    spec.lp.set_classification(value);
  }
};

}
}
