#pragma once

#include <filems/write/strategies/WriteStrategy.h>
#include <scanner/Measurement.h>

#include <glm/glm.hpp>
#include <laswriter.hpp>
#include <logger_core.hpp>
#include <sstream>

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
   * @see filems::LasWriterSpec::hocAttrStart
   */
  I32 const& hocAttrStart;

  bool isWarnRaised = false;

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
                              I32 const& hocAttrStart)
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
    , hocAttrStart(hocAttrStart)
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
    double intensityf = m.intensity;
    if (intensityf < minIntensity)
      intensityf = minIntensity;
    if (intensityf > maxIntensity)
      intensityf = maxIntensity;
    U16 intensity = U16(intensityCoefficient * (intensityf - minIntensity));
    lp.set_intensity(intensity);

    lp.set_return_number(U8(m.returnNumber));
    lp.set_extended_return_number(U8(m.returnNumber));

    lp.set_number_of_returns(U8(m.pulseReturnNumber));
    lp.set_extended_number_of_returns(U8(m.pulseReturnNumber));

    setClassification(m.classification);

    lp.set_gps_time(F64((m.gpsTime) / 1000000000.0));

    // Populate LAS point (extra bytes attributes)
    lp.set_attribute(ewAttrStart, F64(m.echo_width));
    lp.set_attribute(fwiAttrStart, I32(m.fullwaveIndex));
    I32 const hoi = m.hitObjectId.empty() ? 0 : I32(std::stoi(m.hitObjectId));
    lp.set_attribute(hoiAttrStart, hoi);
    lp.set_attribute(ampAttrStart, F64(m.intensity));
  }

  void setClassification(int const classification)
  {
    bool isValidClassification =
      classification >= 0 && classification <= lp.classification_max();

    bool isWriteHitObjectClass = hocAttrStart >= 0;
    bool isFitForHitObjectClass =
      classification >= 0 && classification <= 65535;
    if (isWriteHitObjectClass) {
      if (isFitForHitObjectClass) {
        lp.set_attribute(hocAttrStart, U16(classification));
      } else {
        lp.set_attribute(hocAttrStart, U16(UNREPRESENTABLE_CLASSIFICATION));
      }
    }

    bool doesNotFit =
      isWriteHitObjectClass ? !isFitForHitObjectClass : !isValidClassification;
    if (doesNotFit && !isWarnRaised) {
      isWarnRaised = true;
      std::stringstream ss;
      if (isWriteHitObjectClass && !isFitForHitObjectClass) {
        ss << "Classification " << classification
           << " does not fit LAS hitObjectClass extra attribute field 0-65535."
           << " Such points are written with hitObjectClass and classification "
              "value of "
           << int(UNREPRESENTABLE_CLASSIFICATION)
           << ". XYZ and in-memory outputs keep the original value.";
      } else {
        ss << "Classification " << classification
           << " does not fit LAS classification field 0-255."
           << " Such points are written with classification "
           << int(UNREPRESENTABLE_CLASSIFICATION)
           << ". XYZ and in-memory outputs keep the original value."
           << "Enable write_hit_object_class to keep values up to 65535 ";
      }
      LOG_WARN(ss.str());
    }
    U8 const value = isValidClassification ? U8(classification)
                                           : UNREPRESENTABLE_CLASSIFICATION;
    lp.set_classification(value);
  }
};

}
}
