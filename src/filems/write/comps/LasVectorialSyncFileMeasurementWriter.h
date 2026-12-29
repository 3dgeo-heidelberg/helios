#pragma once

#include <Measurement.h>
#include <filems/write/comps/LasSyncFileWriter.h>
#include <filems/write/strategies/LasMeasurementWriteStrategy.h>
#include <filems/write/strategies/VectorialWriteStrategy.h>

#include <glm/glm.hpp>

#include <memory>
#include <string>
#include <utility>
#include <vector>

namespace helios {
namespace filems {

/**
 * @author Alberto M. Esmoris Pena
 * @verison 1.0
 * @brief Concrete class specializing LasSyncFileWriter to write a vector of
 *  measurements to a LAS file.
 *
 * @see filems::LasSyncFileWriter
 * @see filems::LasMeasurementWriteStrategy
 * @see Measurement
 * @see LasSyncFileMeasurementWriter
 */
class LasVectorialSyncFileMeasurementWriter
  : public LasSyncFileWriter<vector<Measurement> const&, glm::dvec3 const&>
{
protected:
  // ***  ATTRIBUTES  *** //
  // ******************** //
  /**
   * @brief The measurement write strategy that is wrapped by the main write
   *  strategy in a vectorial fashion
   *  ( filems::LasSyncFileWriter::writeStrategy )
   * @see filems::LasMeasurementWriteStrategy
   */
  LasMeasurementWriteStrategy lmws;

public:
  // ***  CONSTRUCTION / DESTRUCTION  *** //
  // ************************************ //
  /**
   * @brief LAS vectorial synchronous file measurement vector writer
   *  constructor
   * @see filems::LasSyncFileWriter::LasSyncFileWriter
   */
  explicit LasVectorialSyncFileMeasurementWriter(
    const std::string& path,
    bool const compress = false,
    double const scaleFactor = 0.0001,
    glm::dvec3 const offset = glm::dvec3(0, 0, 0),
    LasIntensitySettings intensity = {},
    bool const writeHitObjectClass = false,
    bool const createWriter = true,
    std::shared_ptr<LasReturnOverflowTracker> returnOverflowTracker = nullptr)
    : LasSyncFileWriter<vector<Measurement> const&, glm::dvec3 const&>(
        path,
        compress,
        scaleFactor,
        offset,
        intensity,
        writeHitObjectClass,
        createWriter,
        std::move(returnOverflowTracker))
    , lmws(*lw, lws, this->returnOverflowTracker)
  {
    // Write strategy
    this->writeStrategy =
      std::make_shared<VectorialWriteStrategy<Measurement, glm::dvec3 const&>>(
        lmws);
  }
};

}
}
