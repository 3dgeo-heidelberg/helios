#pragma once

#include <Measurement.h>
#include <filems/write/comps/LasSyncFileWriter.h>
#include <filems/write/strategies/LasMeasurementWriteStrategy.h>

#include <glm/glm.hpp>

#include <memory>
#include <string>
#include <utility>

namespace helios {
namespace filems {

/**
 * @author Alberto M. Esmoris Pena
 * @version 1.0
 * @brief SyncFileWriter implementation to write measurements in LAS format
 */
class LasSyncFileMeasurementWriter
  : public LasSyncFileWriter<Measurement const&, glm::dvec3 const&>
{
public:
  // ***  CONSTRUCTION / DESTRUCTION  *** //
  // ************************************ //
  LasSyncFileMeasurementWriter()
    : LasSyncFileWriter<Measurement const&, glm::dvec3 const&>() {};
  /**
   * @brief Synchronous LAS file measurement writer constructor
   * @see LasSyncFileWriter::LasSyncFileWriter
   */
  explicit LasSyncFileMeasurementWriter(
    const std::string& path,
    bool const compress = false,
    double const scaleFactor = 0.0001,
    glm::dvec3 const offset = glm::dvec3(0, 0, 0),
    LasIntensitySettings intensity = {},
    bool const writeHitObjectClass = false,
    bool const createWriter = true,
    std::shared_ptr<LasReturnOverflowTracker> returnOverflowTracker = nullptr)
    : LasSyncFileWriter<Measurement const&, glm::dvec3 const&>(
        path,
        compress,
        scaleFactor,
        offset,
        intensity,
        writeHitObjectClass,
        createWriter,
        std::move(returnOverflowTracker))
  {
    if (createWriter)
      this->writeStrategy = std::make_shared<LasMeasurementWriteStrategy>(
        *lw, lws, this->returnOverflowTracker);
  }

  virtual ~LasSyncFileMeasurementWriter()
  {
    LasSyncFileMeasurementWriter::finish();
  }
};

}
}
