#pragma once

// Includes
#include <filems/write/comps/LasSyncFileMeasurementWriter.h>
#include <memory>
#include <string>
#include <utility>

namespace helios {
namespace filems {

/**
 * @author Miguel Yermo García
 * @version 1.0
 * @brief LasSyncFileWriter implementation for LAS v1.4 format
 */
class Las14SyncFileMeasurementWriter : public LasSyncFileMeasurementWriter
{
public:
  // ***  CONSTRUCTION / DESTRUCTION  *** //
  // ************************************ //
  /**
   * @brief Default constructor for the LAS-1.4 synchronous file measurement
   *  writer
   */
  Las14SyncFileMeasurementWriter()
    : LasSyncFileMeasurementWriter() {};
  /**
   * @brief Constructor for the LAS-1.4 synchronous file measurement writer
   */
  explicit Las14SyncFileMeasurementWriter(
    const std::string& path,
    bool compress = false,
    double scaleFactor = 0.0001,
    glm::dvec3 offset = glm::dvec3(0, 0, 0),
    LasIntensitySettings intensity = {},
    bool const writeHitObjectClass = false,
    std::shared_ptr<LasReturnOverflowTracker> returnOverflowTracker = nullptr)
    : LasSyncFileMeasurementWriter(
        path,
        compress,
        scaleFactor,
        offset,
        intensity,
        writeHitObjectClass,
        false, // Prevent parent from creating LAS writer
        std::move(returnOverflowTracker))
  {
    createLasWriter(path, compress);
    this->writeStrategy = std::make_shared<LasMeasurementWriteStrategy>(
      *lw, lws, this->returnOverflowTracker);
  }
  ~Las14SyncFileMeasurementWriter() override = default;

  // ***  CREATE WRITER  *** //
  // *********************** //
  void craftSpec(LasWriterSpec& spec) override { spec.craft14(); }
};
}
}
