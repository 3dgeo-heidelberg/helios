#include <catch2/catch_test_macros.hpp>

#include <filems/write/comps/Las14MultiVectorialSyncFileMeasurementWriter.h>
#include <filems/write/comps/Las14SyncFileMeasurementWriter.h>
#include <filems/write/comps/Las14VectorialSyncFileMeasurementWriter.h>
#include <filems/write/comps/LasSyncFileMeasurementWriter.h>
#include <filems/write/core/VectorialMeasurementWriter.h>
#include <lasreader.hpp>
#include <logger_core.hpp>

#include <algorithm>
#include <chrono>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

namespace fs = std::filesystem;
using namespace helios::filems;

namespace {

struct ScopedLogCapture
{
  ScopedLogCapture()
  {
    logging::config cfg;
    cfg.capacity = 4096;
    cfg.min_level = logging::log_level::WARN;
    cfg.clear_queue = true;
    logging::configure(cfg);
  }

  ~ScopedLogCapture() { logging::configure_silent(); }

  std::vector<std::string> drainWarnings() const
  {
    std::vector<logging::log_event> events;
    logging::drain(events, 4096);
    std::vector<std::string> warnings;
    for (auto const& ev : events) {
      if (ev.level == logging::log_level::WARN) {
        warnings.push_back(ev.message);
      }
    }
    return warnings;
  }
};

struct ScopedTempDir
{
  fs::path path;

  explicit ScopedTempDir(std::string const& name)
  {
    auto const ts = std::chrono::steady_clock::now().time_since_epoch().count();
    path =
      fs::temp_directory_path() / ("helios_" + name + "_" + std::to_string(ts));
    fs::create_directories(path);
  }

  ~ScopedTempDir()
  {
    std::error_code ec;
    fs::remove_all(path, ec);
  }
};

std::vector<Measurement>
makePulse(int const numReturns,
          int const fullwaveIndex,
          std::size_t const devIdx = 0,
          std::uint16_t const legIndex = 0)
{
  std::vector<Measurement> out;
  out.reserve(numReturns);
  for (int r = 1; r <= numReturns; ++r) {
    Measurement m;
    m.devIdx = devIdx;
    m.hitObjectId = "0";
    m.position = glm::dvec3(1.0 * r, 2.0, 3.0);
    m.intensity = 100.0;
    m.echo_width = 1.0;
    m.returnNumber = r;
    m.pulseReturnNumber = numReturns;
    m.fullwaveIndex = fullwaveIndex;
    m.classification = 1;
    m.gpsTime = 1e9 * static_cast<double>(fullwaveIndex);
    m.currentLegIndex = legIndex;
    out.push_back(m);
  }
  return out;
}

struct ReadReturn
{
  U8 returnNumber;
  U8 numberOfReturns;
};

std::vector<ReadReturn>
readLasReturns(fs::path const& lasPath)
{
  LASreadOpener opener;
  opener.set_file_name(lasPath.string().c_str());
  std::unique_ptr<LASreader> reader(opener.open());
  REQUIRE(reader != nullptr);

  std::vector<ReadReturn> result;
  while (reader->read_point()) {
    result.push_back(ReadReturn{ reader->point.get_return_number_uni(),
                                 reader->point.get_number_of_returns_uni() });
  }
  reader->close();
  return result;
}

} // namespace

TEST_CASE("LAS 1.4 clamps return numbers above 15 and warns once per writer")
{
  ScopedTempDir tmp("las14_overflow");
  ScopedLogCapture log;

  fs::path const lasPath = tmp.path / "overflow.las";
  glm::dvec3 const shift(0.0, 0.0, 0.0);

  {
    Las14SyncFileMeasurementWriter writer(lasPath.string(), false);
    for (auto const& m : makePulse(15, 1))
      writer.write(m, shift);
    for (auto const& m : makePulse(16, 2))
      writer.write(m, shift);
    for (auto const& m : makePulse(20, 3))
      writer.write(m, shift);
    writer.finish();
  }

  auto const warnings = log.drainWarnings();
  REQUIRE(warnings.size() == 1);
  REQUIRE(warnings[0].find("2 pulses exceeded the maximum LAS return limit of "
                           "15") != std::string::npos);

  auto const points = readLasReturns(lasPath);
  REQUIRE(points.size() == 15 + 16 + 20);

  std::size_t idx = 0;
  for (int r = 1; r <= 15; ++r, ++idx) {
    REQUIRE(points[idx].returnNumber == r);
    REQUIRE(points[idx].numberOfReturns == 15);
  }
  for (int r = 1; r <= 16; ++r, ++idx) {
    REQUIRE(points[idx].returnNumber == std::min(r, 15));
    REQUIRE(points[idx].numberOfReturns == 15);
  }
  for (int r = 1; r <= 20; ++r, ++idx) {
    REQUIRE(points[idx].returnNumber == std::min(r, 15));
    REQUIRE(points[idx].numberOfReturns == 15);
  }
  for (auto const& p : points) {
    REQUIRE(p.returnNumber >= 1);
    REQUIRE(p.returnNumber <= 15);
    REQUIRE(p.numberOfReturns >= 1);
    REQUIRE(p.numberOfReturns <= 15);
  }
}

TEST_CASE("LAZ 1.4 vectorial writer clamps > 15 returns and emits no warning "
          "when <= 15")
{
  ScopedTempDir tmp("laz14_vectorial");
  ScopedLogCapture log;
  glm::dvec3 const shift(0.0, 0.0, 0.0);

  // Within limit: zero warnings
  fs::path const okPath = tmp.path / "within_limit.laz";
  {
    Las14VectorialSyncFileMeasurementWriter writer(okPath.string(), true);
    writer.write(makePulse(1, 1), shift);
    writer.write(makePulse(15, 2), shift);
    writer.finish();
  }
  REQUIRE(log.drainWarnings().empty());

  auto const okPoints = readLasReturns(okPath);
  REQUIRE(okPoints.size() == 16);
  REQUIRE(okPoints[0].returnNumber == 1);
  REQUIRE(okPoints[0].numberOfReturns == 1);
  REQUIRE(okPoints[15].returnNumber == 15);
  REQUIRE(okPoints[15].numberOfReturns == 15);

  // Overflowing pulse with > 15 returns (and extreme > 255 guard)
  fs::path const overPath = tmp.path / "overflow.laz";
  {
    Las14VectorialSyncFileMeasurementWriter writer(overPath.string(), true);
    writer.write(makePulse(18, 10), shift);
    writer.finish();
  }
  auto const warnings = log.drainWarnings();
  REQUIRE(warnings.size() == 1);
  REQUIRE(warnings[0].find("1 pulse exceeded the maximum LAS return limit of "
                           "15") != std::string::npos);

  auto const overPoints = readLasReturns(overPath);
  REQUIRE(overPoints.size() == 18);
  for (int r = 1; r <= 18; ++r) {
    REQUIRE(overPoints[r - 1].returnNumber == std::min(r, 15));
    REQUIRE(overPoints[r - 1].numberOfReturns == 15);
  }
}

TEST_CASE("LAS 1.0 clamps return numbers above 7 and warns once")
{
  ScopedTempDir tmp("las10_overflow");
  ScopedLogCapture log;

  fs::path const lasPath = tmp.path / "las10_overflow.las";
  glm::dvec3 const shift(0.0, 0.0, 0.0);

  {
    LasSyncFileMeasurementWriter writer(lasPath.string(), false);
    for (auto const& m : makePulse(7, 1))
      writer.write(m, shift);
    for (auto const& m : makePulse(10, 2))
      writer.write(m, shift);
    writer.finish();
  }

  auto const warnings = log.drainWarnings();
  REQUIRE(warnings.size() == 1);
  REQUIRE(warnings[0].find("1 pulse exceeded the maximum LAS return limit of "
                           "7") != std::string::npos);

  auto const points = readLasReturns(lasPath);
  REQUIRE(points.size() == 17);
  for (int r = 1; r <= 7; ++r) {
    REQUIRE(points[r - 1].returnNumber == r);
    REQUIRE(points[r - 1].numberOfReturns == 7);
  }
  for (int r = 1; r <= 10; ++r) {
    REQUIRE(points[7 + r - 1].returnNumber == std::min(r, 7));
    REQUIRE(points[7 + r - 1].numberOfReturns == 7);
  }
}

TEST_CASE("BaseMeasurementWriter aggregates warnings across legs into one "
          "run-level warning")
{
  ScopedTempDir tmp("multileg_overflow");
  ScopedLogCapture log;

  VectorialMeasurementWriter mw;
  mw.setLasOutput(true);
  mw.setLas10(false);
  mw.setZipOutput(false);
  mw.setLasScale(0.0001);
  mw.setSceneShift(glm::dvec3(0.0, 0.0, 0.0));

  fs::path const leg0 = tmp.path / "leg000_points.las";
  fs::path const leg1 = tmp.path / "leg001_points.las";

  mw.setOutputFilePath(leg0.string(), true);
  mw.writeMeasurementsUnsafe(makePulse(17, 1, 0, 0));
  mw.writeMeasurementsUnsafe(makePulse(5, 2, 0, 0));

  // Switching to leg 1 closes leg 0 writer without prematurely emitting a
  // warning
  mw.setOutputFilePath(leg1.string(), true);
  REQUIRE(log.drainWarnings().empty());

  mw.writeMeasurementsUnsafe(makePulse(16, 3, 0, 1));
  mw.writeMeasurementsUnsafe(makePulse(19, 4, 0, 1));

  mw.finish();
  auto const warnings = log.drainWarnings();
  REQUIRE(warnings.size() == 1);
  REQUIRE(warnings[0].find("3 pulses exceeded the maximum LAS return limit of "
                           "15") != std::string::npos);

  // Calling finish() again must not duplicate the warning
  mw.finish();
  REQUIRE(log.drainWarnings().empty());

  auto const p0 = readLasReturns(leg0);
  REQUIRE(p0.size() == 22);
  for (int r = 1; r <= 17; ++r) {
    REQUIRE(p0[r - 1].returnNumber == std::min(r, 15));
    REQUIRE(p0[r - 1].numberOfReturns == 15);
  }
  auto const p1 = readLasReturns(leg1);
  REQUIRE(p1.size() == 35);
  for (int r = 1; r <= 16; ++r) {
    REQUIRE(p1[r - 1].returnNumber == std::min(r, 15));
    REQUIRE(p1[r - 1].numberOfReturns == 15);
  }
}

TEST_CASE("LAS 1.4 multi-channel writer tracks affected pulses per channel "
          "and warns once")
{
  ScopedTempDir tmp("multichannel_overflow");
  ScopedLogCapture log;

  fs::path const dev0Path = tmp.path / "dev0.las";
  fs::path const dev1Path = tmp.path / "dev1.las";
  glm::dvec3 const shift(0.0, 0.0, 0.0);

  {
    Las14MultiVectorialSyncFileMeasurementWriter writer(
      std::vector<std::string>{ dev0Path.string(), dev1Path.string() },
      false,
      std::vector<double>{ 0.0001, 0.0001 },
      std::vector<glm::dvec3>{ shift, shift },
      LasIntensitySettings{});

    // Both channels have fullwaveIndex=1 with 18 returns -> 2 distinct pulses
    SyncFileWriter<std::vector<Measurement> const&, glm::dvec3 const&>&
      baseWriter = writer;
    baseWriter.write(makePulse(18, 1, 0, 0), shift);
    baseWriter.write(makePulse(18, 1, 1, 0), shift);
    writer.finish();
  }

  auto const warnings = log.drainWarnings();
  REQUIRE(warnings.size() == 1);
  REQUIRE(warnings[0].find("2 pulses exceeded the maximum LAS return limit of "
                           "15") != std::string::npos);

  for (auto const& path : { dev0Path, dev1Path }) {
    auto const pts = readLasReturns(path);
    REQUIRE(pts.size() == 18);
    for (int r = 1; r <= 18; ++r) {
      REQUIRE(pts[r - 1].returnNumber == std::min(r, 15));
      REQUIRE(pts[r - 1].numberOfReturns == 15);
    }
  }
}
