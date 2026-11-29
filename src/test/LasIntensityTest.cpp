#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <filems/write/comps/LasSyncFileMeasurementWriter.h>
#include <scanner/Measurement.h>

#include <lasreader.hpp>

#include <cmath>
#include <filesystem>
#include <string>
#include <vector>

namespace fs = std::filesystem;

TEST_CASE("Amplitude in dB is relative to the detection threshold",
          "[filems][las]")
{
  REQUIRE(Measurement::computeAmplitudeDb(1e-4, 1e-4) == Catch::Approx(0.0));
  REQUIRE(Measurement::computeAmplitudeDb(1.0, 1e-4) == Catch::Approx(40.0));
  REQUIRE(Measurement::computeAmplitudeDb(25.389, 1e-5) ==
          Catch::Approx(10.0 * std::log10(25.389e5)));
  // Non-positive threshold falls back to a reference of 1 (dB re 1 nW)
  REQUIRE(Measurement::computeAmplitudeDb(100.0, 0.0) == Catch::Approx(20.0));
  // Non-positive amplitudes have no dB value
  REQUIRE(std::isnan(Measurement::computeAmplitudeDb(0.0, 1e-4)));
}

TEST_CASE("LAS intensity maps the amplitude dB window onto 16 bits",
          "[filems][las]")
{
  fs::path const path =
    fs::temp_directory_path() / "helios_las_intensity_test.las";
  fs::remove(path);

  double const minDb = 0.0;
  double const maxDb = 96.0;
  // amplitude (threshold 1e-4) -> dB: 1e-4 -> 0, ~2.5e-2 -> 24 (16383.75
  // counts, rounded), 1e8 -> 120 (clipped)
  std::vector<double> const amplitudes{ 1e-4, 1e-4 * std::pow(10.0, 2.4),
                                        1e-4 * std::pow(10.0, 12.0) };
  std::vector<U16> const expectedIntensity{ 0, 16384, 65535 };

  {
    helios::filems::LasSyncFileMeasurementWriter writer(
      path.string(), false, 0.0001, glm::dvec3(0, 0, 0), minDb, maxDb - minDb);
    for (std::size_t i = 0; i < amplitudes.size(); ++i) {
      Measurement m;
      m.position = glm::dvec3(double(i), 0, 0);
      m.intensity = amplitudes[i];
      m.amplitudeDb = Measurement::computeAmplitudeDb(amplitudes[i], 1e-4);
      m.gpsTime = 0.0;
      m.hitObjectId = "0";
      writer.write(m, glm::dvec3(0, 0, 0));
    }
    writer.finish();
  }

  LASreadOpener opener;
  opener.set_file_name(path.string().c_str());
  LASreader* reader = opener.open();
  REQUIRE(reader != nullptr);
  I32 const ampIdx =
    reader->header.get_attribute_index("heliosAmplitude");
  I32 const ampDbIdx =
    reader->header.get_attribute_index("heliosAmplitude_dB");
  REQUIRE(ampIdx >= 0);
  REQUIRE(ampDbIdx >= 0);

  std::size_t i = 0;
  while (reader->read_point()) {
    REQUIRE(i < amplitudes.size());
    LASpoint const& p = reader->point;
    CHECK(p.get_intensity() == expectedIntensity[i]);
    CHECK(p.get_attribute_as_float(ampIdx) == Catch::Approx(amplitudes[i]));
    CHECK(p.get_attribute_as_float(ampDbIdx) ==
          Catch::Approx(Measurement::computeAmplitudeDb(amplitudes[i], 1e-4))
            .margin(1e-9));
    ++i;
  }
  CHECK(i == amplitudes.size());
  reader->close();
  delete reader;
  fs::remove(path);
}
