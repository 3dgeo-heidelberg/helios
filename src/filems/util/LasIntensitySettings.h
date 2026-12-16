#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <string>

namespace helios::filems {

class LasIntensitySettings
{
  double minDbm;
  double maxDbm;

public:
  LasIntensitySettings(double minDbm = -120.0, double maxDbm = 30.0)
    : minDbm(minDbm)
    , maxDbm(maxDbm)
  {
    if (!(minDbm < maxDbm) || !std::isfinite(maxDbm - minDbm))
      throw std::invalid_argument("LAS intensity requires finite bounds and "
                                  "min dBm < max dBm");
  }

  struct Sample
  {
    double dbm;
    std::uint16_t intensity;
  };

  Sample encode(double power_nW) const
  {
    if (power_nW == 0)
      return { -std::numeric_limits<double>::infinity(), 0 };
    if (power_nW < 0 || !std::isfinite(power_nW))
      return { std::numeric_limits<double>::quiet_NaN(), 0 };

    // Subtract the 1 mW reference in log space to avoid underflow.
    constexpr double referencePower_nW = 1e6;
    double const dbm =
      10.0 * (std::log10(power_nW) - std::log10(referencePower_nW));
    double const fraction =
      (std::clamp(dbm, minDbm, maxDbm) - minDbm) / (maxDbm - minDbm);
    return { dbm, static_cast<std::uint16_t>(std::lround(65535 * fraction)) };
  }

  std::string metadata() const
  {
    std::ostringstream json;
    json.imbue(std::locale::classic());
    json << std::setprecision(std::numeric_limits<double>::max_digits10)
         << R"({"version":1,"encoding":"dBm","heliosAmplitude":"nW",)"
         << R"("heliosAmplitude_dBm":"dBm","min_dbm":)" << minDbm
         << R"(,"max_dbm":)" << maxDbm << '}';
    return json.str();
  }
};

} // namespace helios::filems
