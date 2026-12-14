#include <cmath>
#include <iostream>

#include <glm/gtx/norm.hpp>
#include <logger_core.hpp>

#include "maths/Directions.h"

#include "MovingPlatform.h"
#include "PrintUtils.h"

namespace {
/**
+ * @brief Signed angle (rad) in the XY plane that rotates \p from onto \p to
+ *  around +Z. Counter-clockwise (seen from above) is positive. Range
+ *  \f$(-\pi, \pi]\f$.
+ */
double
signedAngleXY(glm::dvec3 const& from, glm::dvec3 const& to)
{
  return std::atan2(from.x * to.y - from.y * to.x,  // |a||b| sin(phi)
                    from.x * to.x + from.y * to.y); // |a||b| cos(phi)
}
}

using namespace std;

// ***  CONSTRUCTION / DESTRUCTION  *** //
// ************************************ //
std::shared_ptr<Platform>
MovingPlatform::clone()
{
  std::shared_ptr<Platform> mp = std::make_shared<MovingPlatform>();
  _clone(mp);
  return mp;
}
void
MovingPlatform::_clone(std::shared_ptr<Platform> p)
{
  Platform::_clone(p);
  MovingPlatform* mp = (MovingPlatform*)p.get();
  mp->velocity = glm::dvec3(velocity);
}

// ***  M E T H O D S  *** //
// *********************** //
void
MovingPlatform::applySettings(std::shared_ptr<PlatformSettings> settings,
                              bool manual)
{
  cfg_settings_movePerSec_m = settings->movePerSec_m;
  stopAndTurn = settings->stopAndTurn;
  smoothTurn = settings->smoothTurn;
  slowdownEnabled = settings->slowdownEnabled;

  // Set platform position:
  if (manual) {
    setPosition(settings->getPosition());
  }
}

void
MovingPlatform::doSimStep(int simFrequency_hz)
{
  if (l2Norm(velocity) > 0) {
    setPosition(position + velocity);
  }
}

void
MovingPlatform::initLegManual()
{
  if (glm::length2(cached_vectorToTarget_xy) < 1e-12)
    return; // No horizontal displacement - no heading to turn to

  double const angle =
    signedAngleXY(cached_dir_current_xy, cached_vectorToTarget_xy);
  setAttitude(Rotation(Directions::up, angle).applyTo(getAttitude()));

  // Sanity check
  double constexpr tolerance_rad = 1e-6;
  double const residual =
    signedAngleXY(cached_dir_current_xy, cached_vectorToTarget_xy);
  if (!(std::fabs(residual) <= tolerance_rad)) {
    std::stringstream ss;
    ss << "MovingPlatform::initLegManual heading does not face the target "
       << "after rotation (residual angle = " << residual << " rad, "
       << "tolerance = " << tolerance_rad << " rad)";
    LOG_WARN(ss.str());
  }
}

bool
MovingPlatform::waypointReached()
{
  // velocity is in m/cycle
  // m / (m/cycle) => cycles left to reach waypoint
  // TODO Pending : Use squared norm instead of norm (avoid sqrt)
  bool const result =
    (glm::l2Norm(cached_vectorToTarget) / glm::l2Norm(velocity)) < 1.0;
  if (result) {
    LOG_INFO("Waypoint reached!");
  }
  return result;
}
