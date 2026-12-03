#pragma once

#include <optional>

#include "clock.h"
#include "geometry.h"

namespace robot {

class PoseHistory;   // pose_history.h: a forward declaration is enough, the context only carries a pointer

// What the control loop knows about the robot at ONE perception update. Built by ControlCore::tick() once per tick, right
// before LocalPerception::update(now), and pushed to every provider through ISensorProvider::setRobotContext (a default no-op:
// only a provider that has to place data in the robot's own frame, such as the BODY-frame path of the Python adapter,
// overrides it).
//
// Control-thread only and valid for ONE update: it describes this tick and nothing else. A provider that keeps it must compare
// `now` with the time its snapshot() is asked for and never use a context of another tick.
struct RobotContext {
    SteadyTime now{};                              // the tick time passed to update(now)
    Point position;                                // the pose navigation uses this tick (before the step), world frame, metres
    std::optional<double> body_yaw_rad;            // IMotionBackend::bodyYaw() at that pose; nullopt = the backend does not know it
    std::optional<double> reference_heading_rad;   // bearing(position, active waypoint) when there is a target, else nullopt
    double robot_speed_bound_mps = 0.0;            // config.perception.age_compensation_speed_mps (v_r). An ASSUMED bound (A1):
                                                   // the configured compensation speed, not an enforced maximum robot speed
    const PoseHistory* history = nullptr;          // the core's pose history; its reads are thread-safe
};

}  // namespace robot
