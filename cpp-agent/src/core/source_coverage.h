#pragma once

// Startup configuration checks. Nothing here runs while the robot drives: main() calls these once and refuses to
// start on an error. No new runtime mechanism - SourceRole::REQUIRED_FOR_SAFETY already says "its loss stops the robot".
//
// Why: a SUPPLEMENTARY source that is the only one able to see some class of hazard protects the robot only while it
// is alive. When it goes UNAVAILABLE the (blind) required sensor keeps certifying the path as free and the robot drives
// into the hazard without any fault being raised (reproduced in simulation: the robot reached the obstacle). Which role a
// source gets must follow what it can actually see, not what it is called.

#include <cmath>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "clock_mapper.h"
#include "local_perception.h"
#include "log.h"
#include "perception_types.h"
#include "robot_config.h"

namespace robot {

// What one source declares it can detect: hazard class (free text agreed between configuration and sensors, for
// example "obstacle", "low_box", "person") -> the sectors in which it can see that class.
struct SourceCoverage {
    std::string source_id;
    SourceRole role = SourceRole::SUPPLEMENTARY;
    std::map<std::string, std::vector<Sector>> detects;
};

struct ConfigFinding {
    bool error = false;   // true: main() must refuse to start; false: log a warning
    std::string message;
};

namespace detail {
inline bool detectsIn(const SourceCoverage& s, const std::string& hazardClass, Sector sector) {
    auto it = s.detects.find(hazardClass);
    if (it == s.detects.end()) {
        return false;
    }
    for (Sector x : it->second) {
        if (x == sector) {
            return true;
        }
    }
    return false;
}
}  // namespace detail

// Every class in must_not_hit has to be seen, in every sector, by at least one REQUIRED_FOR_SAFETY source.
//   - AHEAD without a required source: ERROR (the robot would drive on a path nothing safety-critical can verify).
//   - LEFT or RIGHT without one: WARNING (avoidance and retreat cannot be verified there, so the robot stops instead).
inline std::vector<ConfigFinding> checkCoverage(const std::vector<SourceCoverage>& sources,
                                                const std::vector<std::string>& mustNotHit) {
    std::vector<ConfigFinding> findings;
    bool anyRequired = false;
    for (const SourceCoverage& s : sources) {
        anyRequired = anyRequired || s.role == SourceRole::REQUIRED_FOR_SAFETY;
    }
    if (!anyRequired) {
        findings.push_back({true, "no REQUIRED_FOR_SAFETY source is configured"});
    }
    for (const std::string& hazardClass : mustNotHit) {
        for (Sector sector : {Sector::AHEAD, Sector::LEFT, Sector::RIGHT}) {
            bool requiredSees = false;
            std::string supplementaryOnly;
            for (const SourceCoverage& s : sources) {
                if (!detail::detectsIn(s, hazardClass, sector)) {
                    continue;
                }
                if (s.role == SourceRole::REQUIRED_FOR_SAFETY) {
                    requiredSees = true;
                } else {
                    supplementaryOnly += (supplementaryOnly.empty() ? "" : ", ") + s.source_id;
                }
            }
            if (requiredSees) {
                continue;
            }
            std::string message = "hazard class '" + hazardClass + "', sector " + toString(sector)
                                  + ": no REQUIRED_FOR_SAFETY source sees it";
            if (!supplementaryOnly.empty()) {
                message += "; only " + supplementaryOnly + " (SUPPLEMENTARY) does, so its loss would remove the protection"
                           " silently - make it REQUIRED_FOR_SAFETY or add a required source that sees this class";
            }
            findings.push_back({sector == Sector::AHEAD, message});
        }
    }
    return findings;
}

// Numeric relations between settings that were chosen independently, and the shared-clock assumption (AD1).
// steadyMinusMonotonicS is the clock probe's result (clock_mapper.h): nullopt = not Linux / no CLOCK_MONOTONIC; tests pass
// their own value, main() uses the real probe.
inline std::vector<ConfigFinding> checkRobotConfig(const RobotConfig& c,
                                                   std::optional<double> steadyMinusMonotonicS = steadyMinusMonotonicSeconds()) {
    std::vector<ConfigFinding> findings;
    if (c.python.time_mode == PerceptionTimeMode::SHARED_CLOCK) {
        // A stamp is used as-is only if the sender's clock is provably the robot's clock; never assumed.
        if (c.python.shared_clock_domain.empty()) {
            findings.push_back({true, "python.time_mode is SHARED_CLOCK but python.shared_clock_domain is empty"});
        }
        if (!steadyMinusMonotonicS) {
            findings.push_back({true, "python.time_mode is SHARED_CLOCK but this platform has no CLOCK_MONOTONIC to check "
                                      "std::chrono::steady_clock against (not Linux): use RELATIVE_AGE"});
        } else if (std::fabs(*steadyMinusMonotonicS) > 0.001) {
            findings.push_back({true, "python.time_mode is SHARED_CLOCK but std::chrono::steady_clock differs from "
                                      "CLOCK_MONOTONIC by " + fmt(*steadyMinusMonotonicS * 1000.0, 3)
                                      + " ms (more than 1 ms): they are not the same clock"});
        }
    }
    if (c.perception.age_compensation_speed_mps < c.cruise_speed_mps) {
        findings.push_back({true, "perception.age_compensation_speed_mps (" + fmt(c.perception.age_compensation_speed_mps)
                                      + ") is below cruise_speed_mps (" + fmt(c.cruise_speed_mps)
                                      + "): old observations would be under-corrected for the distance the robot travels"});
    }
    if (c.python.stale_after_s > c.python.unavailable_after_s) {
        findings.push_back({true, "python.stale_after_s (" + fmt(c.python.stale_after_s)
                                      + ") is above python.unavailable_after_s (" + fmt(c.python.unavailable_after_s) + ")"});
    }
    if (c.pose_history.max_gap_s < 2.0 * c.control_period_s) {
        findings.push_back({true, "pose_history.max_gap_s (" + fmt(c.pose_history.max_gap_s) + ") is below 2 * control_period_s ("
                                      + fmt(2.0 * c.control_period_s)
                                      + "): one late tick would make every pose lookup across it fail"});
    }
    if (c.pose_history.capacity < 2) {
        findings.push_back({true, "pose_history.capacity (" + std::to_string(c.pose_history.capacity)
                                      + ") is below 2: no pose could ever be interpolated"});
    }
    return findings;
}

// Prerequisites of the BODY frame (docs/perception/body-frame-contract.md). They matter ONLY when BODY is switched on: while
// python.body_frame_enabled is false (the default) this returns no finding at all, for any reason - in particular a backend that does
// not know its body yaw does not prevent startup while BODY is off and the Python source is SUPPLEMENTARY (as main() builds it).
// With BODY enabled every violation is an ERROR of its own (main() refuses to start): a motion backend without a body yaw (a BODY frame
// cannot be placed without the pose orientation at the capture time); a pose history that does not cover the longest life of a message
// (capacity * control_period_s < unavailable_after_s + 2 * control_period_s: the pose at T would already be evicted while the message
// still vetoes); a non-finite or negative placement position uncertainty, placement yaw uncertainty or obstacle speed bound (a negative
// or unknown term would lower the conservative bound); no room for even one obstacle per message. checkRobotConfig is not altered.
inline std::vector<ConfigFinding> checkBodyFramePrerequisites(bool backend_knows_body_yaw, const RobotConfig& c) {
    std::vector<ConfigFinding> findings;
    if (!c.python.body_frame_enabled) {
        return findings;
    }
    if (!backend_knows_body_yaw) {
        findings.push_back({true, "python.body_frame_enabled is true but the motion backend does not report its body yaw "
                                  "(IMotionBackend::bodyYaw() is empty): a BODY frame cannot be placed without it"});
    }
    double covered_s = static_cast<double>(c.pose_history.capacity) * c.control_period_s;
    double needed_s = c.python.unavailable_after_s + 2.0 * c.control_period_s;
    if (covered_s < needed_s) {
        findings.push_back({true, "pose_history.capacity (" + std::to_string(c.pose_history.capacity) + ") * control_period_s ("
                                      + fmt(c.control_period_s) + ") covers " + fmt(covered_s) + " s, less than python.unavailable_after_s ("
                                      + fmt(c.python.unavailable_after_s) + ") + 2 * control_period_s = " + fmt(needed_s)
                                      + " s: the pose at a message's capture time would be evicted while the message still vetoes"});
    }
    auto badTerm = [](double v) { return !std::isfinite(v) || v < 0.0; };
    if (badTerm(c.python.placement_position_uncertainty_m)) {
        findings.push_back({true, "python.placement_position_uncertainty_m (" + fmt(c.python.placement_position_uncertainty_m, 3)
                                      + ") must be finite and >= 0"});
    }
    if (badTerm(c.python.placement_yaw_uncertainty_rad)) {
        findings.push_back({true, "python.placement_yaw_uncertainty_rad (" + fmt(c.python.placement_yaw_uncertainty_rad, 3)
                                      + ") must be finite and >= 0"});
    }
    if (badTerm(c.python.obstacle_speed_bound_mps)) {
        findings.push_back({true, "python.obstacle_speed_bound_mps (" + fmt(c.python.obstacle_speed_bound_mps, 3)
                                      + ") must be finite and >= 0"});
    }
    if (c.python.max_obstacles_per_message < 1) {
        findings.push_back({true, "python.max_obstacles_per_message (" + std::to_string(c.python.max_obstacles_per_message)
                                      + ") is below 1: no BODY message could carry an obstacle"});
    }
    return findings;
}

}  // namespace robot
