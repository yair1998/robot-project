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

}  // namespace robot
