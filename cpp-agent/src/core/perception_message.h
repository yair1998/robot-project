#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "perception_types.h"

namespace robot {

// Logical contract for local perception produced by a separate (Python) process. Transport-agnostic: whatever
// receiver is added later (see the transport comparison in the Part B report) decodes into this struct and calls
// PythonPerceptionAdapter::offer(). No images - only already-extracted, robot-relative facts. schema_version stays 1:
// nothing is deployed yet, so the number becomes meaningful with the first receiver.
//
// Units and conventions:
//   - distances in meters, angles in radians, ages and uncertainties in milliseconds, capture times in nanoseconds;
//   - frame is "ROBOT" or "BODY":
//       "ROBOT": bearings are relative to the robot's REFERENCE heading (the bearing from the robot to Java's active waypoint),
//                positive to the LEFT. A separate process cannot know that heading, so no real Python source can use this
//                frame; it is unchanged.
//       "BODY":  stated at the CAPTURE instant in the robot's body frame at that instant: origin at the robot position (the
//                reference point of Pose::position), +x along the body yaw (where the body physically points, never the
//                commanded heading), +y to the LEFT; the bearing is counter-clockwise from body +x (positive to the left), the
//                range is the planar distance in metres. The SENDER does the camera-to-body calibration and publishes BODY (the
//                robot knows nothing about the camera); the robot associates the pose it had at the mapped capture time
//                (PoseHistory) and expresses the obstacle in the current navigation frame itself (placement.h).
//                Accepted only when PythonAdapterConfig::body_frame_enabled is true; by default it is false and a "BODY" frame
//                is UNSUPPORTED_FRAME, exactly as before BODY existed.
//   - BODY is hazard-only: it carries obstacles and nothing else. A BODY message with a sector_summary is REJECTED
//     (BODY_WITH_SECTOR_SUMMARY) and so is one with more than max_obstacles_per_message obstacles (TOO_MANY_OBSTACLES, checked
//     before any per-obstacle work). width_m is accepted and ignored. (The ROBOT frame is unchanged, including its summaries.)
//   - cadence (BODY): ONE message per capture, INCLUDING captures with zero obstacles, at >= 5 Hz. Silence is not "no hazards":
//     the last message becomes STALE (it may still veto, it verifies nothing) after stale_after_s and UNAVAILABLE after
//     unavailable_after_s.
//   - session_id is random per sender start; sequence increases within a session (transport order).
//
// Time contract (clock_mapper.h has the clock-domain rules):
//   - capture_time_ns is the ACQUISITION instant - the exposure / driver timestamp of the frame, not the end of processing
//     and not the send time - in the clock named by clock_domain. It is used only when the robot runs SHARED_CLOCK mode
//     and clock_domain equals the configured domain ("linux-clock-monotonic"); a stamp of any other domain is rejected,
//     never converted. Timestamps of different domains are never compared.
//   - capture_uncertainty_ms is the sender's bound on |true capture - stated capture|. A stamp taken in software after the
//     grab must cover the camera and driver pipeline (typically tens of ms). The robot applies a floor on top (unknown is
//     the strictest).
//   - frame_id identifies the capture: strictly increasing within a session, ONE message per capture. A re-sent copy
//     keeps its frame_id and is rejected (DUPLICATE_FRAME): it can never refresh freshness.
//   - sender_age_at_send_ms is how old the measurement was when the message was sent, on the SENDER's own monotonic
//     clock (a duration: no clock offset is involved). It is used only in RELATIVE_AGE mode, the fallback when no clock
//     is shared; the robot then adds an assumed transport-latency bound.
//   - Which of the two is used is chosen by the robot's configuration (PythonAdapterConfig::time_mode), never guessed per
//     message. Whatever the mode, a message whose capture time maps to before the one already held is rejected.
//
// Role (AD9): the first Python source is SUPPLEMENTARY - it may add hazards and verify free space while VALID, and its loss
// alone never stops the robot. An obstacle list never verifies free space (the adapter clears the free range wherever it
// marks a detection), so a detections-only source can veto but never move the robot. REQUIRED_FOR_SAFETY only later, with
// free-space verification, coverage declarations and a validated latency budget.
struct PerceivedObstacle {
    double bearing_rad = 0.0;
    double range_m = 0.0;
    double range_uncertainty_m = 0.0;
    std::optional<double> width_m;
    double confidence = 0.0;   // 0..1
};

struct SectorSummaryEntry {
    SectorState state = SectorState::UNKNOWN;
    std::optional<double> range_m;   // FREE_VERIFIED: verified free up to here; OCCUPIED: the nearest hazard
    double range_uncertainty_m = 0.0;
    double confidence = 0.0;         // 0..1
};

struct PerceptionMessage {
    uint32_t schema_version = 0;
    std::string robot_id;
    std::string session_id;
    uint64_t sequence = 0;
    std::string clock_domain;                       // the clock capture_time_ns is in
    std::optional<int64_t> capture_time_ns;         // the acquisition instant in clock_domain (SHARED_CLOCK mode)
    double capture_uncertainty_ms = 0.0;            // >= 0: bound on |true capture - stated capture|
    uint64_t frame_id = 0;                          // identity of the capture: strictly increasing within a session
    std::optional<double> sender_age_at_send_ms;    // age at send on the sender's clock (RELATIVE_AGE mode only)
    std::string source_id;
    std::string frame;
    std::vector<PerceivedObstacle> obstacles;
    std::optional<std::array<SectorSummaryEntry, kSectorCount>> sector_summary;   // indexed by Sector
};

enum class RejectReason {
    UNKNOWN_SCHEMA_VERSION,
    WRONG_ROBOT_ID,
    UNSUPPORTED_FRAME,
    NON_FINITE_VALUE,
    NEGATIVE_VALUE,           // a negative range, uncertainty, width or age
    CONFIDENCE_OUT_OF_RANGE,
    OUT_OF_ORDER,             // same session and sequence <= the last accepted one, or a lower frame_id in that session,
                              // or (any session) a capture time older than the one already held
    MISSING_TIMESTAMP,        // the configured mode's time is absent (capture_time_ns, or sender_age_at_send_ms)
    CLOCK_DOMAIN_MISMATCH,    // SHARED_CLOCK: clock_domain is not the configured domain
    TIMESTAMP_IN_FUTURE,      // SHARED_CLOCK: the capture lies later than receipt + max_future_s
    DUPLICATE_FRAME,          // same session and the frame_id of the last accepted message: a re-sent capture
    BODY_WITH_SECTOR_SUMMARY, // BODY only: a sector_summary is not allowed (a BODY message is hazard-only)
    TOO_MANY_OBSTACLES,       // BODY only: more than PythonAdapterConfig::max_obstacles_per_message obstacles
    COUNT
};

inline const char* toString(RejectReason r) {
    switch (r) {
        case RejectReason::UNKNOWN_SCHEMA_VERSION: return "UNKNOWN_SCHEMA_VERSION";
        case RejectReason::WRONG_ROBOT_ID: return "WRONG_ROBOT_ID";
        case RejectReason::UNSUPPORTED_FRAME: return "UNSUPPORTED_FRAME";
        case RejectReason::NON_FINITE_VALUE: return "NON_FINITE_VALUE";
        case RejectReason::NEGATIVE_VALUE: return "NEGATIVE_VALUE";
        case RejectReason::CONFIDENCE_OUT_OF_RANGE: return "CONFIDENCE_OUT_OF_RANGE";
        case RejectReason::OUT_OF_ORDER: return "OUT_OF_ORDER";
        case RejectReason::MISSING_TIMESTAMP: return "MISSING_TIMESTAMP";
        case RejectReason::CLOCK_DOMAIN_MISMATCH: return "CLOCK_DOMAIN_MISMATCH";
        case RejectReason::TIMESTAMP_IN_FUTURE: return "TIMESTAMP_IN_FUTURE";
        case RejectReason::DUPLICATE_FRAME: return "DUPLICATE_FRAME";
        case RejectReason::BODY_WITH_SECTOR_SUMMARY: return "BODY_WITH_SECTOR_SUMMARY";
        case RejectReason::TOO_MANY_OBSTACLES: return "TOO_MANY_OBSTACLES";
        case RejectReason::COUNT: break;
    }
    return "?";
}

}  // namespace robot
