#pragma once

// Bounded history of the robot's pose on the robot's monotonic clock: "where was the robot at time T" is answered for
// data older than the current tick (a camera frame captured at T, a log line, a replay) - or refused explicitly. It never
// extrapolates and never invents an orientation.
//
// Clock domain. T is always robot-clock time: SteadyTime here, int64 milliseconds on the wire (Telemetry.timestamp, where 0
// is a valid instant), arbitrary epoch, meaningful only within one robot process lifetime. Another process's timestamp is
// never compared with it directly: clock_mapper.h maps what a perception sender stated (a capture stamp in a SHARED kernel
// clock domain, or - the fallback - its age at send time plus a transport bound) to ONE robot-clock time T with a half-width
// uncertainty delta, or rejects it. The position error delta adds is about speed * delta and belongs in the observation's
// uncertainty. Java sees robot poses only in the robot's domain. The requirement is that an observation is associated with
// a pose in the ROBOT's clock domain, whoever does it (the C++ robot today, in the BODY path of PythonPerceptionAdapter; Java
// ingestion later): it uses the robot-domain time T, never another process's timestamp. This class only makes "the robot
// pose at robot time T" answerable, reliably or with an explicit refusal.
//
// Pose association for a perception observation (AD8; implemented in M1 by the BODY path of PythonPerceptionAdapter, see
// placement.h and docs/perception/body-frame-contract.md). The existing "ROBOT" frame is relative to the REFERENCE heading
// (the bearing to the active waypoint), which a sender cannot know and must not be asked for. A real Python source reports in
// a BODY frame at its capture time (origin at the position at capture, x forward, y left, bearings counter-clockwise
// positive; the SENDER does the camera -> body calibration); the robot composes body -> world (position and body yaw from
// poseAt at the MAPPED capture time) -> the sector frame now. The adapter accepts BODY only when python.body_frame_enabled is
// set (default off); with it off nothing from Python can be placed. poseAt decides:
//   OK_EXACT / OK_INTERPOLATED with a yaw   -> use position and body yaw; add speed * uncertainty_s to the position uncertainty
//   OK_* without a yaw                      -> cannot be placed in the world: never used to verify free space (P2, P3)
//   TOO_NEW (capture after the newest pose) -> not a verdict: retry on the next tick while the conservative age is inside
//                                              stale_after_s; NEVER extrapolate
//   TOO_OLD, GAP_TOO_LARGE, EMPTY           -> reject the placement with an explicit, counted reason; never silently use
//                                              "the current pose"
// DECIDED (R8, M1): a HAZARD that cannot be placed is not dropped - that would lose a veto. The whole message is vetoed in ALL
// THREE sectors at its stated range, reduced by the robot's possible motion (the generic age * speed term of LocalPerception)
// and the obstacle's possible motion (v_o * age), and counted with its reason (PlacementFallback). The fallback is stateless:
// recomputed from the stored message at every snapshot (a cause that clears is retried automatically), it adds no latch and no
// timer, and it lives exactly as long as the message does (VALID, then STALE veto-only, then UNAVAILABLE).
//
// Frames: world W in metres (Java's graph and waypoints); yaw counter-clockwise from +x in radians, in (-pi, pi].
// body_yaw_rad is where the body physically points (IMotionBackend::bodyYaw), never the commanded heading
// (Pose::heading_rad) or the bearing to the waypoint.
//
// Thread safety: one internal mutex, held only inside these methods. The control thread is the only writer; any thread
// may read. record() never allocates: the ring is sized once in the constructor and the oldest sample is evicted.

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <optional>
#include <vector>

#include "clock.h"
#include "geometry.h"

namespace robot {

struct PoseSample {
    SteadyTime t{};                       // robot-clock instant that position and yaw refer to
    Point position;                       // world frame W, metres
    std::optional<double> body_yaw_rad;   // physical body orientation in W; absent = unknown (never 0 by default)
};

enum class PoseLookupStatus {
    OK_EXACT,          // the query time is a sample's time
    OK_INTERPOLATED,   // between two adjacent samples at most max_gap_s apart
    EMPTY,             // nothing recorded
    TOO_OLD,           // before the oldest retained sample (never recorded, or evicted)
    TOO_NEW,           // after the newest sample: never extrapolated; the caller may retry after the next tick
    GAP_TOO_LARGE      // the bracketing samples are more than max_gap_s apart
};

inline const char* toString(PoseLookupStatus s) {
    switch (s) {
        case PoseLookupStatus::OK_EXACT: return "OK_EXACT";
        case PoseLookupStatus::OK_INTERPOLATED: return "OK_INTERPOLATED";
        case PoseLookupStatus::EMPTY: return "EMPTY";
        case PoseLookupStatus::TOO_OLD: return "TOO_OLD";
        case PoseLookupStatus::TOO_NEW: return "TOO_NEW";
        case PoseLookupStatus::GAP_TOO_LARGE: return "GAP_TOO_LARGE";
    }
    return "?";
}

struct PoseLookup {
    PoseLookupStatus status = PoseLookupStatus::EMPTY;
    PoseSample pose;   // meaningful only for OK_*: pose.t is the query time; its yaw is absent when it is not reliable
};

enum class PoseRecordResult {
    ACCEPTED,
    DUPLICATE_IGNORED,                // the same time with identical data (idempotent)
    REJECTED_OUT_OF_ORDER,            // older than the newest sample
    REJECTED_CONFLICTING_DUPLICATE,   // the same time with different data: the stored sample stays
    REJECTED_INVALID                  // a non-finite position or yaw
};

// UNCALIBRATED placeholders; the robot's values live in RobotConfig::pose_history.
struct PoseHistoryConfig {
    size_t capacity = 128;                 // about 25 s at 5 Hz
    double max_gap_s = 0.5;                // the widest bracket that may be interpolated (2.5 control periods)
    double max_yaw_step_rad = kPi / 2.0;   // a yaw change at least this large across a bracket is ambiguous: no yaw
};

// Rejections are counted for diagnostics, never thrown.
struct PoseHistoryStats {
    uint64_t accepted = 0;
    uint64_t duplicates = 0;
    uint64_t conflicting = 0;
    uint64_t out_of_order = 0;
    uint64_t invalid = 0;
};

class PoseHistory {
public:
    explicit PoseHistory(PoseHistoryConfig config) : config_(config), slots_(std::max<size_t>(config.capacity, 1)) {}

    PoseRecordResult record(const PoseSample& sample) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (!std::isfinite(sample.position.x) || !std::isfinite(sample.position.y)
            || (sample.body_yaw_rad && !std::isfinite(*sample.body_yaw_rad))) {
            ++stats_.invalid;
            return PoseRecordResult::REJECTED_INVALID;
        }
        PoseSample s = sample;
        if (s.body_yaw_rad) {
            s.body_yaw_rad = normalizeAngle(*s.body_yaw_rad);
        }
        if (count_ > 0) {
            const PoseSample& newest = at(count_ - 1);
            if (s.t < newest.t) {
                ++stats_.out_of_order;
                return PoseRecordResult::REJECTED_OUT_OF_ORDER;
            }
            if (s.t == newest.t) {
                if (s.position.x == newest.position.x && s.position.y == newest.position.y
                    && s.body_yaw_rad == newest.body_yaw_rad) {
                    ++stats_.duplicates;
                    return PoseRecordResult::DUPLICATE_IGNORED;
                }
                ++stats_.conflicting;
                return PoseRecordResult::REJECTED_CONFLICTING_DUPLICATE;
            }
        }
        if (count_ < slots_.size()) {
            slots_[(head_ + count_) % slots_.size()] = s;
            ++count_;
        } else {
            slots_[head_] = s;   // the ring is full: the oldest sample is evicted
            head_ = (head_ + 1) % slots_.size();
        }
        ++stats_.accepted;
        return PoseRecordResult::ACCEPTED;
    }

    PoseLookup poseAt(SteadyTime t) const {
        std::lock_guard<std::mutex> lock(mutex_);
        PoseLookup out;
        out.pose.t = t;
        if (count_ == 0) {
            out.status = PoseLookupStatus::EMPTY;
            return out;
        }
        if (t < at(0).t) {
            out.status = PoseLookupStatus::TOO_OLD;
            return out;
        }
        if (t > at(count_ - 1).t) {
            out.status = PoseLookupStatus::TOO_NEW;
            return out;
        }
        size_t lo = 0;   // the first sample at or after t
        size_t hi = count_ - 1;
        while (lo < hi) {
            size_t mid = (lo + hi) / 2;
            if (at(mid).t < t) {
                lo = mid + 1;
            } else {
                hi = mid;
            }
        }
        const PoseSample& b = at(lo);
        if (b.t == t) {
            out.status = PoseLookupStatus::OK_EXACT;
            out.pose = b;
            return out;
        }
        const PoseSample& a = at(lo - 1);   // lo >= 1: t is after the oldest sample
        double gap = secondsBetween(a.t, b.t);
        if (gap > config_.max_gap_s) {
            out.status = PoseLookupStatus::GAP_TOO_LARGE;
            return out;
        }
        double f = secondsBetween(a.t, t) / gap;
        out.status = PoseLookupStatus::OK_INTERPOLATED;
        out.pose.position = {a.position.x + f * (b.position.x - a.position.x), a.position.y + f * (b.position.y - a.position.y)};
        if (a.body_yaw_rad && b.body_yaw_rad) {
            double step = normalizeAngle(*b.body_yaw_rad - *a.body_yaw_rad);   // the shortest arc
            if (std::fabs(step) < std::min(config_.max_yaw_step_rad, kPi)) {  // exactly 180 deg is always ambiguous
                out.pose.body_yaw_rad = normalizeAngle(*a.body_yaw_rad + f * step);
            }
        }
        return out;
    }

    size_t size() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return count_;
    }

    std::optional<SteadyTime> oldest() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return count_ == 0 ? std::nullopt : std::optional<SteadyTime>(at(0).t);
    }

    std::optional<SteadyTime> newest() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return count_ == 0 ? std::nullopt : std::optional<SteadyTime>(at(count_ - 1).t);
    }

    PoseHistoryStats stats() const {
        std::lock_guard<std::mutex> lock(mutex_);
        return stats_;
    }

private:
    const PoseSample& at(size_t i) const { return slots_[(head_ + i) % slots_.size()]; }   // i-th oldest; lock held

    PoseHistoryConfig config_;
    mutable std::mutex mutex_;
    std::vector<PoseSample> slots_;
    size_t head_ = 0;    // index of the oldest sample
    size_t count_ = 0;
    PoseHistoryStats stats_;
};

}  // namespace robot
