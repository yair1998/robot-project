#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "clock_mapper.h"
#include "geometry.h"
#include "log.h"
#include "perception_message.h"
#include "robot_config.h"
#include "robot_context.h"
#include "sensor_provider.h"

namespace robot {

// Why a BODY message could not be placed with the robot pose at its capture time (contract 4.7). When several causes apply the
// FIRST in this declaration order wins. The whole message is then handled by the fallback: every obstacle is vetoed in all three
// sectors at its stated range, with the robot-motion and obstacle-motion margins (never dropped: unknown is the strictest).
enum class PlacementFallback {
    NO_CONTEXT,      // no robot context was pushed, or its `now` differs from the snapshot's (a stale context is never used)
    NO_HISTORY,      // the context carries no pose history (a wiring defect)
    EMPTY,           // poseAt(T): nothing recorded yet
    TOO_OLD,         // poseAt(T): T is before the oldest retained sample
    TOO_NEW,         // poseAt(T): T is after the newest sample (never extrapolated)
    GAP_TOO_LARGE,   // poseAt(T): the samples around T are further apart than the history may interpolate
    NO_YAW,          // the pose at T has no body yaw (also: a bracket whose yaw step is too large)
    NO_REFERENCE,    // neither a reference heading nor a body yaw in the context
    COUNT
};

inline const char* toString(PlacementFallback r) {
    switch (r) {
        case PlacementFallback::NO_CONTEXT: return "NO_CONTEXT";
        case PlacementFallback::NO_HISTORY: return "NO_HISTORY";
        case PlacementFallback::EMPTY: return "EMPTY";
        case PlacementFallback::TOO_OLD: return "TOO_OLD";
        case PlacementFallback::TOO_NEW: return "TOO_NEW";
        case PlacementFallback::GAP_TOO_LARGE: return "GAP_TOO_LARGE";
        case PlacementFallback::NO_YAW: return "NO_YAW";
        case PlacementFallback::NO_REFERENCE: return "NO_REFERENCE";
        case PlacementFallback::COUNT: break;
    }
    return "?";
}

enum class PlacementMode {
    NONE,       // nothing was placed: no message, an UNAVAILABLE one, a message with zero obstacles, or a ROBOT-frame message
    PLACED,     // every obstacle was placed with the pose at the capture time
    FALLBACK    // the message could not be placed: it is vetoed in all three sectors (see PlacementFallback)
};

inline const char* toString(PlacementMode m) {
    switch (m) {
        case PlacementMode::NONE: return "NONE";
        case PlacementMode::PLACED: return "PLACED";
        case PlacementMode::FALLBACK: return "FALLBACK";
    }
    return "?";
}

// What happened to ONE obstacle of the latest snapshot.
struct ObstaclePlacement {
    Point world;                      // PLACED: the world point at the capture time (zero in a fallback: it is unknown there)
    double range_m = 0.0;             // PLACED: the range from the CURRENT robot position; FALLBACK: the sender's range
    double bearing_rad = 0.0;         // PLACED: relative to the current reference heading; FALLBACK: 0 (unknown)
    Sector sector = Sector::AHEAD;    // PLACED and not skipped: the sector it was marked in (a fallback marks all three)
    bool skipped_behind = false;      // behind the robot, its uncertainty region cannot reach forward: no hazard
    bool retained_behind = false;     // nominally behind, but its uncertainty region reaches forward: kept, classified by the bound
    double range_reduction_m = 0.0;   // what LocalPerception subtracts from the range (stored as the reading's range_uncertainty_m)
    double spatial_bound_m = 0.0;     // PLACED: the radius used to classify it (equal to range_reduction_m); FALLBACK: 0
};

// The diagnostics of the latest snapshot (a copy; for tests and for the M3 scenarios). Diagnostic only: nothing in here feeds back
// into what snapshot() returns.
struct PlacementDiagnostics {
    PlacementMode mode = PlacementMode::NONE;
    PlacementFallback reason = PlacementFallback::NO_CONTEXT;   // meaningful only in FALLBACK mode
    std::vector<ObstaclePlacement> obstacles;                   // empty in NONE mode
};

struct AdapterStats {
    uint64_t offered = 0;
    uint64_t accepted = 0;
    uint64_t replaced_unconsumed = 0;   // accepted messages overwritten before any snapshot used them (burst)
    uint64_t snapshots = 0;
    std::array<uint64_t, static_cast<int>(RejectReason::COUNT)> rejected{};

    // BODY placement, counted per snapshot of a USABLE observation (VALID, or STALE, with at least one obstacle). UNAVAILABLE
    // and empty snapshots, and ROBOT-frame ones, increment none of these.
    uint64_t placed_snapshots = 0;      // snapshots whose obstacles were all placed with the capture-time pose
    uint64_t placed_obstacles = 0;      // obstacles marked as a hazard in one sector (retained ones included)
    uint64_t behind_skipped = 0;        // obstacles skipped as behind the robot (no hazard)
    uint64_t behind_retained = 0;       // obstacles nominally behind but kept because their uncertainty reaches forward
    std::array<uint64_t, static_cast<int>(PlacementFallback::COUNT)> fallback_snapshots{};   // per reason
    uint64_t fallback_obstacles = 0;    // obstacles vetoed by a fallback (each in all three sectors)

    uint64_t rejectedTotal() const {
        uint64_t n = 0;
        for (uint64_t r : rejected) n += r;
        return n;
    }
};

// ISensorProvider fed by an external perception process. ONE slot, latest wins: a burst can never build a backlog of
// old frames, and offer() never waits for the consumer. offer() maps the sender's time ONCE (clock_mapper.h, the mode of
// config.time_mode) to an acquisition time (centre) and a half-width uncertainty on the robot clock; snapshot() reports
// VALID / STALE / UNAVAILABLE from the conservative age (now - acquired_at) + uncertainty. A message is rejected - and
// changes nothing, not the slot, not the session state - when it repeats or precedes the last capture of its session
// (frame_id), or when its capture time is older than the one held, whatever its session: a re-sent frame never refreshes
// freshness, and a late message never replaces newer data. Only the transport that would call offer() is not part of it.
//
// Two frames (perception_message.h):
//   "ROBOT" - sector-relative to the reference heading; mapped to sector hazards exactly as it always was.
//   "BODY"  - (opt-in: PythonAdapterConfig::body_frame_enabled) stated at the capture instant in the robot's body frame. snapshot()
//             places every obstacle with the robot pose AT CAPTURE TIME (PoseHistory, via the pushed RobotContext) and expresses
//             it in the CURRENT navigation reference frame, then hands LocalPerception ordinary sector hazards (hazard-only: a
//             BODY message never verifies free space). The robot's own motion since the capture is applied exactly (a transform);
//             every remaining uncertainty is added once, under its own name (placement.h, the uncertainty ledger). A message that
//             cannot be placed is not dropped: it vetoes in all three sectors for as long as the freshness lifecycle lets the
//             message live (PlacementFallback). Everything is recomputed from the stored message at every snapshot (stateless).
class PythonPerceptionAdapter final : public ISensorProvider {
public:
    // corridor_half_width_m: an obstacle whose lateral offset is within this is in the robot's forward swept
    // corridor and therefore AHEAD, whatever its angle (robot half width + clearance margin).
    // log: optional, for the edge-triggered placement lines only ("[python] placement fallback: ...", "... persists ...",
    // "... restored"). It is called from the control thread, after the adapter mutex is released, and must not block. Nothing
    // connects one in main() yet (the first live caller of offer() is the M2 receiver); tests connect a capturing sink. The
    // adapter behaves identically with and without it.
    PythonPerceptionAdapter(PythonAdapterConfig config, double corridor_half_width_m, const IClock& clock, LogSink log = {});

    const std::string& id() const override { return config_.source_id; }

    // Validates and, if valid, replaces the slot. Returns the reject reason, or nullopt when accepted. Any thread.
    std::optional<RejectReason> offer(const PerceptionMessage& message);

    // The robot's state for this tick (BODY placement needs it). Control thread only, once per tick, before the snapshot of the
    // same tick. Not locked on purpose: it is written here and read in snapshot(), and both run on the control thread; offer()
    // (any other thread) never touches it, and stats() / lastPlacement() read only mutex-guarded state.
    void setRobotContext(const RobotContext& context) override;

    // Control thread only (it reads the pushed context without a lock).
    SensorObservation snapshot(SteadyTime now) override;

    AdapterStats stats() const;

    // A copy of the diagnostics of the latest snapshot (mode, fallback reason, per-obstacle placement). Any thread.
    PlacementDiagnostics lastPlacement() const;

private:
    struct Slot {
        PerceptionMessage message;
        SteadyTime received_at{};
        MappedTime mapped;        // the robot-clock acquisition time (centre) and its half-width
        bool consumed = false;
    };

    // What one snapshot did, handed to publish() in one piece.
    struct SnapshotOutcome {
        PlacementDiagnostics diagnostics;
        uint64_t placed_obstacles = 0;
        uint64_t behind_skipped = 0;
        uint64_t behind_retained = 0;
        uint64_t fallback_obstacles = 0;
    };

    std::optional<RejectReason> validateLocked(const PerceptionMessage& message, SteadyTime received_at,
                                               MappedTime* mapped) const;
    // BODY frame: places (or falls back), fills obs.sectors, sets obs.time_terms_included for a placed observation.
    SnapshotOutcome placeBody(const Slot& slot, SteadyTime now, double age_s, SensorObservation& obs) const;
    // Under the mutex: counters, the latest diagnostics, the episode/log state; then, after the mutex is released, the log lines.
    void publish(SnapshotOutcome&& outcome, SteadyTime now);

    PythonAdapterConfig config_;
    double corridor_half_width_m_;
    const IClock& clock_;
    LogSink log_;
    std::unique_ptr<IClockMapper> mapper_;   // SharedClockMapper or RelativeAgeMapper, chosen once from config_.time_mode

    // Control thread only (see setRobotContext): the latest context and whether any was ever pushed.
    std::optional<RobotContext> context_;

    mutable std::mutex mutex_;   // guards everything below; held only for a validation, one mapping, one message copy, the counters
    std::optional<Slot> slot_;
    std::string session_id_;
    std::optional<uint64_t> last_sequence_;
    std::optional<uint64_t> last_frame_id_;   // of the last accepted message, in session_id_
    AdapterStats stats_;
    PlacementDiagnostics last_placement_;
    // Edge-triggered logging state. Diagnostic only: it decides which line is written, never what snapshot() returns.
    bool previous_was_fallback_ = false;
    PlacementFallback previous_reason_ = PlacementFallback::NO_CONTEXT;
    SteadyTime episode_start_{};              // the first snapshot of the current run of consecutive FALLBACK snapshots
    bool episode_escalated_ = false;
};

}  // namespace robot
