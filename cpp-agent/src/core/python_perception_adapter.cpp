#include "python_perception_adapter.h"

#include <algorithm>
#include <cmath>
#include <utility>

#include "geometry.h"
#include "placement.h"

namespace robot {

namespace {

bool finite(double v) { return std::isfinite(v); }

void markOccupied(SectorReading& s, double range, double uncertainty, double confidence) {
    // Keep the reading whose conservative range (range - uncertainty) is the smallest.
    bool closer = s.state != SectorState::OCCUPIED || !s.hazard_range_m
                  || range - uncertainty < *s.hazard_range_m - s.range_uncertainty_m.value_or(0.0);
    s.state = SectorState::OCCUPIED;
    if (closer) {
        s.hazard_range_m = range;
        s.range_uncertainty_m = uncertainty;
        s.confidence = confidence;
    }
    s.free_range_m.reset();   // a detection list never verifies the space in front of the obstacle
}

// The ONE place where an obstacle becomes a sector hazard, shared by both frames (the allowed refactor of the BODY work):
//   - the ROBOT path passes spatial_bound_m = 0 and range_reduction_m = the sender's range uncertainty: the legacy rule, bit for
//     bit (classifySector with rho == 0 is "skip beyond +-pi/2, |lateral| <= corridor -> AHEAD, else LEFT/RIGHT by the sign");
//   - the BODY path passes the spatial bound of the placed point and its range reduction (placement.h).
// Returns the decision; the sector is marked unless the obstacle is skipped as behind the robot.
SectorDecision markObstacle(std::array<SectorReading, kSectorCount>& sectors, double range_m, double bearing_rad,
                            double spatial_bound_m, double range_reduction_m, double confidence, double corridor_half_width_m) {
    SectorDecision d = classifySector(range_m, bearing_rad, spatial_bound_m, corridor_half_width_m);
    if (!d.skipped) {
        markOccupied(sectors[index(d.sector)], range_m, range_reduction_m, confidence);
    }
    return d;
}

}  // namespace

PythonPerceptionAdapter::PythonPerceptionAdapter(PythonAdapterConfig config, double corridor_half_width_m,
                                                 const IClock& clock, LogSink log)
    : config_(std::move(config)), corridor_half_width_m_(corridor_half_width_m), clock_(clock), log_(std::move(log)) {
    if (config_.time_mode == PerceptionTimeMode::SHARED_CLOCK) {
        mapper_ = std::make_unique<SharedClockMapper>(config_.shared_clock_domain, config_.min_capture_uncertainty_s,
                                                      config_.max_future_s);
    } else {
        mapper_ = std::make_unique<RelativeAgeMapper>(config_.min_capture_uncertainty_s,
                                                      config_.assumed_max_transport_latency_s);
    }
}

std::optional<RejectReason> PythonPerceptionAdapter::validateLocked(const PerceptionMessage& m, SteadyTime received_at,
                                                                    MappedTime* mapped) const {
    if (m.schema_version != config_.schema_version) return RejectReason::UNKNOWN_SCHEMA_VERSION;
    if (m.robot_id != config_.expected_robot_id) return RejectReason::WRONG_ROBOT_ID;
    // "BODY" is accepted in addition to "ROBOT" only when it is switched on; otherwise it is unsupported, exactly as before.
    const bool body = m.frame == "BODY" && config_.body_frame_enabled;
    if (m.frame != "ROBOT" && !body) return RejectReason::UNSUPPORTED_FRAME;
    if (body) {
        // Right after the frame check and before any per-obstacle loop, so an oversized message costs O(1).
        if (m.sector_summary) return RejectReason::BODY_WITH_SECTOR_SUMMARY;
        if (m.obstacles.size() > config_.max_obstacles_per_message) return RejectReason::TOO_MANY_OBSTACLES;
    }

    if (m.sender_age_at_send_ms && !finite(*m.sender_age_at_send_ms)) return RejectReason::NON_FINITE_VALUE;
    if (m.sender_age_at_send_ms && *m.sender_age_at_send_ms < 0.0) return RejectReason::NEGATIVE_VALUE;
    if (!finite(m.capture_uncertainty_ms)) return RejectReason::NON_FINITE_VALUE;
    if (m.capture_uncertainty_ms < 0.0) return RejectReason::NEGATIVE_VALUE;
    for (const PerceivedObstacle& o : m.obstacles) {
        if (!finite(o.bearing_rad) || !finite(o.range_m) || !finite(o.range_uncertainty_m) || !finite(o.confidence)
                || (o.width_m && !finite(*o.width_m))) {
            return RejectReason::NON_FINITE_VALUE;
        }
        if (o.range_m < 0.0 || o.range_uncertainty_m < 0.0 || (o.width_m && *o.width_m < 0.0)) {
            return RejectReason::NEGATIVE_VALUE;
        }
        if (o.confidence < 0.0 || o.confidence > 1.0) return RejectReason::CONFIDENCE_OUT_OF_RANGE;
    }
    if (m.sector_summary) {
        for (const SectorSummaryEntry& e : *m.sector_summary) {
            if (!finite(e.range_uncertainty_m) || !finite(e.confidence) || (e.range_m && !finite(*e.range_m))) {
                return RejectReason::NON_FINITE_VALUE;
            }
            if (e.range_uncertainty_m < 0.0 || (e.range_m && *e.range_m < 0.0)) return RejectReason::NEGATIVE_VALUE;
            if (e.confidence < 0.0 || e.confidence > 1.0) return RejectReason::CONFIDENCE_OUT_OF_RANGE;
        }
    }

    // Transport order: a new session (a restarted sender) resets sequence tracking, so it is never locked out.
    bool sameSession = m.session_id == session_id_;
    if (sameSession && last_sequence_ && m.sequence <= *last_sequence_) {
        return RejectReason::OUT_OF_ORDER;
    }
    // Capture identity: one message per capture, frame ids strictly increasing within a session.
    if (sameSession && last_frame_id_) {
        if (m.frame_id == *last_frame_id_) return RejectReason::DUPLICATE_FRAME;
        if (m.frame_id < *last_frame_id_) return RejectReason::OUT_OF_ORDER;
    }
    // Clock association, once per message (never per snapshot).
    SenderTime sender;
    sender.domain = m.clock_domain;
    sender.capture_ns = m.capture_time_ns;
    if (m.sender_age_at_send_ms) {
        sender.age_at_send_s = *m.sender_age_at_send_ms / 1000.0;
    }
    sender.declared_uncertainty_s = m.capture_uncertainty_ms / 1000.0;
    RejectReason why = RejectReason::COUNT;
    std::optional<MappedTime> t = mapper_->map(sender, received_at, &why);
    if (!t) return why;
    // Capture order in ANY session: a late message (an older capture, also from an older session) never replaces newer data.
    if (slot_ && t->acquired_at < slot_->mapped.acquired_at) return RejectReason::OUT_OF_ORDER;
    *mapped = *t;
    return std::nullopt;
}

std::optional<RejectReason> PythonPerceptionAdapter::offer(const PerceptionMessage& message) {
    SteadyTime receivedAt = clock_.now();
    std::lock_guard<std::mutex> lock(mutex_);
    ++stats_.offered;
    MappedTime mapped;
    std::optional<RejectReason> reject = validateLocked(message, receivedAt, &mapped);
    if (reject) {
        ++stats_.rejected[static_cast<int>(*reject)];
        return reject;   // nothing else changes: not the slot, not the session, sequence or frame tracking
    }
    if (slot_ && !slot_->consumed) {
        ++stats_.replaced_unconsumed;
    }
    session_id_ = message.session_id;
    last_sequence_ = message.sequence;
    last_frame_id_ = message.frame_id;
    slot_ = Slot{message, receivedAt, mapped, false};
    ++stats_.accepted;
    return std::nullopt;
}

void PythonPerceptionAdapter::setRobotContext(const RobotContext& context) {
    context_ = context;   // control thread only, like snapshot(): no lock needed (see the header)
}

PythonPerceptionAdapter::SnapshotOutcome PythonPerceptionAdapter::placeBody(const Slot& slot, SteadyTime now, double age_s,
                                                                            SensorObservation& obs) const {
    SnapshotOutcome out;
    const std::vector<PerceivedObstacle>& obstacles = slot.message.obstacles;
    if (obs.validity == Validity::UNAVAILABLE || obstacles.empty()) {
        return out;   // mode NONE: no placement and no pose lookup; an UNAVAILABLE observation contributes nothing
    }

    // Everything the placement needs, checked in the contract's precedence order (first match wins).
    std::optional<PlacementFallback> why;
    PoseLookup look;
    if (!context_ || context_->now != now) {
        why = PlacementFallback::NO_CONTEXT;   // a context of another tick is never used
    } else if (context_->history == nullptr) {
        why = PlacementFallback::NO_HISTORY;
    } else {
        look = context_->history->poseAt(slot.mapped.acquired_at);   // once per snapshot; no adapter lock is held
        switch (look.status) {
            case PoseLookupStatus::EMPTY: why = PlacementFallback::EMPTY; break;
            case PoseLookupStatus::TOO_OLD: why = PlacementFallback::TOO_OLD; break;
            case PoseLookupStatus::TOO_NEW: why = PlacementFallback::TOO_NEW; break;
            case PoseLookupStatus::GAP_TOO_LARGE: why = PlacementFallback::GAP_TOO_LARGE; break;
            case PoseLookupStatus::OK_EXACT:
            case PoseLookupStatus::OK_INTERPOLATED:
                if (!look.pose.body_yaw_rad) {
                    why = PlacementFallback::NO_YAW;
                } else if (!context_->reference_heading_rad && !context_->body_yaw_rad) {
                    why = PlacementFallback::NO_REFERENCE;
                }
                break;
        }
    }

    out.diagnostics.obstacles.reserve(obstacles.size());
    if (why) {
        // The fallback: no pose is known, so neither the robot's nor the obstacle's motion can be applied geometrically. Every
        // obstacle vetoes in ALL THREE sectors at its stated range (no behind skip: the geometry is unknown). The adapter adds the
        // obstacle's possible motion v_o * max(0, age_s) to the sender's range uncertainty; time_terms_included stays false, so
        // LocalPerception adds the generic robot-motion term max(0, age_s) * v_r on top (a bound only under assumption A1):
        //   fused hazard_m = max(0, range - u_s - (v_r + v_o) * max(0, age_s)), each speed bound once.
        out.diagnostics.mode = PlacementMode::FALLBACK;
        out.diagnostics.reason = *why;
        const double obstacle_motion = detail::strictTerm(config_.obstacle_speed_bound_mps) * detail::strictTerm(age_s);
        for (const PerceivedObstacle& o : obstacles) {
            const double reduction = o.range_uncertainty_m + obstacle_motion;
            for (Sector s : {Sector::AHEAD, Sector::LEFT, Sector::RIGHT}) {
                markOccupied(obs.sectors[index(s)], o.range_m, reduction, o.confidence);
            }
            ObstaclePlacement p;
            p.range_m = o.range_m;
            p.range_reduction_m = reduction;
            out.diagnostics.obstacles.push_back(p);
        }
        out.fallback_obstacles = obstacles.size();
        return out;
    }

    // Placed: the robot's known ego-motion between T and now is exact geometry (pose at T from the history, pose now from the
    // control loop); every remaining effect is one named term of the ledger (placement.h).
    const RobotContext& ctx = *context_;
    const double psi = *look.pose.body_yaw_rad;
    const double reference = ctx.reference_heading_rad ? *ctx.reference_heading_rad : *ctx.body_yaw_rad;
    out.diagnostics.mode = PlacementMode::PLACED;
    obs.time_terms_included = true;   // the generic age term must not be added on top (it would count the ego-motion twice)
    for (const PerceivedObstacle& o : obstacles) {
        ObstaclePlacement p;
        p.world = bodyToWorld(look.pose.position, psi, o.range_m, o.bearing_rad);
        RangeBearing rb = worldToReference(p.world, ctx.position, reference);
        PlacementLedgerInputs in;
        in.u_s = o.range_uncertainty_m;
        in.u_pos = config_.placement_position_uncertainty_m;
        in.u_yaw = config_.placement_yaw_uncertainty_rad;
        in.r_meas = o.range_m;   // the sender's ORIGINAL measured range, not the current one
        in.delta_s = slot.mapped.uncertainty_s;
        in.v_r = ctx.robot_speed_bound_mps;   // the ASSUMED robot speed bound (A1)
        in.v_o = config_.obstacle_speed_bound_mps;
        in.age_s = age_s;
        PlacementLedger ledger = placementLedger(in);
        SectorDecision d = markObstacle(obs.sectors, rb.range_m, rb.bearing_rad, ledger.spatial_bound_m,
                                        ledger.range_reduction_m, o.confidence, corridor_half_width_m_);
        p.range_m = rb.range_m;
        p.bearing_rad = rb.bearing_rad;
        p.sector = d.sector;
        p.skipped_behind = d.skipped;
        p.retained_behind = d.retained_behind;
        p.range_reduction_m = ledger.range_reduction_m;
        p.spatial_bound_m = ledger.spatial_bound_m;
        if (d.skipped) {
            ++out.behind_skipped;
        } else {
            ++out.placed_obstacles;
            if (d.retained_behind) {
                ++out.behind_retained;
            }
        }
        out.diagnostics.obstacles.push_back(p);
    }
    return out;
}

void PythonPerceptionAdapter::publish(SnapshotOutcome&& outcome, SteadyTime now) {
    std::vector<std::string> lines;   // written AFTER the mutex is released
    {
        std::lock_guard<std::mutex> lock(mutex_);
        const PlacementMode mode = outcome.diagnostics.mode;
        const PlacementFallback reason = outcome.diagnostics.reason;
        if (mode == PlacementMode::PLACED) {
            ++stats_.placed_snapshots;
        } else if (mode == PlacementMode::FALLBACK) {
            ++stats_.fallback_snapshots[static_cast<size_t>(reason)];
        }
        stats_.placed_obstacles += outcome.placed_obstacles;
        stats_.behind_skipped += outcome.behind_skipped;
        stats_.behind_retained += outcome.behind_retained;
        stats_.fallback_obstacles += outcome.fallback_obstacles;

        // Edge-triggered lines, never one per tick. This state only decides which line is written; it never changes what
        // snapshot() returns. An episode is a run of consecutive FALLBACK snapshots; any snapshot that is not FALLBACK ends it.
        if (mode == PlacementMode::FALLBACK) {
            if (!previous_was_fallback_) {
                episode_start_ = now;
                episode_escalated_ = false;
                lines.push_back(std::string("[python] placement fallback: ") + toString(reason));
            } else if (reason != previous_reason_) {
                lines.push_back(std::string("[python] placement fallback: ") + toString(reason));
            }
            double elapsed = secondsBetween(episode_start_, now);
            if (!episode_escalated_ && elapsed >= config_.unavailable_after_s) {
                episode_escalated_ = true;   // once per episode
                lines.push_back(std::string("[python] placement fallback persists: ") + toString(reason) + " for " + fmt(elapsed, 1)
                                + " s - all sectors vetoed while frames keep arriving");
            }
            previous_was_fallback_ = true;
            previous_reason_ = reason;
        } else {
            if (mode == PlacementMode::PLACED && previous_was_fallback_) {
                lines.push_back("[python] placement restored");
            }
            previous_was_fallback_ = false;
        }
        last_placement_ = std::move(outcome.diagnostics);
    }
    if (log_) {
        for (const std::string& line : lines) {
            log_(line);
        }
    }
}

SensorObservation PythonPerceptionAdapter::snapshot(SteadyTime now) {
    SensorObservation obs;
    obs.source_id = config_.source_id;
    obs.frame = Frame::ROBOT;

    std::optional<Slot> slot;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        ++stats_.snapshots;
        if (slot_) {
            slot_->consumed = true;
            slot = slot_;
        }
    }
    if (!slot) {
        obs.validity = Validity::UNAVAILABLE;
        obs.detail = "no message received";
        publish(SnapshotOutcome{}, now);
        return obs;
    }

    // The conservative age: from the robot-clock acquisition centre, plus its half-width. Both are robot-clock values
    // (mapped once in offer()), so nothing from the sender's clock is compared with the local clock here.
    obs.acquired_at = slot->mapped.acquired_at;
    obs.time_uncertainty_s = slot->mapped.uncertainty_s;
    double age = secondsBetween(obs.acquired_at, now) + obs.time_uncertainty_s;
    if (age <= config_.stale_after_s) {
        obs.validity = Validity::VALID;
    } else if (age <= config_.unavailable_after_s) {
        obs.validity = Validity::STALE;
        obs.detail = "age " + std::to_string(age) + " s";
    } else {
        obs.validity = Validity::UNAVAILABLE;
        obs.detail = "silent for " + std::to_string(age) + " s";
    }

    if (slot->message.frame == "BODY") {
        publish(placeBody(*slot, now, age, obs), now);
        return obs;
    }

    for (const PerceivedObstacle& o : slot->message.obstacles) {
        markObstacle(obs.sectors, o.range_m, o.bearing_rad, 0.0, o.range_uncertainty_m, o.confidence, corridor_half_width_m_);
    }
    if (slot->message.sector_summary) {
        for (int i = 0; i < kSectorCount; ++i) {
            const SectorSummaryEntry& e = (*slot->message.sector_summary)[i];
            SectorReading& s = obs.sectors[i];
            if (e.state == SectorState::OCCUPIED) {
                markOccupied(s, e.range_m.value_or(0.0), e.range_uncertainty_m, e.confidence);
            } else if (e.state == SectorState::FREE_VERIFIED && e.range_m && s.state != SectorState::OCCUPIED) {
                // Detections win over a free summary; a free claim without a range verifies nothing.
                s.state = SectorState::FREE_VERIFIED;
                s.free_range_m = *e.range_m;
                s.range_uncertainty_m = e.range_uncertainty_m;
                s.confidence = e.confidence;
            }
        }
    }
    publish(SnapshotOutcome{}, now);
    return obs;
}

AdapterStats PythonPerceptionAdapter::stats() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return stats_;
}

PlacementDiagnostics PythonPerceptionAdapter::lastPlacement() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return last_placement_;
}

}  // namespace robot
