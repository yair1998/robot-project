#include "local_perception.h"

#include <algorithm>
#include <utility>

namespace robot {

namespace {

void takeMin(std::optional<double>& target, double value) {
    if (!target || value < *target) {
        target = value;
    }
}

// The robot keeps moving while an observation ages: a range measured age_s ago may have shrunk by speed * age_s.
void compensateAge(SensorObservation& obs, double age_s, double speed_mps) {
    double extra = std::max(0.0, age_s) * speed_mps;
    if (extra <= 0.0) {
        return;
    }
    for (SectorReading& s : obs.sectors) {
        if (s.state != SectorState::UNKNOWN) {
            s.range_uncertainty_m = s.range_uncertainty_m.value_or(0.0) + extra;
        }
    }
}

// A stale frame may still veto: its hazards stand, but it verifies no free space (an old "free" says nothing about now).
void vetoOnly(SensorObservation& obs) {
    for (SectorReading& s : obs.sectors) {
        if (s.state == SectorState::OCCUPIED) {
            s.free_range_m.reset();
        } else {
            s = SectorReading{};
        }
    }
}

}  // namespace

LocalPerception::LocalPerception(PerceptionConfig config, std::vector<PerceptionSource> sources)
    : config_(config), sources_(std::move(sources)), last_acquired_(sources_.size()), seen_(sources_.size(), false) {}

void LocalPerception::setRobotContext(const RobotContext& context) {
    for (const PerceptionSource& source : sources_) {
        source.provider->setRobotContext(context);
    }
}

LocalPerceptionState LocalPerception::update(SteadyTime now) {
    LocalPerceptionState state;
    std::vector<SensorObservation> valid;
    std::vector<bool> validIsNew;   // parallel to `valid`: a VALID source's measurement not delivered before
    bool anyRequired = false;
    bool requiredOk = true;

    size_t sourceIndex = 0;
    for (const PerceptionSource& source : sources_) {
        SensorObservation obs = source.provider->snapshot(now);
        size_t i0 = sourceIndex++;
        SourceStatus status;
        status.id = source.provider->id();
        status.role = source.role;
        status.validity = obs.validity;
        // The conservative age: an uncertain acquisition time counts as its oldest possible instant.
        status.age_s = obs.validity == Validity::UNAVAILABLE ? 0.0
                                                             : secondsBetween(obs.acquired_at, now) + obs.time_uncertainty_s;
        status.detail = obs.detail;

        if (obs.frame != Frame::ROBOT) {
            status.validity = Validity::INVALID;
            status.detail = "unsupported frame";
        } else if (status.validity == Validity::VALID && source.role == SourceRole::REQUIRED_FOR_SAFETY
                   && status.age_s > config_.max_required_age_s) {
            status.validity = Validity::STALE;
            status.detail = "older than " + std::to_string(config_.max_required_age_s) + " s";
        }
        if (obs.emergency_input) {
            state.emergency = true;   // a hardware safety condition counts even from a degraded source
        }
        if (source.role == SourceRole::REQUIRED_FOR_SAFETY) {
            anyRequired = true;
            if (status.validity != Validity::VALID) {
                requiredOk = false;
                if (state.invalid_reason.empty()) {
                    state.invalid_reason = status.id + " " + toString(status.validity)
                                           + (status.detail.empty() ? "" : " (" + status.detail + ")");
                }
            }
        }
        if (status.validity == Validity::VALID) {
            if (!obs.time_terms_included) {   // a provider that accounted for time itself must not get the generic term on top
                compensateAge(obs, status.age_s, config_.age_compensation_speed_mps);
            }
            valid.push_back(obs);
            bool isNew = !seen_[i0] || obs.acquired_at != last_acquired_[i0];   // tracked per source
            if (isNew) {
                seen_[i0] = true;
                last_acquired_[i0] = obs.acquired_at;
            }
            validIsNew.push_back(isNew);
        } else if (status.validity == Validity::STALE && source.role == SourceRole::SUPPLEMENTARY && obs.frame == Frame::ROBOT) {
            vetoOnly(obs);
            if (!obs.time_terms_included) {
                compensateAge(obs, status.age_s, config_.age_compensation_speed_mps);
            }
            valid.push_back(obs);
            validIsNew.push_back(false);   // a stale frame may veto, never counts as new evidence
        }
        state.sources.push_back(status);
    }
    state.required_valid = anyRequired && requiredOk;
    if (!anyRequired) {
        state.invalid_reason = "no required source configured";
    }

    for (int i = 0; i < kSectorCount; ++i) {
        FusedSector& fused = state.sectors[i];
        bool occupied = false;
        bool confidentFree = false;
        std::optional<double> freeEvidence;   // conservative free distance any confident valid source verified

        for (size_t k = 0; k < valid.size(); ++k) {
            const SectorReading& r = valid[k].sectors[i];
            double uncertainty = r.range_uncertainty_m.value_or(0.0);
            bool confident = r.confidence && *r.confidence >= config_.min_confidence_for_free;
            if (r.state == SectorState::OCCUPIED) {
                occupied = true;
                // A hazard without a range is treated as immediate.
                takeMin(fused.hazard_m, std::max(0.0, r.hazard_range_m.value_or(0.0) - uncertainty));
            } else if (r.state == SectorState::FREE_VERIFIED && confident && r.free_range_m) {
                confidentFree = true;
            }
            if (confident && r.free_range_m && r.state != SectorState::UNKNOWN) {
                takeMin(freeEvidence, std::max(0.0, *r.free_range_m - uncertainty));
                if (validIsNew[k]) {
                    fused.new_evidence = true;   // this source's free-space evidence for THIS sector is a new measurement
                }
            }
        }

        if (occupied) {
            fused.state = SectorState::OCCUPIED;
            // Free space is verified only as far as a confident source saw it, and never beyond the hazard.
            if (freeEvidence) {
                fused.free_m = std::min(*freeEvidence, *fused.hazard_m);
            }
        } else if (confidentFree) {
            fused.state = SectorState::FREE_VERIFIED;
            fused.free_m = freeEvidence;
        }

        if (fused.hazard_m) {
            takeMin(state.nearest_m, *fused.hazard_m);
        } else if (fused.state == SectorState::FREE_VERIFIED && fused.free_m) {
            takeMin(state.nearest_m, *fused.free_m);
        }
    }
    return state;
}

}  // namespace robot
