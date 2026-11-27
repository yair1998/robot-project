#pragma once

// Clock association for perception messages: what the sender said about WHEN its measurement was taken, mapped to ONE
// robot-clock acquisition time with a half-width uncertainty - or to an explicit reject reason. Nothing here reads a clock:
// the receive time comes from the adapter's IClock, so everything stays deterministic under ManualClock.
//
// AD1 - a shared monotonic clock first, verified, never assumed:
//   1. Processes that share ONE Linux kernel clock (native Linux, or containers on one Docker engine) read the same
//      CLOCK_MONOTONIC: C++ std::chrono::steady_clock (libstdc++) and Python time.monotonic_ns() are then the same clock,
//      same epoch (boot), same unit (ns). That shared domain is named exactly "linux-clock-monotonic".
//   2. Not assumed: steady_clock of libc++ on macOS or of MSVC (other epochs); any process on the HOST side of a VM
//      (Docker Desktop / WSL2: a Windows- or macOS-native Python, Unity) - another domain; a Linux time namespace can offset
//      CLOCK_MONOTONIC per container (see /proc/self/timens_offsets); CLOCK_MONOTONIC_RAW, CLOCK_BOOTTIME and wall clocks
//      are other domains until the sender converts explicitly; camera stacks use their own clocks.
//   3. Python must stamp with time.monotonic_ns(), or a driver timestamp converted to it - never time.time(), datetime or
//      time.process_time().
//   4. "steady_clock == CLOCK_MONOTONIC" is itself only an assumption in C++: checkRobotConfig refuses SHARED_CLOCK mode when
//      steadyMinusMonotonicSeconds() says otherwise, or cannot tell (not Linux).
//   5. A stamp from an unknown domain is REJECTED, never converted by guessing (P2, P8).
// Conservative semantics: acquired_at is the CENTRE of the interval the measurement may have been taken in, uncertainty_s
// its HALF-WIDTH; the conservative age (now - acquired_at) + uncertainty_s drives freshness and age compensation.
// The mode is chosen by configuration (PythonAdapterConfig::time_mode), never guessed per message. Later mappers (an
// offset/drift estimate between two clocks, PTP or chrony for separate computers or host-side Unity) implement the same
// interface; their estimation error belongs in uncertainty_s.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <optional>
#include <string>
#include <utility>

#if defined(__linux__)
#include <time.h>
#endif

#include "clock.h"
#include "perception_message.h"

namespace robot {

// What the sender stated. capture_ns: the acquisition instant in `domain`; age_at_send_s: how old the measurement was
// when the message was sent, on the sender's own clock (a duration, so no clock offset is involved).
struct SenderTime {
    std::string domain;
    std::optional<int64_t> capture_ns;
    std::optional<double> age_at_send_s;
    double declared_uncertainty_s = 0.0;   // the sender's bound on |true capture - stated capture|
};

struct MappedTime {
    SteadyTime acquired_at{};   // CENTRE, robot clock
    double uncertainty_s = 0.0; // HALF-WIDTH
};

class IClockMapper {
public:
    virtual ~IClockMapper() = default;
    // nullopt and *why set when the stated time cannot be associated safely.
    virtual std::optional<MappedTime> map(const SenderTime& sender, SteadyTime received_at, RejectReason* why) const = 0;
};

// The primary path: the sender stamps in the robot's own clock domain, so the mapping is the identity.
class SharedClockMapper final : public IClockMapper {
public:
    SharedClockMapper(std::string domain, double min_uncertainty_s, double max_future_s)
        : domain_(std::move(domain)), min_uncertainty_s_(min_uncertainty_s), max_future_s_(max_future_s) {}

    std::optional<MappedTime> map(const SenderTime& s, SteadyTime received_at, RejectReason* why) const override {
        if (s.domain != domain_) {
            *why = RejectReason::CLOCK_DOMAIN_MISMATCH;
            return std::nullopt;
        }
        if (!s.capture_ns) {
            *why = RejectReason::MISSING_TIMESTAMP;
            return std::nullopt;
        }
        SteadyTime capture = SteadyTime{} + std::chrono::duration_cast<SteadyTime::duration>(std::chrono::nanoseconds(*s.capture_ns));
        if (capture > plusSeconds(received_at, max_future_s_)) {
            *why = RejectReason::TIMESTAMP_IN_FUTURE;   // a clock that is not ours, or a broken stamp - never clamped
            return std::nullopt;
        }
        return MappedTime{capture, std::max(s.declared_uncertainty_s, min_uncertainty_s_)};
    }

private:
    std::string domain_;
    double min_uncertainty_s_;
    double max_future_s_;
};

// The fallback (today's behaviour made explicit): no shared clock, only the sender's age at send time plus an assumed
// bound on the send-to-receive delay. The delay lies somewhere in [0, bound], so the centre moves back by bound / 2 and the
// half-width grows by bound / 2. With bound 0 and floor 0 it reproduces acquired_at = received_at - age exactly.
class RelativeAgeMapper final : public IClockMapper {
public:
    RelativeAgeMapper(double min_uncertainty_s, double assumed_max_transport_latency_s)
        : min_uncertainty_s_(min_uncertainty_s), bound_s_(assumed_max_transport_latency_s) {}

    std::optional<MappedTime> map(const SenderTime& s, SteadyTime received_at, RejectReason* why) const override {
        if (!s.age_at_send_s) {
            *why = RejectReason::MISSING_TIMESTAMP;
            return std::nullopt;
        }
        return MappedTime{plusSeconds(received_at, -(*s.age_at_send_s + bound_s_ / 2.0)),
                          std::max(s.declared_uncertainty_s, min_uncertainty_s_) + bound_s_ / 2.0};
    }

private:
    double min_uncertainty_s_;
    double bound_s_;
};

// steady_clock - CLOCK_MONOTONIC in seconds: 0 when steady_clock::now() falls inside a bracket of two CLOCK_MONOTONIC reads,
// else the distance to the bracket. nullopt where CLOCK_MONOTONIC does not exist (not Linux): the assumption cannot be checked.
inline std::optional<double> steadyMinusMonotonicSeconds() {
#if defined(__linux__)
    auto read = [] {
        timespec ts{};
        clock_gettime(CLOCK_MONOTONIC, &ts);
        return static_cast<double>(ts.tv_sec) + static_cast<double>(ts.tv_nsec) * 1e-9;
    };
    double before = read();
    double steady = Seconds(std::chrono::steady_clock::now().time_since_epoch()).count();
    double after = read();
    if (steady < before) return steady - before;
    if (steady > after) return steady - after;
    return 0.0;
#else
    return std::nullopt;
#endif
}

}  // namespace robot
