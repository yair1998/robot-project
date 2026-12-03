// ROBOT-frame golden trace (task rule 13, decision D13, test r01).
//
// What it pins: today's behaviour of PythonPerceptionAdapter + LocalPerception + ControlCore for ROBOT-frame input,
// as a text trace with every number at 9 decimals and every enum by name. The data file
// (tests/data/robot_frame_golden.txt) was generated ONCE, from the code as it was before any BODY-frame work, and is
// compared exactly at every later gate. It is never regenerated, edited or "updated to match": if the trace differs,
// the product code is wrong.
//
// Deliberately uses ONLY APIs that exist in the unmodified tree (ManualClock, PythonPerceptionAdapter offer/stats,
// LocalPerception, ControlCore with SimulatedMotionBackend, TelemetryChannel, CommandMailbox and a small scripted
// provider), so that this file compiles unchanged at every later gate. It does not include local_nav_test.cpp; the
// construction pattern of that file's Bed is copied.
//
// Scenario (no randomness, no wall clock): two runs of 60 ticks at the configured control period, one per time mode
// (RELATIVE_AGE with sender_age_at_send_ms, SHARED_CLOCK with capture stamps). A waypoint 10 m ahead; the direct sensor
// (REQUIRED_FOR_SAFETY) reports clear to 8 m with confidence 0.9 except for scripted windows; ROBOT-frame messages
// through the adapter (SUPPLEMENTARY): a hazard AHEAD that ends in avoidance, hazards LEFT and RIGHT, sector summaries
// with FREE_VERIFIED, frames that age into STALE (veto-only) and UNAVAILABLE, a burst that replaces an unconsumed slot, a
// sender restart (new session), and at least one rejected message per existing RejectReason value (also a "BODY" frame:
// by default it is unsupported, exactly as before BODY existed).
//
// Modes:   (default)    compare the trace with the data file line by line; print the first 5 differing lines; exit 1
//          --generate   write the data file ONLY if it does not exist (refuses otherwise)
//          --print      print the trace to stdout, write nothing (for inspecting a failed compare)

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "core/clock.h"
#include "core/command_mailbox.h"
#include "core/control_core.h"
#include "core/local_perception.h"
#include "core/motion_backend.h"
#include "core/python_perception_adapter.h"
#include "core/robot_config.h"
#include "core/telemetry_channel.h"

#ifndef GOLDEN_FILE
#error "GOLDEN_FILE must be defined by the build (path of tests/data/robot_frame_golden.txt)"
#endif

using namespace robot;

namespace {

constexpr int kTicks = 60;
constexpr const char* kSharedDomain = "linux-clock-monotonic";

// %.9f, never "-0.000000000" (a negative zero is the same number).
std::string f9(double v) {
    if (v == 0.0) {
        v = 0.0;
    }
    char buffer[64];
    std::snprintf(buffer, sizeof(buffer), "%.9f", v);
    return buffer;
}

std::string opt9(const std::optional<double>& v) { return v ? f9(*v) : std::string("-"); }

[[noreturn]] void scenarioError(const std::string& what) {
    std::cerr << "SCENARIO ERROR: " << what << std::endl;
    std::exit(3);
}

// The required source: clear to 8 m with confidence 0.9, except for the windows the script switches on.
class DirectSensor final : public ISensorProvider {
public:
    const std::string& id() const override { return id_; }

    SensorObservation snapshot(SteadyTime now) override {
        SensorObservation o;
        o.source_id = id_;
        o.validity = Validity::VALID;
        o.confidence = 0.9;
        o.acquired_at = now;   // a new acquisition on every tick
        for (int i = 0; i < kSectorCount; ++i) {
            o.sectors[i] = clearSector();
        }
        if (ahead_hazard_m) {
            SectorReading r;
            r.state = SectorState::OCCUPIED;
            r.hazard_range_m = *ahead_hazard_m;
            r.free_range_m = *ahead_hazard_m;   // free up to the hazard
            r.range_uncertainty_m = 0.0;
            r.confidence = 0.9;
            o.sectors[index(Sector::AHEAD)] = r;
        }
        if (left_unknown) {
            o.sectors[index(Sector::LEFT)] = SectorReading{};
        }
        return o;
    }

    std::optional<double> ahead_hazard_m;   // window: a hazard AHEAD
    bool left_unknown = false;              // window: the required sensor cannot verify LEFT

private:
    static SectorReading clearSector() {
        SectorReading r;
        r.state = SectorState::FREE_VERIFIED;
        r.free_range_m = 8.0;
        r.range_uncertainty_m = 0.0;
        r.confidence = 0.9;
        return r;
    }

    std::string id_ = "direct";
};

int64_t nsOf(SteadyTime t) {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count();
}

PerceivedObstacle ob(double bearing, double range, double uncertainty, double confidence) {
    PerceivedObstacle o;
    o.bearing_rad = bearing;
    o.range_m = range;
    o.range_uncertainty_m = uncertainty;
    o.confidence = confidence;
    return o;
}

SectorSummaryEntry entry(SectorState state, std::optional<double> range, double uncertainty, double confidence) {
    SectorSummaryEntry e;
    e.state = state;
    e.range_m = range;
    e.range_uncertainty_m = uncertainty;
    e.confidence = confidence;
    return e;
}

// Builds and offers messages in one of the two time modes and keeps the accepted session / sequence / frame bookkeeping.
struct Feeder {
    ManualClock& clock;
    PythonPerceptionAdapter& adapter;
    bool shared;
    std::string session = "s1";
    uint64_t last_seq = 0;
    uint64_t last_frame = 0;

    // A valid ROBOT message, captured `age_s` seconds before now, with the next sequence / frame id of the session.
    PerceptionMessage make(double age_s, double capture_uncertainty_ms = 20.0) const {
        PerceptionMessage m;
        m.schema_version = 1;
        m.robot_id = "robot-1";
        m.session_id = session;
        m.sequence = last_seq + 1;
        m.frame_id = last_frame + 1;
        m.source_id = "py-golden";
        m.frame = "ROBOT";
        m.capture_uncertainty_ms = capture_uncertainty_ms;
        if (shared) {
            m.clock_domain = kSharedDomain;
            m.capture_time_ns = nsOf(plusSeconds(clock.now(), -age_s));
        } else {
            m.sender_age_at_send_ms = age_s * 1000.0;
        }
        return m;
    }

    void accept(const PerceptionMessage& m) {
        std::optional<RejectReason> r = adapter.offer(m);
        if (r) {
            scenarioError(std::string("a message meant to be accepted was rejected: ") + toString(*r));
        }
        last_seq = m.sequence;
        last_frame = m.frame_id;
    }

    void reject(const PerceptionMessage& m, RejectReason expected) {
        std::optional<RejectReason> r = adapter.offer(m);
        if (!r || *r != expected) {
            scenarioError(std::string("expected rejection ") + toString(expected) + ", got "
                          + (r ? toString(*r) : "ACCEPTED"));
        }
    }

    void newSession(const std::string& id) {
        session = id;
        last_seq = 0;
        last_frame = 0;
    }
};

// What happens before tick k (the tick instant): direct sensor windows and the messages offered.
void script(int k, Feeder& f, DirectSensor& direct) {
    direct.ahead_hazard_m.reset();
    direct.left_unknown = false;
    if (k >= 46 && k <= 48) {
        direct.ahead_hazard_m = 0.95;   // the required sensor sees a hazard AHEAD: a latched local stop, then its release
    }
    if (k >= 53 && k <= 60) {
        direct.left_unknown = true;     // the required sensor cannot verify LEFT: avoidance must not choose it
    }

    switch (k) {
        case 3: {   // A: a hazard straight ahead: slowing, then avoidance as the compensated range shrinks; later STALE, UNAVAILABLE
            PerceptionMessage m = f.make(0.05);
            m.obstacles.push_back(ob(0.0, 2.2, 0.10, 0.8));
            f.accept(m);
            break;
        }
        case 5: {
            PerceptionMessage m = f.make(0.05);
            m.schema_version = 2;
            f.reject(m, RejectReason::UNKNOWN_SCHEMA_VERSION);
            break;
        }
        case 6: {
            PerceptionMessage m = f.make(0.05);
            m.robot_id = "robot-2";
            f.reject(m, RejectReason::WRONG_ROBOT_ID);
            break;
        }
        case 7: {
            PerceptionMessage m = f.make(0.05);
            m.frame = "MAP";
            f.reject(m, RejectReason::UNSUPPORTED_FRAME);
            break;
        }
        case 8: {   // by default (no BODY switch) a BODY frame is unsupported, exactly as before BODY existed
            PerceptionMessage m = f.make(0.05);
            m.frame = "BODY";
            m.obstacles.push_back(ob(0.0, 2.0, 0.0, 0.9));
            f.reject(m, RejectReason::UNSUPPORTED_FRAME);
            break;
        }
        case 9: {
            PerceptionMessage m = f.make(0.05);
            m.obstacles.push_back(ob(0.0, std::numeric_limits<double>::quiet_NaN(), 0.0, 0.9));
            f.reject(m, RejectReason::NON_FINITE_VALUE);
            break;
        }
        case 10: {
            PerceptionMessage m = f.make(0.05);
            m.obstacles.push_back(ob(0.0, -1.0, 0.0, 0.9));
            f.reject(m, RejectReason::NEGATIVE_VALUE);
            break;
        }
        case 11: {
            PerceptionMessage m = f.make(0.05);
            m.obstacles.push_back(ob(0.0, 2.0, 0.0, 1.5));
            f.reject(m, RejectReason::CONFIDENCE_OUT_OF_RANGE);
            break;
        }
        case 12: {   // the same sequence again
            PerceptionMessage m = f.make(0.05);
            m.sequence = f.last_seq;
            f.reject(m, RejectReason::OUT_OF_ORDER);
            break;
        }
        case 13: {   // a higher sequence but the frame id of the last capture: a re-sent copy
            PerceptionMessage m = f.make(0.05);
            m.frame_id = f.last_frame;
            f.reject(m, RejectReason::DUPLICATE_FRAME);
            break;
        }
        case 14: {   // the configured mode's time is absent
            PerceptionMessage m = f.make(0.05);
            m.sender_age_at_send_ms.reset();
            m.capture_time_ns.reset();
            f.reject(m, RejectReason::MISSING_TIMESTAMP);
            break;
        }
        case 15: {
            if (f.shared) {
                PerceptionMessage m = f.make(0.05);
                m.clock_domain = "python-time-time";
                f.reject(m, RejectReason::CLOCK_DOMAIN_MISMATCH);
            }
            break;
        }
        case 16: {
            if (f.shared) {
                PerceptionMessage m = f.make(-1.0);   // captured one second in the future
                f.reject(m, RejectReason::TIMESTAMP_IN_FUTURE);
            }
            break;
        }
        case 18: {   // B: LEFT, RIGHT, a behind obstacle, the corridor boundary, exactly +pi/2, just beyond it
            PerceptionMessage m = f.make(0.10);
            m.obstacles.push_back(ob(0.9, 1.8, 0.05, 0.9));              // LEFT (lateral 1.41)
            m.obstacles.push_back(ob(-0.7, 2.5, 0.0, 0.6));              // RIGHT (lateral -1.61)
            m.obstacles.push_back(ob(2.0, 1.0, 0.0, 0.9));               // behind: skipped
            m.obstacles.push_back(ob(0.15, 3.0, 0.2, 0.7));              // lateral 0.4488 <= 0.45: AHEAD
            m.obstacles.push_back(ob(0.16, 3.0, 0.0, 0.7));              // lateral 0.4783 > 0.45: LEFT
            m.obstacles.push_back(ob(kPi / 2.0, 2.2, 0.0, 0.5));         // exactly +pi/2: not skipped, LEFT
            m.obstacles.push_back(ob(-1.6, 1.0, 0.0, 0.9));              // beyond -pi/2: skipped
            m.obstacles.push_back(ob(2.5, 0.0, 0.0, 0.9));               // range 0 and beyond +pi/2: skipped, never a hazard
            f.accept(m);
            break;
        }
        case 26: {   // C: a sector summary only: FREE_VERIFIED AHEAD and LEFT, a hazard RIGHT
            PerceptionMessage m = f.make(0.08);
            m.sector_summary.emplace();
            (*m.sector_summary)[index(Sector::AHEAD)] = entry(SectorState::FREE_VERIFIED, 5.0, 0.0, 0.9);
            (*m.sector_summary)[index(Sector::LEFT)] = entry(SectorState::FREE_VERIFIED, 4.0, 0.1, 0.8);
            (*m.sector_summary)[index(Sector::RIGHT)] = entry(SectorState::OCCUPIED, 2.0, 0.05, 0.7);
            f.accept(m);
            break;
        }
        case 32: {   // D: two hazards in one sector (the smaller conservative range wins) and a summary that detections override
            PerceptionMessage m = f.make(0.06);
            m.obstacles.push_back(ob(0.0, 3.0, 0.5, 0.6));
            m.obstacles.push_back(ob(0.05, 3.4, 0.0, 0.9));
            m.sector_summary.emplace();
            (*m.sector_summary)[index(Sector::AHEAD)] = entry(SectorState::FREE_VERIFIED, 6.0, 0.0, 0.9);
            (*m.sector_summary)[index(Sector::RIGHT)] = entry(SectorState::FREE_VERIFIED, 3.5, 0.0, 0.95);
            f.accept(m);
            break;
        }
        case 38: {   // a burst: three accepted messages with no tick between them; the latest replaces the unconsumed slot
            PerceptionMessage e1 = f.make(0.06);
            e1.obstacles.push_back(ob(0.0, 1.9, 0.10, 0.8));
            f.accept(e1);
            PerceptionMessage e2 = f.make(0.04);
            e2.obstacles.push_back(ob(0.0, 1.7, 0.05, 0.8));
            e2.sector_summary.emplace();
            (*e2.sector_summary)[index(Sector::LEFT)] = entry(SectorState::OCCUPIED, std::nullopt, 0.0, 0.8);   // no range: immediate
            f.accept(e2);
            PerceptionMessage e3 = f.make(0.02);
            e3.obstacles.push_back(ob(0.0, 1.4, 0.05, 0.8));
            e3.obstacles.push_back(ob(-0.6, 1.2, 0.0, 0.8));
            f.accept(e3);
            break;
        }
        case 40: {   // a sender restart: a new session resets sequence tracking
            f.newSession("s2");
            PerceptionMessage m = f.make(0.05);
            m.obstacles.push_back(ob(-1.0, 1.1, 0.05, 0.9));
            f.accept(m);
            break;
        }
        case 43: {   // a late message: its capture is older than the one held
            PerceptionMessage m = f.make(1.0);
            f.reject(m, RejectReason::OUT_OF_ORDER);
            break;
        }
        case 53: {   // G: a hazard AHEAD while LEFT is not verified by the required sensor: avoidance must pick RIGHT
            PerceptionMessage m = f.make(0.05);
            m.obstacles.push_back(ob(0.0, 2.6, 0.05, 0.8));
            f.accept(m);
            break;
        }
        default:
            break;
    }
}

std::string traceLine(const std::string& run, int tick, const ControlCore& core, const TelemetrySnapshot& tel) {
    const LocalPerceptionState& p = core.lastPerception();
    const SafetyOutput& s = core.lastSafety();
    std::string line = run + " T" + (tick < 10 ? "0" : "") + std::to_string(tick);
    line += " pos=" + f9(tel.position.x) + "," + f9(tel.position.y);
    line += std::string(" nav=") + toString(core.lastNav().state);
    line += std::string(" safety=") + toString(s.status);
    line += " speed=" + f9(s.speed_mps) + " measured=" + f9(tel.measured_speed_mps);
    line += std::string(" cause=") + toString(s.stop_cause);
    line += " src=";
    for (size_t i = 0; i < p.sources.size(); ++i) {
        const SourceStatus& src = p.sources[i];
        line += (i == 0 ? "" : ",") + src.id + ":" + toString(src.validity) + ":" + f9(src.age_s);
    }
    static const Sector kSectors[kSectorCount] = {Sector::AHEAD, Sector::LEFT, Sector::RIGHT};
    for (Sector sector : kSectors) {
        const FusedSector& f = p.sectors[index(sector)];
        line += std::string(" ") + toString(sector) + "=" + toString(f.state) + ":" + opt9(f.hazard_m) + ":" + opt9(f.free_m)
                + ":" + (f.new_evidence ? "1" : "0");
    }
    line += " nearest=" + opt9(p.nearest_m) + " req=" + (p.required_valid ? "1" : "0");
    return line;
}

struct NamedReason {
    const char* name;
    RejectReason reason;
};

// The 11 reasons that existed when the golden trace was generated, BY NAME (never an index, never COUNT): reasons added
// later do not change the text.
const NamedReason kReasons[] = {
    {"UNKNOWN_SCHEMA_VERSION", RejectReason::UNKNOWN_SCHEMA_VERSION},
    {"WRONG_ROBOT_ID", RejectReason::WRONG_ROBOT_ID},
    {"UNSUPPORTED_FRAME", RejectReason::UNSUPPORTED_FRAME},
    {"NON_FINITE_VALUE", RejectReason::NON_FINITE_VALUE},
    {"NEGATIVE_VALUE", RejectReason::NEGATIVE_VALUE},
    {"CONFIDENCE_OUT_OF_RANGE", RejectReason::CONFIDENCE_OUT_OF_RANGE},
    {"OUT_OF_ORDER", RejectReason::OUT_OF_ORDER},
    {"MISSING_TIMESTAMP", RejectReason::MISSING_TIMESTAMP},
    {"CLOCK_DOMAIN_MISMATCH", RejectReason::CLOCK_DOMAIN_MISMATCH},
    {"TIMESTAMP_IN_FUTURE", RejectReason::TIMESTAMP_IN_FUTURE},
    {"DUPLICATE_FRAME", RejectReason::DUPLICATE_FRAME},
};
constexpr size_t kReasonCount = sizeof(kReasons) / sizeof(kReasons[0]);

// One run: the same script in one time mode. Appends the per-tick lines and the final statistics to `out`; the per-reason
// reject counts are added to `totals` (parallel to kReasons).
void runScenario(const std::string& run, bool shared, std::vector<std::string>& out,
                 std::array<uint64_t, kReasonCount>& totals) {
    RobotConfig cfg;
    PythonAdapterConfig python = cfg.python;
    if (shared) {
        python.time_mode = PerceptionTimeMode::SHARED_CLOCK;
        python.min_capture_uncertainty_s = 0.010;
    } else {
        python.time_mode = PerceptionTimeMode::RELATIVE_AGE;
        python.assumed_max_transport_latency_s = 0.040;
    }
    cfg.python = python;

    ManualClock clock;
    clock.advance(100.0);
    SimulatedMotionBackend motion(cfg.motion);
    CommandMailbox mailbox;
    TelemetryChannel telemetry;
    DirectSensor direct;
    PythonPerceptionAdapter adapter(cfg.python, cfg.nav.robot_half_width_m + cfg.nav.clearance_margin_m, clock);
    LocalPerception perception(cfg.perception, {{&direct, SourceRole::REQUIRED_FOR_SAFETY},
                                                {&adapter, SourceRole::SUPPLEMENTARY}});
    ControlCore core(cfg, clock, motion, mailbox, perception, nullptr, telemetry, [](const std::string&) {});
    Feeder feeder{clock, adapter, shared};

    out.push_back("# run " + run + (shared ? " SHARED_CLOCK" : " RELATIVE_AGE") + ": " + std::to_string(kTicks)
                  + " ticks, waypoint (10,0), period " + f9(cfg.control_period_s) + " s");
    mailbox.post(JavaCommand{JavaCommandType::REROUTE, 1, 1.0, Point{10.0, 0.0}});
    for (int k = 1; k <= kTicks; ++k) {
        clock.advance(cfg.control_period_s);
        script(k, feeder, direct);
        core.tick();
        out.push_back(traceLine(run, k, core, *telemetry.latest()));
    }

    AdapterStats st = adapter.stats();
    out.push_back(run + " STATS offered=" + std::to_string(st.offered) + " accepted=" + std::to_string(st.accepted)
                  + " replaced_unconsumed=" + std::to_string(st.replaced_unconsumed)
                  + " snapshots=" + std::to_string(st.snapshots));
    std::string rejected = run + " REJECTED";
    for (size_t i = 0; i < kReasonCount; ++i) {
        uint64_t n = st.rejected[static_cast<size_t>(kReasons[i].reason)];
        rejected += std::string(" ") + kReasons[i].name + "=" + std::to_string(n);
        totals[i] += n;
    }
    out.push_back(rejected);
}

bool fileExists(const std::string& path) {
    std::ifstream f(path, std::ios::binary);
    return f.good();
}

std::vector<std::string> readLines(const std::string& path) {
    std::vector<std::string> lines;
    std::ifstream f(path, std::ios::binary);
    std::string line;
    while (std::getline(f, line)) {
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();   // a checkout may have changed the line endings; the content is what counts
        }
        lines.push_back(line);
    }
    return lines;
}

}  // namespace

int main(int argc, char** argv) {
    bool generate = false;
    bool print = false;
    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--generate") == 0) {
            generate = true;
        } else if (std::strcmp(argv[i], "--print") == 0) {
            print = true;
        } else {
            std::cerr << "unknown argument: " << argv[i] << std::endl;
            return 2;
        }
    }

    std::vector<std::string> trace;
    std::array<uint64_t, kReasonCount> totals{};
    runScenario("REL", false, trace, totals);
    runScenario("SHD", true, trace, totals);
    for (size_t i = 0; i < kReasonCount; ++i) {
        if (totals[i] == 0) {
            scenarioError(std::string("the scenario never exercised the rejection ") + kReasons[i].name);
        }
    }

    const std::string path = GOLDEN_FILE;
    if (print) {
        for (const std::string& line : trace) {
            std::cout << line << "\n";
        }
        return 0;
    }
    if (generate) {
        if (fileExists(path)) {
            std::cerr << "REFUSED: " << path << " already exists. The golden trace is generated once and never regenerated."
                      << std::endl;
            return 2;
        }
        std::ofstream f(path, std::ios::binary);
        for (const std::string& line : trace) {
            f << line << "\n";
        }
        f.close();
        if (!f) {
            std::cerr << "could not write " << path << std::endl;
            return 2;
        }
        std::cout << "wrote " << trace.size() << " lines to " << path << std::endl;
        return 0;
    }

    if (!fileExists(path)) {
        std::cerr << "FAIL: golden file missing: " << path << std::endl;
        return 1;
    }
    std::vector<std::string> golden = readLines(path);
    size_t common = std::min(golden.size(), trace.size());
    size_t differing = 0;
    for (size_t i = 0; i < common; ++i) {
        if (golden[i] == trace[i]) {
            continue;
        }
        if (++differing <= 5) {
            std::cout << "DIFF at line " << (i + 1) << " (" << trace[i].substr(0, trace[i].find(' ', trace[i].find(' ') + 1)) << ")" << std::endl;
            std::cout << "  golden: " << golden[i] << std::endl;
            std::cout << "  actual: " << trace[i] << std::endl;
        }
    }
    if (golden.size() != trace.size()) {
        std::cout << "FAIL: the golden file has " << golden.size() << " lines, the trace has " << trace.size() << std::endl;
        return 1;
    }
    if (differing != 0) {
        std::cout << "FAIL: " << differing << " of " << golden.size() << " lines differ from the golden trace" << std::endl;
        return 1;
    }
    std::cout << "robot-frame golden trace: IDENTICAL (" << golden.size() << " lines, " << path << ")" << std::endl;
    return 0;
}
