// Deterministic tests of the local perception / navigation / safety core.
// No network, no sleeps: a ManualClock and direct calls to ControlCore::tick(). Exit code 1 on any failure.
// Scenario numbers follow B-STEP 9 of the task; extras follow its "Also test" list.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <functional>
#include <future>
#include <iostream>
#include <limits>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "core/clock.h"
#include "core/command_mailbox.h"
#include "core/control_core.h"
#include "core/local_perception.h"
#include "core/motion_backend.h"
#include "core/pose_history.h"
#include "core/python_perception_adapter.h"
#include "core/robot_config.h"
#include "core/simulated_sensor_provider.h"
#include "core/source_coverage.h"
#include "core/stopping_model.h"
#include "core/telemetry_channel.h"

using namespace robot;

namespace {

int g_pass = 0;
int g_fail = 0;

void check(const std::string& description, bool condition) {
    if (condition) {
        ++g_pass;
        std::cout << "  PASS: " << description << std::endl;
    } else {
        ++g_fail;
        std::cout << "  FAIL: " << description << std::endl;
    }
}

void header(const std::string& title) {
    std::cout << std::endl << "=== " << title << " ===" << std::endl;
}

std::string num(double v, int decimals = 3) { return fmt(v, decimals); }

// LiveHarness.java's B->D triggers (retreat_now, retreat_path_blocked) accept the robot within this distance of the corridor line.
constexpr double kLiveHarnessTriggerToleranceM = 0.5;
constexpr double kJavaArrivalThresholdM = 0.5;   // MissionManager.ARRIVAL_THRESHOLD_METERS
constexpr double kJavaStopThresholdM = 1.0;      // RobotChannelService.evaluateSafety: STOP_PROXIMITY below this
constexpr double kBdLegLengthM = 9.0;            // B (10,0) -> D (10,9) in mission_map.json

SectorReading freeR(double range, double confidence = 1.0, double uncertainty = 0.0) {
    SectorReading r;
    r.state = SectorState::FREE_VERIFIED;
    r.free_range_m = range;
    r.range_uncertainty_m = uncertainty;
    r.confidence = confidence;
    return r;
}

SectorReading occR(double range, double confidence = 1.0, double uncertainty = 0.0, bool verifiesFree = true) {
    SectorReading r;
    r.state = SectorState::OCCUPIED;
    r.hazard_range_m = range;
    if (verifiesFree) {
        r.free_range_m = range;
    }
    r.range_uncertainty_m = uncertainty;
    r.confidence = confidence;
    return r;
}

SectorReading unknownR() { return SectorReading{}; }

SensorObservation obs3(SectorReading ahead, SectorReading left, SectorReading right) {
    SensorObservation o;
    o.validity = Validity::VALID;
    o.confidence = 1.0;
    o.sectors[index(Sector::AHEAD)] = ahead;
    o.sectors[index(Sector::LEFT)] = left;
    o.sectors[index(Sector::RIGHT)] = right;
    return o;
}

SensorObservation clearObs(double range = 8.0) { return obs3(freeR(range), freeR(range), freeR(range)); }

// Test double: returns whatever the test scripted, stamped with the snapshot time unless told otherwise.
class ScriptedSensor final : public ISensorProvider {
public:
    explicit ScriptedSensor(std::string id) : id_(std::move(id)) { set(clearObs()); }
    const std::string& id() const override { return id_; }
    SensorObservation snapshot(SteadyTime now) override {
        SensorObservation o = obs_;
        o.source_id = id_;
        if (stamp_now_) {
            o.acquired_at = now;
        }
        return o;
    }
    void set(const SensorObservation& o, bool stampNow = true) {
        obs_ = o;
        stamp_now_ = stampNow;
    }

private:
    std::string id_;
    SensorObservation obs_;
    bool stamp_now_ = true;
};

PerceptionMessage msg(const std::string& session, uint64_t seq) {
    PerceptionMessage m;
    m.schema_version = 1;
    m.robot_id = "robot-1";
    m.session_id = session;
    m.sequence = seq;
    m.frame_id = seq;   // one message per capture (package G: the identity of the capture)
    m.sender_age_at_send_ms = 0.0;
    m.source_id = "py-test";
    m.frame = "ROBOT";
    return m;
}

PerceptionMessage withSummary(PerceptionMessage m, Sector s, SectorState state, double range, double confidence) {
    if (!m.sector_summary) {
        m.sector_summary.emplace();
    }
    (*m.sector_summary)[index(s)] = SectorSummaryEntry{state, range, 0.0, confidence};
    return m;
}

// The whole core around a ScriptedSensor ("direct", required) and the Python adapter (supplementary), or around the
// real SimulatedSensorProvider when useSim is true.
struct Bed {
    RobotConfig cfg;
    ManualClock clock;
    std::unique_ptr<SimulatedMotionBackend> motion;
    CommandMailbox mailbox;
    TelemetryChannel telemetry;
    ScriptedSensor direct{"direct"};
    std::unique_ptr<SimulatedSensorProvider> sim;
    std::unique_ptr<PythonPerceptionAdapter> python;
    std::unique_ptr<LocalPerception> perception;
    std::unique_ptr<ControlCore> core;
    std::vector<std::string> logs;
    int64_t nextId = 0;

    explicit Bed(RobotConfig c = RobotConfig{}, bool useSim = false) : cfg(std::move(c)) {
        LogSink sink = [this](const std::string& line) { logs.push_back(line); };
        motion = std::make_unique<SimulatedMotionBackend>(cfg.motion);
        python = std::make_unique<PythonPerceptionAdapter>(
                cfg.python, cfg.nav.robot_half_width_m + cfg.nav.clearance_margin_m, clock);
        std::vector<PerceptionSource> sources;
        if (useSim) {
            sim = std::make_unique<SimulatedSensorProvider>(cfg.sim, sink);
            sources.push_back({sim.get(), SourceRole::REQUIRED_FOR_SAFETY});
        } else {
            sources.push_back({&direct, SourceRole::REQUIRED_FOR_SAFETY});
        }
        sources.push_back({python.get(), SourceRole::SUPPLEMENTARY});
        perception = std::make_unique<LocalPerception>(cfg.perception, sources);
        core = std::make_unique<ControlCore>(cfg, clock, *motion, mailbox, *perception, sim.get(), telemetry, sink);
    }

    void step(int n = 1) {
        for (int i = 0; i < n; ++i) {
            clock.advance(cfg.control_period_s);
            core->tick();
        }
    }
    void java(JavaCommandType type, double speed = 1.0, std::optional<Point> waypoint = std::nullopt) {
        mailbox.post(JavaCommand{type, ++nextId, speed, waypoint});
    }
    void goTo(Point p) { java(JavaCommandType::REROUTE, 1.0, p); }
    TelemetrySnapshot tel() const { return *telemetry.latest(); }
    Point pos() const { return motion->pose().position; }
    double lateral() const { return signedLateralOffset(core->legStart(), core->target(), pos()); }
    SafetyStatus status() const { return core->lastSafety().status; }
    NavState nav() const { return core->lastNav().state; }
    bool logged(const std::string& needle) const {
        for (const std::string& l : logs) {
            if (l.find(needle) != std::string::npos) return true;
        }
        return false;
    }
};

// ---------------------------------------------------------------------------------------------------------------
void s01_clearRoute() {
    header("1: clear route -> normal waypoint tracking");
    Bed b;
    b.goTo({10, 0});
    b.step();
    check("TRACKING_WAYPOINT (got " + std::string(toString(b.nav())) + ")", b.nav() == NavState::TRACKING_WAYPOINT);
    check("moved 0.2 m toward the waypoint in one tick (x " + num(b.pos().x) + ")", std::fabs(b.pos().x - 0.2) < 1e-9);
    check("telemetry: measured speed 1.0, no hazard (nearest absent: a free range is not an obstacle), no emergency",
          std::fabs(b.tel().measured_speed_mps - 1.0) < 1e-9 && !b.tel().nearest_obstacle_m && !b.tel().emergency_stop);
    int ticks = 0;
    while (b.core->hasTarget() && ticks < 200) {
        b.step();
        ++ticks;
    }
    check("arrives (\"Arrived at target (10, 0)\") after " + std::to_string(ticks + 1) + " ticks",
          !b.core->hasTarget() && b.logged("Arrived at target (10, 0)"));
    check("arrival is within 0.3 m of the REAL waypoint (" + num(distance(b.pos(), {10, 0})) + " m)",
          distance(b.pos(), {10, 0}) < 0.3);
    b.step();
    check("then IDLE_NO_TARGET with speed 0 and no emergency",
          b.nav() == NavState::IDLE_NO_TARGET && b.tel().measured_speed_mps == 0.0 && !b.tel().emergency_stop);
}

void s02_obstacleAheadSlows() {
    header("2: obstacle ahead -> speed reduction");
    Bed b;
    b.goTo({10, 0});
    b.step();
    b.direct.set(obs3(occR(2.5), freeR(8.0), freeR(8.0)));
    double x0 = b.pos().x;
    b.step();
    check("SLOWING_DOWN (got " + std::string(toString(b.nav())) + ")", b.nav() == NavState::SLOWING_DOWN);
    check("speed 0.5 = 1.0 * (2.5 - 2.0) / (3.0 - 2.0) (measured " + num(b.tel().measured_speed_mps) + ")",
          std::fabs(b.tel().measured_speed_mps - 0.5) < 1e-9);
    check("still moving (" + num(b.pos().x - x0) + " m this tick) and no local stop",
          b.pos().x > x0 && !b.core->safety().latched() && !b.tel().emergency_stop);
}

void s03_04_criticalObstacleAndRelease() {
    header("3: critical obstacle -> immediate local stop, without waiting for Java");
    Bed b;
    b.goTo({10, 0});
    b.step();
    Point before = b.pos();
    uint64_t javaCommands = b.mailbox.posted();
    b.direct.set(obs3(occR(0.5), unknownR(), unknownR()));
    b.step();
    check("LOCAL_STOP_LATCHED in the same tick (got " + std::string(toString(b.status())) + ")",
          b.status() == SafetyStatus::LOCAL_STOP_LATCHED);
    check("no movement in that tick (" + num(distance(before, b.pos())) + " m)", distance(before, b.pos()) < 1e-12);
    check("telemetry: speed 0, emergency_stop true, nearest 0.5",
          b.tel().measured_speed_mps == 0.0 && b.tel().emergency_stop && b.tel().nearest_obstacle_m
          && *b.tel().nearest_obstacle_m == 0.5);
    check("no Java command was involved (" + std::to_string(b.mailbox.posted() - javaCommands) + " new)",
          b.mailbox.posted() == javaCommands);
    check("log: \"LOCAL_STOP: hazard 0.50 m <= d_stop 1.05 m at 1.00 m/s\"",
          b.logged("LOCAL_STOP: hazard 0.50 m <= d_stop 1.05 m at 1.00 m/s"));

    header("4: obstacle disappears -> controlled recovery, only after the release rule");
    b.direct.set(clearObs());
    b.step();
    check("1st clear observation: still latched, no movement", b.core->safety().latched() && b.tel().measured_speed_mps == 0.0);
    b.step();
    check("2nd clear observation: still latched, no movement", b.core->safety().latched() && b.tel().measured_speed_mps == 0.0);
    double x0 = b.pos().x;
    b.step();
    check("3rd clear observation (0.4 s >= 0.3 s hold): released and moving (" + num(b.pos().x - x0) + " m)",
          !b.core->safety().latched() && b.pos().x > x0 && b.status() == SafetyStatus::NORMAL);
    check("log: \"local stop released: 3 consecutive clear observations\"",
          b.logged("local stop released: 3 consecutive clear observations"));

    Bed f;
    f.goTo({10, 0});
    f.step();
    f.direct.set(obs3(occR(0.5), unknownR(), unknownR()));
    f.step();
    f.direct.set(clearObs());
    f.step(2);
    f.direct.set(obs3(occR(0.5), unknownR(), unknownR()));
    f.step();
    f.direct.set(clearObs());
    f.step(2);
    check("one hazard reading between clear ones resets the count: still latched after 2 more clear ticks",
          f.core->safety().latched());
    f.step();
    check("released only at the 3rd consecutive clear observation", !f.core->safety().latched());
}

void s05_javaStopWins() {
    header("5: Java STOP -> local navigation cannot override it");
    Bed b;
    b.goTo({10, 0});
    b.step();
    b.java(JavaCommandType::STOP, 0.0);
    b.step();
    check("status JAVA_STOP, speed 0 (got " + std::string(toString(b.status())) + ", "
          + num(b.tel().measured_speed_mps) + ")",
          b.status() == SafetyStatus::JAVA_STOP && b.tel().measured_speed_mps == 0.0);
    check("although navigation still proposes 1.0 m/s on a clear route",
          b.nav() == NavState::TRACKING_WAYPOINT && b.core->lastNav().speed_mps == 1.0);
    check("a Java STOP alone is not a local stop: emergency_stop false", !b.tel().emergency_stop);
    b.java(JavaCommandType::CONTINUE, 1.0);
    b.step();
    check("CONTINUE: moving again at 1.0", std::fabs(b.tel().measured_speed_mps - 1.0) < 1e-9);
}

void s06_resumeDoesNotClearLocalStop() {
    header("6: Java RESUME while local danger remains -> stays stopped");
    Bed b;
    b.goTo({10, 0});
    b.step();
    b.direct.set(obs3(occR(0.5), unknownR(), unknownR()));
    b.java(JavaCommandType::STOP, 0.0);
    b.step();
    b.java(JavaCommandType::RESUME, 1.0);
    b.step(3);
    check("RESUME cleared the Java flag", !b.core->javaStop());
    check("but the local stop holds: LOCAL_STOP_LATCHED, speed 0, emergency_stop true",
          b.status() == SafetyStatus::LOCAL_STOP_LATCHED && b.tel().measured_speed_mps == 0.0 && b.tel().emergency_stop);
}

void s07_rerouteDuringAvoidance() {
    header("7: Java REROUTE during local avoidance -> safe target transition, no stale deviation");
    Bed b;
    b.goTo({10, 0});
    b.step();
    b.direct.set(obs3(occR(1.5), freeR(8.0), unknownR()));
    b.step(4);
    check("in LOCAL_AVOIDANCE toward LEFT (lateral " + num(b.lateral()) + " m)",
          b.nav() == NavState::LOCAL_AVOIDANCE && b.lateral() > 0.0);
    Point p = b.pos();
    b.direct.set(clearObs());
    b.goTo({p.x, p.y + 10.0});
    b.step();
    check("the leg starts at the pose where the new waypoint was adopted",
          distance(b.core->legStart(), p) < 1e-12);
    check("avoidance state reset (log) and TRACKING the new waypoint (got " + std::string(toString(b.nav())) + ")",
          b.logged("new waypoint - avoidance state reset") && b.nav() == NavState::TRACKING_WAYPOINT);
    check("heading is the direct bearing to the new waypoint (" + num(radToDeg(b.core->lastNav().heading_rad), 1) + " deg)",
          std::fabs(b.core->lastNav().heading_rad - kPi / 2.0) < 1e-9);
    check("no deviation carried over: lateral offset from the new leg " + num(b.lateral(), 6) + " m",
          std::fabs(b.lateral()) < 1e-9);
}

void s08_perceptionStaleOrLost() {
    header("8: perception stale or disconnected -> conservative behaviour");
    {
        Bed b;
        b.goTo({10, 0});
        b.step();
        SensorObservation stale = clearObs();
        stale.validity = Validity::STALE;
        b.direct.set(stale);
        b.step();
        check("required source reports STALE -> LOCAL_STOP (\"required perception not valid (direct STALE\")",
              b.status() == SafetyStatus::LOCAL_STOP_LATCHED && b.logged("required perception not valid (direct STALE"));
        check("no valid reading left -> nearest_obstacle_distance absent, emergency_stop true",
              !b.tel().nearest_obstacle_m && b.tel().emergency_stop);
    }
    {
        Bed b;
        b.goTo({10, 0});
        b.step();
        SensorObservation old = clearObs();
        old.acquired_at = b.clock.now();
        b.direct.set(old, false);   // VALID per the provider, but its timestamp stops moving
        b.step(3);                  // 0.6 s > max_required_age_s 0.5
        check("required source VALID but 0.6 s old -> treated as STALE -> LOCAL_STOP",
              b.status() == SafetyStatus::LOCAL_STOP_LATCHED);
    }
    {
        Bed b;
        b.goTo({10, 0});
        b.step(2);
        check("Python never connected (UNAVAILABLE, supplementary): normal tracking",
              b.nav() == NavState::TRACKING_WAYPOINT && b.tel().measured_speed_mps == 1.0
              && b.core->lastPerception().sources[1].validity == Validity::UNAVAILABLE);
    }
    {
        Bed b;
        b.goTo({10, 0});
        b.step();
        b.direct.set(obs3(occR(1.5), unknownR(), unknownR()));
        b.python->offer(withSummary(msg("s", 1), Sector::LEFT, SectorState::FREE_VERIFIED, 8.0, 0.9));
        b.step();
        check("only Python verifies LEFT free -> LOCAL_AVOIDANCE toward LEFT",
              b.nav() == NavState::LOCAL_AVOIDANCE && b.core->lastNav().motion_sector == Sector::LEFT);
        b.step(2);   // Python's message is now 0.6 s old (> stale_after_s 0.5): no longer VALID
        Point p = b.pos();
        b.step(2);
        check("Python silent -> LEFT no longer verified -> BLOCKED, speed 0 (got " + std::string(toString(b.nav())) + ")",
              b.nav() == NavState::BLOCKED && b.tel().measured_speed_mps == 0.0);
        check("no blind lateral motion after the loss (" + num(distance(p, b.pos())) + " m)", distance(p, b.pos()) < 1e-12);
        check("reported as a temporary block: TEMPORARY_BLOCK and emergency_stop true",
              b.status() == SafetyStatus::TEMPORARY_BLOCK && b.tel().emergency_stop);
    }
}

void s09_directDangerWins() {
    header("9: direct sensor reports danger while Python reports clear -> danger wins");
    Bed b;
    b.goTo({10, 0});
    b.step();
    b.direct.set(obs3(occR(0.5), freeR(8.0), freeR(8.0)));
    b.python->offer(withSummary(msg("s", 1), Sector::AHEAD, SectorState::FREE_VERIFIED, 8.0, 1.0));
    b.step();
    const FusedSector& ahead = b.core->lastPerception().sectors[index(Sector::AHEAD)];
    check("fused AHEAD is OCCUPIED at 0.5 despite Python's confident FREE (got " + std::string(toString(ahead.state)) + ")",
          ahead.state == SectorState::OCCUPIED && ahead.hazard_m && *ahead.hazard_m == 0.5);
    check("-> LOCAL_STOP", b.status() == SafetyStatus::LOCAL_STOP_LATCHED);
}

void s10_noFreeDirection() {
    header("10: no verified-free direction -> stops; no blind lateral deviation");
    Bed b;
    b.goTo({10, 0});
    b.step();
    b.direct.set(obs3(occR(1.5), unknownR(), unknownR()));
    Point p = b.pos();
    b.step(3);
    check("BLOCKED (got " + std::string(toString(b.nav())) + "), speed 0", b.nav() == NavState::BLOCKED && b.tel().measured_speed_mps == 0.0);
    check("position unchanged, no lateral offset (y " + num(b.pos().y, 6) + ")", distance(p, b.pos()) < 1e-12);
    check("a temporary block, not a latch (1.5 m > d_stop): TEMPORARY_BLOCK, emergency_stop true",
          b.status() == SafetyStatus::TEMPORARY_BLOCK && !b.core->safety().latched() && b.tel().emergency_stop);
}

void s11_latestWins() {
    header("11: perception updates faster than control -> latest valid data used, no backlog");
    ManualClock clock;
    PythonAdapterConfig cfg;
    PythonPerceptionAdapter a(cfg, 0.45, clock);
    for (uint64_t seq = 1; seq <= 100; ++seq) {
        PerceptionMessage m = msg("s", seq);
        m.obstacles.push_back({0.0, 2.0 + seq / 1000.0, 0.0, std::nullopt, 0.9});
        a.offer(m);
    }
    AdapterStats st = a.stats();
    check("100 offered, 100 accepted, 99 replaced before any snapshot (one slot)",
          st.offered == 100 && st.accepted == 100 && st.replaced_unconsumed == 99);
    SensorObservation o = a.snapshot(clock.now());
    const SectorReading& ahead = o.sectors[index(Sector::AHEAD)];
    check("the snapshot carries the LAST message (AHEAD hazard " + num(ahead.hazard_range_m.value_or(-1)) + " m = 2.100)",
          o.validity == Validity::VALID && ahead.hazard_range_m && std::fabs(*ahead.hazard_range_m - 2.1) < 1e-9);
    check("an older sequence afterwards is rejected OUT_OF_ORDER", a.offer(msg("s", 50)) == RejectReason::OUT_OF_ORDER);

    Bed b;
    b.goTo({10, 0});
    b.step();
    for (uint64_t seq = 1; seq <= 50; ++seq) {
        b.python->offer(withSummary(msg("s", seq), Sector::LEFT, SectorState::FREE_VERIFIED, seq < 50 ? 1.0 : 7.0, 0.9));
    }
    b.direct.set(obs3(occR(1.5), unknownR(), unknownR()));
    b.step();
    check("between two ticks 50 messages arrived; the tick used only the last one (LEFT free to "
          + num(b.core->lastPerception().sectors[index(Sector::LEFT)].free_m.value_or(-1)) + " m)",
          b.core->lastPerception().sectors[index(Sector::LEFT)].free_m
          && std::fabs(*b.core->lastPerception().sectors[index(Sector::LEFT)].free_m - 6.8) < 1e-9);
}

void s12_concurrency() {
    header("12: concurrent commands and observations -> no corrupted state, no deadlock (watchdog 60 s)");
    Bed b;
    b.goTo({10, 0});
    const int kCommands = 20000;
    const int kMessages = 20000;
    const int kTicks = 5000;
    std::atomic<bool> controlDone{false};

    auto reader = std::async(std::launch::async, [&] {
        for (int i = 0; i < kCommands; ++i) {
            JavaCommandType t = static_cast<JavaCommandType>(1 + i % 5);
            std::optional<Point> wp;
            if (t == JavaCommandType::REROUTE) wp = Point{10.0 + (i % 7), (i % 3) * 1.0};
            b.mailbox.post(JavaCommand{t, i + 1, (i % 4) * 0.5, wp});
        }
        return true;
    });
    auto producer = std::async(std::launch::async, [&] {
        int rejected = 0;
        for (int i = 0; i < kMessages; ++i) {
            PerceptionMessage m = msg("session-" + std::to_string(i / 5000), static_cast<uint64_t>(i % 5000 + 1));
            m.obstacles.push_back({0.1 * (i % 10), 1.0 + (i % 5), 0.05, std::nullopt, 0.8});
            if (b.python->offer(m)) ++rejected;
        }
        return rejected;
    });
    auto consumer = std::async(std::launch::async, [&] {
        uint64_t last = 0;
        bool monotonic = true;
        while (!controlDone.load()) {
            std::optional<TelemetrySnapshot> s = b.telemetry.latest();
            if (s) {
                if (s->seq < last) monotonic = false;
                last = s->seq;
            }
            std::this_thread::yield();
        }
        return monotonic;
    });
    auto control = std::async(std::launch::async, [&] {
        for (int i = 0; i < kTicks; ++i) b.step();
        controlDone.store(true);
        return true;
    });

    auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
    bool finished = reader.wait_until(deadline) == std::future_status::ready
                    && producer.wait_until(deadline) == std::future_status::ready
                    && control.wait_until(deadline) == std::future_status::ready
                    && consumer.wait_until(deadline) == std::future_status::ready;
    check("watchdog: all four threads finished within 60 s (no deadlock)", finished);
    if (!finished) {
        std::cout << "  (aborting: a thread is stuck)" << std::endl;
        std::exit(1);
    }
    reader.get();
    int rejected = producer.get();
    control.get();
    bool monotonic = consumer.get();
    AdapterStats st = b.python->stats();
    check("telemetry seq reached " + std::to_string(kTicks) + " (got " + std::to_string(b.tel().seq) + ")",
          b.tel().seq == static_cast<uint64_t>(kTicks));
    check("the consumer never saw telemetry go backwards", monotonic);
    check("mailbox counted every command: the setup REROUTE + " + std::to_string(kCommands) + " concurrent ones (got "
          + std::to_string(b.mailbox.posted()) + ")", b.mailbox.posted() == static_cast<uint64_t>(kCommands) + 1);
    check("adapter: offered = accepted + rejected = " + std::to_string(kMessages) + " (rejected " + std::to_string(rejected) + ")",
          st.offered == static_cast<uint64_t>(kMessages) && st.accepted + st.rejectedTotal() == st.offered);
    check("the final state is consistent: speed finite and >= 0, position finite",
          std::isfinite(b.pos().x) && std::isfinite(b.pos().y) && b.tel().measured_speed_mps >= 0.0);
}

void s13_telemetry() {
    header("13: telemetry reports correct position, MEASURED speed and safety status");
    Bed b;
    b.goTo({10, 0});
    b.step();
    TelemetrySnapshot t = b.tel();
    check("position equals the motion backend's pose", distance(t.position, b.pos()) < 1e-12);
    check("measured speed 1.0 at cruise", std::fabs(t.measured_speed_mps - 1.0) < 1e-9);
    b.java(JavaCommandType::SLOW_DOWN, 1.0);
    Point p = b.pos();
    b.step();
    check("SLOW_DOWN visibly changes motion: measured 0.5 m/s, 0.1 m this tick (" + num(distance(p, b.pos())) + ")",
          std::fabs(b.tel().measured_speed_mps - 0.5) < 1e-9 && std::fabs(distance(p, b.pos()) - 0.1) < 1e-9);
    b.java(JavaCommandType::CONTINUE, 1.0);
    b.step();
    check("CONTINUE lifts the cap: measured 1.0 again", std::fabs(b.tel().measured_speed_mps - 1.0) < 1e-9);
    b.java(JavaCommandType::STOP, 0.0);
    b.step();
    check("Java STOP: measured 0.0, emergency_stop false", b.tel().measured_speed_mps == 0.0 && !b.tel().emergency_stop);
    b.java(JavaCommandType::CONTINUE, 1.0);
    b.direct.set(obs3(occR(1.5), unknownR(), unknownR()));
    b.step();
    check("blocked locally: emergency_stop true, nav state BLOCKED in the snapshot",
          b.tel().emergency_stop && b.tel().nav_state == NavState::BLOCKED);
    SensorObservation none;
    none.validity = Validity::UNAVAILABLE;
    b.direct.set(none);
    b.step();
    check("no valid reading -> nearest_obstacle_distance absent (not 0, not 8)", !b.tel().nearest_obstacle_m);
}

// ---------------------------------------------------------------------------------------------------------------
void e01_stoppingModelConservative() {
    header("extra: the stopping-distance model is conservative against a finite-deceleration backend");
    StoppingModel m;
    for (double v : {0.5, 1.0}) {
        for (double offset : {-0.15, 0.0, 0.05, 0.15, 0.25, 0.4}) {
            double appearAt = stoppingDistance(m, v) + offset;   // the obstacle pops up this far ahead
            RobotConfig c;
            c.cruise_speed_mps = v;
            c.motion.max_decel_mps2 = m.braking_decel_mps2;
            Bed b(c);
            b.java(JavaCommandType::REROUTE, v, Point{30, 0});
            b.step(3);
            double obstacleX = b.pos().x + appearAt;
            std::optional<double> latchedAt;
            double speedAtLatch = 0.0;
            for (int i = 0; i < 100; ++i) {
                double gap = obstacleX - b.pos().x;
                b.direct.set(obs3(occR(gap), unknownR(), unknownR()));
                double speedBefore = b.motion->currentSpeed();
                b.step();
                if (!latchedAt && b.core->safety().latched()) {
                    latchedAt = gap;
                    speedAtLatch = speedBefore;
                }
                if (b.motion->currentSpeed() == 0.0 && b.tel().measured_speed_mps == 0.0) break;
            }
            double finalGap = obstacleX - b.pos().x;
            std::string label = "v " + num(v, 1) + ", obstacle appears at d_stop" + (offset >= 0 ? "+" : "") + num(offset, 2)
                                + " = " + num(appearAt) + " m: final gap " + num(finalGap);
            if (offset >= 0.0) {
                check(label + " >= margin " + num(m.margin_m), finalGap >= m.margin_m - 1e-9);
                if (latchedAt) {
                    double braking = *latchedAt - finalGap;
                    check("  braking distance from the latch " + num(braking) + " <= d_stop(" + num(speedAtLatch) + ") "
                          + num(stoppingDistance(m, speedAtLatch)), braking <= stoppingDistance(m, speedAtLatch) + 1e-9);
                }
            } else {
                check(label + " (inside d_stop at first sight: latched immediately, still no contact)",
                      latchedAt.has_value() && finalGap > 0.0);
            }
        }
    }
    RobotConfig soft;
    soft.motion.max_decel_mps2 = 0.5;   // brakes softer than the model assumes (1.0 m/s^2)
    Bed b(soft);
    b.goTo({30, 0});
    b.step(3);
    double obstacleX = b.pos().x + stoppingDistance(m, 1.0);
    for (int i = 0; i < 100; ++i) {
        b.direct.set(obs3(occR(obstacleX - b.pos().x), unknownR(), unknownR()));
        b.step();
        if (b.motion->currentSpeed() == 0.0) break;
    }
    double gap = obstacleX - b.pos().x;
    check("negative control: a drive braking at 0.5 m/s^2 < the assumed 1.0 ends " + num(gap) + " m from the obstacle,"
          " inside the 0.35 m margin - the guarantee holds only if braking_decel_mps2 is truly achievable",
          gap < m.margin_m);
}

void e02_nonPositiveSpeedGuard() {
    header("extra: a non-STOP command with target_speed <= 0 never sets the speed limit to zero");
    Bed b;
    b.goTo({10, 0});
    b.step();
    b.java(JavaCommandType::CONTINUE, 0.0);
    b.step();
    check("CONTINUE 0.0: requested speed still 1.0, robot still moving at 1.0",
          b.core->requestedSpeed() == 1.0 && std::fabs(b.tel().measured_speed_mps - 1.0) < 1e-9);
    check("and it was counted as ignored (1)", b.core->ignoredNonPositiveSpeeds() == 1);
    b.java(JavaCommandType::SLOW_DOWN, 0.0);
    b.step();
    check("SLOW_DOWN 0.0: the cap is the configured 0.5, not 0 (measured " + num(b.tel().measured_speed_mps) + ")",
          std::fabs(b.tel().measured_speed_mps - 0.5) < 1e-9);
    b.java(JavaCommandType::REROUTE, -1.0, Point{0, 10});
    b.java(JavaCommandType::CONTINUE, 1.0);
    b.step();
    check("REROUTE -1.0 then CONTINUE 1.0: moving at 1.0 toward the new waypoint",
          std::fabs(b.tel().measured_speed_mps - 1.0) < 1e-9 && b.core->target().y == 10.0);
}

void e03_sessionReset() {
    header("extra: a new sender session_id resets sequence tracking");
    ManualClock clock;
    PythonPerceptionAdapter a(PythonAdapterConfig{}, 0.45, clock);
    check("session A seq 10 accepted", !a.offer(msg("A", 10)));
    check("session A seq 5 rejected OUT_OF_ORDER", a.offer(msg("A", 5)) == RejectReason::OUT_OF_ORDER);
    check("session A seq 10 again rejected OUT_OF_ORDER", a.offer(msg("A", 10)) == RejectReason::OUT_OF_ORDER);
    check("restarted sender, session B seq 1 accepted (not locked out)", !a.offer(msg("B", 1)));
    check("session B seq 2 accepted", !a.offer(msg("B", 2)));
}

void e04_ageFormula() {
    header("extra: age = (now - local receive time) + sender_age_at_send; never sender clock vs local clock");
    ManualClock clock;
    PythonPerceptionAdapter a(PythonAdapterConfig{}, 0.45, clock);
    clock.advance(100.0);
    SteadyTime received = clock.now();
    PerceptionMessage m = msg("s", 1);
    m.sender_age_at_send_ms = 150.0;
    a.offer(m);
    clock.advance(0.2);
    SensorObservation o = a.snapshot(clock.now());
    check("0.2 s after receipt, sender age 0.15 s: age 0.35 s -> VALID (<= 0.5)", o.validity == Validity::VALID);
    check("acquisition time = receipt - sender age", std::fabs(secondsBetween(o.acquired_at, received) - 0.15) < 1e-9);
    clock.advance(0.16);
    check("age 0.51 s -> STALE", a.snapshot(clock.now()).validity == Validity::STALE);
    clock.advance(1.5);
    check("age 2.01 s -> UNAVAILABLE", a.snapshot(clock.now()).validity == Validity::UNAVAILABLE);
}

void e05_harnessToleranceAndRelationships() {
    header("extra: configuration relationships that must not drift");
    RobotConfig c;
    StoppingModel m = c.safety.stopping;
    double dCruise = stoppingDistance(m, c.cruise_speed_mps);
    check("live harness trigger tolerance " + num(kLiveHarnessTriggerToleranceM, 2) + " m >= max_lateral_deviation_m "
          + num(c.nav.max_lateral_deviation_m, 2), kLiveHarnessTriggerToleranceM >= c.nav.max_lateral_deviation_m);
    double holdBound = c.nav.max_lateral_deviation_m
                       + kJavaArrivalThresholdM * (1.0 - c.sim.escalation_start_m / kBdLegLengthM);
    check("worst-case B->D hold distance from the corridor line (max deviation + leg-start offset "
          + num(kJavaArrivalThresholdM, 1) + " * (1 - 6/9)) = " + num(holdBound) + " m <= harness tolerance",
          holdBound <= kLiveHarnessTriggerToleranceM);
    check("(a) escalation hazard " + num(c.sim.escalation_hazard_m, 2) + " m <= d_stop(cruise) " + num(dCruise, 2)
          + " m -> LOCAL_STOP at cruise", c.sim.escalation_hazard_m <= dCruise);
    check("(b) avoidance hazard " + num(c.sim.avoidance_hazard_m, 2) + " m > d_stop(cruise) -> not a stop at cruise",
          c.sim.avoidance_hazard_m > dCruise);
    check("(c) clear range " + num(c.sim.clear_range_m, 1) + " m allows " + num(maxSpeedForDistance(m, c.sim.clear_range_m))
          + " m/s >= cruise: no limiting", maxSpeedForDistance(m, c.sim.clear_range_m) >= c.cruise_speed_mps);
    check("(d) d_stop(cruise) " + num(dCruise, 2) + " m >= Java's STOP threshold " + num(kJavaStopThresholdM, 1) + " m",
          dCruise >= kJavaStopThresholdM);
    check("maxSpeedForDistance inverts stoppingDistance (1.5 m -> " + num(maxSpeedForDistance(m, 1.5)) + " m/s -> "
          + num(stoppingDistance(m, maxSpeedForDistance(m, 1.5))) + " m)",
          std::fabs(stoppingDistance(m, maxSpeedForDistance(m, 1.5)) - 1.5) < 1e-9);
    check("reaction time " + num(m.reaction_time_s, 2) + " s >= control period " + num(c.control_period_s, 2) + " s",
          m.reaction_time_s >= c.control_period_s);
    check("C++ arrival threshold " + num(c.nav.arrival_threshold_m, 2) + " m <= Java's " + num(kJavaArrivalThresholdM, 2) + " m",
          c.nav.arrival_threshold_m <= kJavaArrivalThresholdM);
    check("release threshold d_stop(cruise) + 0.5 = " + num(dCruise + c.safety.release_extra_m, 2)
          + " m is above every stop threshold up to cruise (hysteresis)", dCruise + c.safety.release_extra_m > dCruise);
}

void e06_simulatedSensorScript() {
    header("extra: SimulatedSensorProvider - today's zones, per-sector readings, time-based clear while stopped");
    RobotConfig c;
    ManualClock clock;
    std::vector<std::string> logs;
    SimulatedSensorProvider sim(c.sim, [&](const std::string& l) { logs.push_back(l); });
    auto at = [&](double progress, uint64_t leg = 1) {
        sim.setContext({true, {progress, 0.0}, {0.0, 0.0}, leg});
        return sim.snapshot(clock.now());
    };
    sim.setContext({false, {0, 0}, {0, 0}, 0});
    SensorObservation o = sim.snapshot(clock.now());
    check("no target: still sensing - VALID, all sectors FREE_VERIFIED to 8.0",
          o.validity == Validity::VALID && o.sectors[0].state == SectorState::FREE_VERIFIED && o.sectors[0].free_range_m == 8.0);
    o = at(2.99);
    check("progress 2.99: clear", o.sectors[index(Sector::AHEAD)].state == SectorState::FREE_VERIFIED);
    o = at(3.0);
    check("progress 3.0: AHEAD OCCUPIED at 1.5, LEFT FREE_VERIFIED to 8.0, RIGHT UNKNOWN",
          o.sectors[0].state == SectorState::OCCUPIED && o.sectors[0].hazard_range_m == 1.5
          && o.sectors[1].state == SectorState::FREE_VERIFIED && o.sectors[1].free_range_m == 8.0
          && o.sectors[2].state == SectorState::UNKNOWN);
    o = at(5.0);
    check("progress 5.0: clear again", o.sectors[0].state == SectorState::FREE_VERIFIED);
    o = at(6.0);
    check("progress 6.0: AHEAD OCCUPIED at 0.5, no side FREE_VERIFIED",
          o.sectors[0].state == SectorState::OCCUPIED && o.sectors[0].hazard_range_m == 0.5
          && o.sectors[1].state != SectorState::FREE_VERIFIED && o.sectors[2].state != SectorState::FREE_VERIFIED);
    clock.advance(2.9);
    o = at(6.0);
    check("robot stationary, 2.9 s later: still 0.5 (no progress needed, none made)", o.sectors[0].hazard_range_m == 0.5);
    clock.advance(0.1);
    o = at(6.0);
    check("3.0 s later, still stationary: cleared by TIME -> clear 8.0, logged",
          o.sectors[0].state == SectorState::FREE_VERIFIED && !logs.empty()
          && logs.back().find("cleared after 3.000s") != std::string::npos);
    o = at(6.5);
    check("later in the same zone: stays clear (fires once per leg)", o.sectors[0].state == SectorState::FREE_VERIFIED);
    o = at(6.5, 2);
    check("a new leg re-arms it: 0.5 again", o.sectors[0].hazard_range_m == 0.5);
}

void e07_liveLikeLeg() {
    header("extra: a live-like A->B leg with the real simulated sensor (avoid, reconverge, escalation, release, arrive)");
    Bed b(RobotConfig{}, true);
    b.goTo({10, 0});
    double maxLateral = 0.0;
    bool sawAvoidance = false;
    bool avoidanceOnlyInZone = true;
    std::optional<Point> holdAt;
    int stoppedTicks = 0;
    int ticks = 0;
    while ((b.core->hasTarget() || ticks == 0) && ticks < 400) {
        Point before = b.pos();
        b.step();
        ++ticks;
        maxLateral = std::max(maxLateral, std::fabs(b.lateral()));
        if (b.nav() == NavState::LOCAL_AVOIDANCE) {
            sawAvoidance = true;
            double progress = distance({0, 0}, before);
            if (progress < 3.0 - 1e-9 || progress > 5.0 + 4 * 0.2) avoidanceOnlyInZone = false;
        }
        if (b.status() == SafetyStatus::LOCAL_STOP_LATCHED) {
            if (!holdAt) holdAt = b.pos();
            ++stoppedTicks;
        }
    }
    check("arrived at (10, 0) after " + std::to_string(ticks) + " ticks", !b.core->hasTarget() && b.logged("Arrived at target (10, 0)"));
    check("LOCAL_AVOIDANCE happened, only in or just after the 3.0-5.0 m zone", sawAvoidance && avoidanceOnlyInZone);
    check("the lateral offset from the leg line never exceeded 0.3 m (max " + num(maxLateral) + ")", maxLateral <= 0.3 + 1e-9);
    check("the escalation latched a local stop at the first sensing in the zone (hold at progress "
          + num(holdAt ? distance({0, 0}, *holdAt) : -1) + ", in [6.0, 6.2))",
          holdAt && distance({0, 0}, *holdAt) >= 6.0 && distance({0, 0}, *holdAt) < 6.2);
    check("stopped " + std::to_string(stoppedTicks) + " ticks = 3.0 s until the time-based clear + the release rule (17)",
          stoppedTicks == 17);
    check("log has the avoidance, the escalation stop, the time-based clear and the release",
          b.logged("-> LOCAL_AVOIDANCE") && b.logged("LOCAL_STOP: hazard 0.50 m") && b.logged("cleared after 3.000s")
          && b.logged("local stop released"));
}

void e08_newWaypointWhileStopped() {
    header("extra: a new waypoint arriving while stopped is stored and acted on only when every stop has cleared");
    Bed b;
    b.goTo({10, 0});
    b.step();
    b.direct.set(obs3(occR(0.5), unknownR(), unknownR()));
    b.step();
    Point p = b.pos();
    b.goTo({0, 10});
    b.step(2);
    check("target replaced (0, 10), leg start = the stop position", b.core->target().y == 10.0 && distance(b.core->legStart(), p) < 1e-12);
    check("but no motion while the local stop holds", distance(p, b.pos()) < 1e-12 && b.status() == SafetyStatus::LOCAL_STOP_LATCHED);
    b.direct.set(clearObs());
    b.step(3);
    check("after the release it moves toward the NEW waypoint (heading " + num(radToDeg(b.core->lastNav().heading_rad), 1) + " deg)",
          b.pos().y > p.y && std::fabs(radToDeg(b.core->lastNav().heading_rad) - radToDeg(bearing(b.pos(), {0, 10}))) < 2.0);
}

void e09_emergencyAndStreamLoss() {
    header("extra: hardware emergency input and Java stream loss");
    Bed b;
    b.goTo({10, 0});
    b.step();
    SensorObservation e = clearObs();
    e.emergency_input = true;
    b.direct.set(e);
    b.java(JavaCommandType::CONTINUE, 1.0);
    b.step();
    check("emergency input on a clear route, with a Java CONTINUE: LOCAL_STOP (\"hardware emergency input\")",
          b.status() == SafetyStatus::LOCAL_STOP_LATCHED && b.logged("LOCAL_STOP: hardware emergency input"));
    b.step(2);
    check("held while the input stays active", b.core->safety().latched());
    b.direct.set(clearObs());
    b.step(3);
    check("released only after the input is gone and the release rule passed", !b.core->safety().latched());

    Bed s;
    s.goTo({10, 0});
    s.step();
    s.mailbox.markStreamBroken("Read() returned false");
    s.step();
    check("stream broken -> controlled local stop, logged with \"no automatic reconnect\"",
          s.status() == SafetyStatus::LOCAL_STOP_LATCHED && s.logged("no automatic reconnect"));
    s.java(JavaCommandType::RESUME, 1.0);
    s.step(10);
    check("stays stopped for good: 10 clear ticks and a RESUME later, speed 0",
          s.core->safety().latched() && s.tel().measured_speed_mps == 0.0);
}

void e10_fusionRules() {
    header("extra: fusion rules");
    ManualClock clock;
    clock.advance(10.0);
    ScriptedSensor a("a");
    ScriptedSensor bS("b");
    PerceptionConfig pc;
    LocalPerception fusion(pc, {{&a, SourceRole::REQUIRED_FOR_SAFETY}, {&bS, SourceRole::SUPPLEMENTARY}});

    a.set(obs3(unknownR(), unknownR(), unknownR()));
    bS.set(obs3(freeR(8.0, 0.5), unknownR(), unknownR()));
    LocalPerceptionState s = fusion.update(clock.now());
    check("a low-confidence (0.5 < 0.7) FREE report cannot verify free space: AHEAD UNKNOWN",
          s.sectors[0].state == SectorState::UNKNOWN);
    check("missing measurements are not a clear path: no nearest value at all", !s.nearest_m);

    bS.set(obs3(occR(3.0, 0.1), unknownR(), unknownR()));
    s = fusion.update(clock.now());
    check("a low-confidence (0.1) hazard still marks the sector OCCUPIED", s.sectors[0].state == SectorState::OCCUPIED);

    a.set(obs3(occR(2.0, 1.0, 0.2), unknownR(), unknownR()));
    bS.set(obs3(occR(1.9, 1.0, 0.0), unknownR(), unknownR()));
    s = fusion.update(clock.now());
    check("conservative range = minimum of (range - uncertainty): min(2.0-0.2, 1.9-0.0) = 1.8 (got "
          + num(s.sectors[0].hazard_m.value_or(-1)) + ")", s.sectors[0].hazard_m && std::fabs(*s.sectors[0].hazard_m - 1.8) < 1e-9);

    a.set(clearObs());
    SensorObservation gone;
    gone.validity = Validity::UNAVAILABLE;
    bS.set(gone);
    s = fusion.update(clock.now());
    check("a supplementary source UNAVAILABLE does not invalidate perception", s.required_valid);
    SensorObservation stale = clearObs();
    stale.validity = Validity::STALE;
    a.set(stale);
    s = fusion.update(clock.now());
    check("a required source STALE does", !s.required_valid);

    LocalPerception none(pc, {{&bS, SourceRole::SUPPLEMENTARY}});
    bS.set(clearObs());
    check("with no required source configured nothing is ever valid for safety", !none.update(clock.now()).required_valid);
}

void e11_adapterValidation() {
    header("extra: perception message validation, counted by reason");
    ManualClock clock;
    PythonPerceptionAdapter a(PythonAdapterConfig{}, 0.45, clock);
    PerceptionMessage m = msg("s", 1);
    m.schema_version = 2;
    check("schema_version 2 -> UNKNOWN_SCHEMA_VERSION", a.offer(m) == RejectReason::UNKNOWN_SCHEMA_VERSION);
    m = msg("s", 1);
    m.robot_id = "robot-2";
    check("robot_id robot-2 -> WRONG_ROBOT_ID", a.offer(m) == RejectReason::WRONG_ROBOT_ID);
    m = msg("s", 1);
    m.frame = "MAP";
    check("frame MAP -> UNSUPPORTED_FRAME", a.offer(m) == RejectReason::UNSUPPORTED_FRAME);
    m = msg("s", 1);
    m.obstacles.push_back({0.0, std::numeric_limits<double>::quiet_NaN(), 0.0, std::nullopt, 0.5});
    check("range NaN -> NON_FINITE_VALUE", a.offer(m) == RejectReason::NON_FINITE_VALUE);
    m = msg("s", 1);
    m.obstacles.push_back({std::numeric_limits<double>::infinity(), 1.0, 0.0, std::nullopt, 0.5});
    check("bearing inf -> NON_FINITE_VALUE", a.offer(m) == RejectReason::NON_FINITE_VALUE);
    m = msg("s", 1);
    m.obstacles.push_back({0.0, -1.0, 0.0, std::nullopt, 0.5});
    check("range -1 -> NEGATIVE_VALUE", a.offer(m) == RejectReason::NEGATIVE_VALUE);
    m = msg("s", 1);
    m.obstacles.push_back({0.0, 1.0, 0.0, std::nullopt, 1.5});
    check("confidence 1.5 -> CONFIDENCE_OUT_OF_RANGE", a.offer(m) == RejectReason::CONFIDENCE_OUT_OF_RANGE);
    AdapterStats st = a.stats();
    check("7 rejected, counted by reason (2 NON_FINITE_VALUE), 0 accepted, slot still empty",
          st.rejectedTotal() == 7 && st.rejected[static_cast<int>(RejectReason::NON_FINITE_VALUE)] == 2
          && st.accepted == 0 && a.snapshot(clock.now()).validity == Validity::UNAVAILABLE);
    m = msg("s", 2);
    m.obstacles.push_back({0.3, 1.0, 0.0, std::nullopt, 0.5});
    m.obstacles.push_back({2.0, 1.0, 0.0, std::nullopt, 0.5});
    a.offer(m);
    SensorObservation o = a.snapshot(clock.now());
    check("an obstacle 0.3 rad off-axis at 1.0 m (lateral 0.30 <= 0.45) counts as AHEAD; one at 2.0 rad is behind",
          o.sectors[0].state == SectorState::OCCUPIED && o.sectors[1].state == SectorState::UNKNOWN);
    check("a detection list never verifies free space (AHEAD free range absent)", !o.sectors[0].free_range_m);
}

void e12_avoidanceDurationLimit() {
    header("extra: max_avoidance_duration_s ends the manoeuvre - BLOCKED until AHEAD clears or a new waypoint arrives");
    Bed b;
    b.goTo({30, 0});
    b.step();
    // A hazard that keeps its distance (it moves with the robot, or a reading that never changes) with BOTH sides
    // verified free: the lateral limit alone never ends this avoidance - the robot can weave inside the band.
    SensorObservation pursued = obs3(occR(1.5), freeR(8.0), freeR(8.0));
    b.direct.set(pursued);
    b.step();
    check("LOCAL_AVOIDANCE at the first tick with the hazard (got " + std::string(toString(b.nav())) + ")",
          b.nav() == NavState::LOCAL_AVOIDANCE);
    SteadyTime started = b.clock.now();
    double maxLateral = std::fabs(b.lateral());
    int ticks = 0;
    while (b.nav() == NavState::LOCAL_AVOIDANCE && ticks < 100) {
        b.step();
        ++ticks;
        maxLateral = std::max(maxLateral, std::fabs(b.lateral()));
    }
    double elapsed = secondsBetween(started, b.clock.now());
    check("BLOCKED at the first tick after " + num(b.cfg.nav.max_avoidance_duration_s, 1) + " s of avoidance ("
          + num(elapsed, 1) + " s), logged \"avoidance exceeded 8.0 s\"",
          b.nav() == NavState::BLOCKED && elapsed > b.cfg.nav.max_avoidance_duration_s
          && elapsed <= b.cfg.nav.max_avoidance_duration_s + b.cfg.control_period_s + 1e-9
          && b.logged("avoidance exceeded 8.0 s"));
    check("the weave stayed inside max_lateral_deviation_m (max " + num(maxLateral) + " m)",
          maxLateral <= b.cfg.nav.max_lateral_deviation_m + 1e-9);
    check("blocked: speed 0, TEMPORARY_BLOCK, emergency_stop true",
          b.tel().measured_speed_mps == 0.0 && b.status() == SafetyStatus::TEMPORARY_BLOCK && b.tel().emergency_stop);
    Point p = b.pos();
    int stillBlocked = 0;
    for (int i = 0; i < 10; ++i) {
        b.step();
        if (b.nav() == NavState::BLOCKED) ++stillBlocked;
    }
    check("not re-armed while AHEAD stays blocked: BLOCKED in " + std::to_string(stillBlocked) + " of the next 10 ticks, "
          "moved " + num(distance(p, b.pos())) + " m, reason \"" + b.core->lastNav().reason + "\"",
          stillBlocked == 10 && distance(p, b.pos()) < 1e-12
          && b.core->lastNav().reason.find("used up") != std::string::npos);
    b.direct.set(clearObs());
    b.step();
    check("AHEAD verified free again -> TRACKING_WAYPOINT and moving (got " + std::string(toString(b.nav())) + ", "
          + num(b.tel().measured_speed_mps) + " m/s)",
          b.nav() == NavState::TRACKING_WAYPOINT && b.tel().measured_speed_mps > 0.0);
    b.direct.set(pursued);
    b.step();
    check("a hazard later on the same leg may be avoided again, the direct path having been clear (got "
          + std::string(toString(b.nav())) + ")", b.nav() == NavState::LOCAL_AVOIDANCE);
    ticks = 0;
    while (b.nav() == NavState::LOCAL_AVOIDANCE && ticks < 100) {
        b.step();
        ++ticks;
    }
    bool usedUpAgain = b.nav() == NavState::BLOCKED;
    b.goTo({b.pos().x, b.pos().y + 10.0});
    b.step();
    check("used up again (" + std::string(usedUpAgain ? "BLOCKED" : "not BLOCKED") + "), then a new waypoint re-arms "
          "avoidance on the new leg (got " + std::string(toString(b.nav())) + ")",
          usedUpAgain && b.nav() == NavState::LOCAL_AVOIDANCE);
}

void e13_batchedCommandsLikeOnePerTick() {
    header("extra: commands arriving within one tick have the same net effect as one per tick");
    Bed one;
    one.goTo({10, 0});
    one.step();
    one.java(JavaCommandType::SLOW_DOWN, 0.2);
    one.step();
    check("SLOW_DOWN 0.2 caps motion at 0.2 m/s (measured " + num(one.tel().measured_speed_mps) + ")",
          std::fabs(one.tel().measured_speed_mps - 0.2) < 1e-9);
    one.java(JavaCommandType::CONTINUE, 1.0);
    one.step();
    one.java(JavaCommandType::SLOW_DOWN, 0.0);
    one.step();

    Bed batched;
    batched.goTo({10, 0});
    batched.step();
    batched.java(JavaCommandType::SLOW_DOWN, 0.2);
    batched.java(JavaCommandType::CONTINUE, 1.0);
    batched.step();
    check("SLOW_DOWN 0.2 and CONTINUE in the same tick: cap lifted, measured 1.0 ("
          + num(batched.tel().measured_speed_mps) + ")", std::fabs(batched.tel().measured_speed_mps - 1.0) < 1e-9);
    batched.java(JavaCommandType::SLOW_DOWN, 0.0);
    batched.step();
    check("then SLOW_DOWN 0.0 gets the configured 0.5 cap: one per tick " + num(one.tel().measured_speed_mps)
          + ", batched " + num(batched.tel().measured_speed_mps) + " (the lifted SLOW_DOWN's 0.2 must not survive)",
          std::fabs(one.tel().measured_speed_mps - 0.5) < 1e-9
          && std::fabs(batched.tel().measured_speed_mps - 0.5) < 1e-9);

    Bed again;
    again.goTo({10, 0});
    again.step();
    again.java(JavaCommandType::SLOW_DOWN, 0.2);
    again.step();
    again.java(JavaCommandType::CONTINUE, 1.0);
    again.java(JavaCommandType::SLOW_DOWN, 0.0);
    again.step();
    check("SLOW_DOWN 0.2, then CONTINUE + SLOW_DOWN 0.0 in one tick: 0.5 as well (measured "
          + num(again.tel().measured_speed_mps) + ")", std::fabs(again.tel().measured_speed_mps - 0.5) < 1e-9);
}

void e14_unknownAheadDuringAvoidance() {
    header("extra: AHEAD turning UNKNOWN during avoidance stops the robot - the swept path still runs through AHEAD");
    Bed b;
    b.goTo({10, 0});
    b.step();
    b.direct.set(obs3(occR(1.5), freeR(8.0), unknownR()));
    b.step(2);
    check("LOCAL_AVOIDANCE into the verified-free LEFT (got " + std::string(toString(b.nav())) + ")",
          b.nav() == NavState::LOCAL_AVOIDANCE && b.core->lastNav().motion_sector == Sector::LEFT);
    b.direct.set(obs3(unknownR(), freeR(8.0), unknownR()));
    Point p = b.pos();
    b.step();
    check("AHEAD UNKNOWN, LEFT still verified free: no motion (moved " + num(distance(p, b.pos())) + " m), "
          + toString(b.status()) + ", emergency_stop " + (b.tel().emergency_stop ? "true" : "false"),
          distance(p, b.pos()) < 1e-12 && b.status() == SafetyStatus::TEMPORARY_BLOCK && b.tel().emergency_stop);
    b.direct.set(obs3(occR(1.5), freeR(8.0), unknownR()));
    p = b.pos();
    b.step();
    check("AHEAD measured again (OCCUPIED at 1.5 m, verified free up to it): the avoidance moves on (moved "
          + num(distance(p, b.pos())) + " m)",
          distance(p, b.pos()) > 0.0 && b.nav() == NavState::LOCAL_AVOIDANCE && !b.tel().emergency_stop);
}

}  // namespace

// ===============================================================================================================
// Package A (recovery contract) and package B (freshness contract, startup checks) - new scenarios
// ===============================================================================================================

// A frame that a source delivered at `acquired`; the same frame can be offered to several ticks.
SensorObservation frameAt(SensorObservation o, SteadyTime acquired) {
    o.acquired_at = acquired;
    return o;
}

// One tick during which the direct sensor delivers a NEW frame only on every `every`-th call (a slow source).
struct SlowSource {
    Bed& b;
    int every;
    int calls = 0;
    SteadyTime frame{};
    void tick(const SensorObservation& o) {
        SteadyTime now = plusSeconds(b.clock.now(), b.cfg.control_period_s);   // the time at which this tick will run
        if (calls++ % every == 0) {
            frame = now;
        }
        b.direct.set(frameAt(o, frame), false);
        b.step();
    }
};

void p01_stopCause() {
    header("P1: why the robot is stopped - PATH_BLOCKED (a way forward may exist) or SYSTEM_FAULT (no waypoint can fix it)");
    {
        Bed b;
        b.goTo({10, 0});
        b.step();
        check("moving normally: emergency_stop false, cause NONE (got " + std::string(toString(b.tel().local_stop_cause)) + ")",
              !b.tel().emergency_stop && b.tel().local_stop_cause == LocalStopCause::NONE);
    }
    {
        Bed b;   // temporary block: no verified-free heading, hazard (1.5 m) farther than d_stop
        b.goTo({10, 0});
        b.step();
        b.direct.set(obs3(occR(1.5), unknownR(), unknownR()));
        b.step(3);
        check("TEMPORARY_BLOCK: emergency_stop true, cause PATH_BLOCKED (got " + std::string(toString(b.tel().local_stop_cause)) + ")",
              b.status() == SafetyStatus::TEMPORARY_BLOCK && b.tel().emergency_stop
              && b.tel().local_stop_cause == LocalStopCause::PATH_BLOCKED);
    }
    {
        Bed b;   // latch by hazard
        b.goTo({10, 0});
        b.step();
        b.direct.set(obs3(occR(0.5), unknownR(), unknownR()));
        b.step();
        check("LOCAL_STOP_LATCHED by a hazard: cause PATH_BLOCKED, nearest 0.5",
              b.status() == SafetyStatus::LOCAL_STOP_LATCHED && b.tel().local_stop_cause == LocalStopCause::PATH_BLOCKED
              && b.tel().nearest_obstacle_m && *b.tel().nearest_obstacle_m == 0.5);
    }
    {
        Bed b;   // Java STOP is not a local stop
        b.goTo({10, 0});
        b.step();
        b.java(JavaCommandType::STOP, 0.0);
        b.step();
        check("JAVA_STOP alone: emergency_stop false, cause NONE",
              b.status() == SafetyStatus::JAVA_STOP && !b.tel().emergency_stop && b.tel().local_stop_cause == LocalStopCause::NONE);
    }
    {
        Bed b;   // required perception lost -> SYSTEM_FAULT, and a new waypoint cannot clear it
        b.goTo({10, 0});
        b.step();
        SensorObservation lost;
        lost.validity = Validity::UNAVAILABLE;
        b.direct.set(lost);
        b.step();
        check("required source UNAVAILABLE: LOCAL_STOP_LATCHED, cause SYSTEM_FAULT",
              b.status() == SafetyStatus::LOCAL_STOP_LATCHED && b.tel().local_stop_cause == LocalStopCause::SYSTEM_FAULT);
        Point p = b.pos();
        b.goTo({-10, 0});
        b.step(3);
        check("a new waypoint does not release it: still SYSTEM_FAULT, no movement (" + num(distance(p, b.pos())) + " m)",
              b.status() == SafetyStatus::LOCAL_STOP_LATCHED && b.tel().local_stop_cause == LocalStopCause::SYSTEM_FAULT
              && distance(p, b.pos()) < 1e-12);
        b.direct.set(clearObs());
        b.step();
        check("source back, release rule not yet satisfied: cause follows the CURRENT inputs, so PATH_BLOCKED (got "
              + std::string(toString(b.tel().local_stop_cause)) + ")",
              b.core->safety().latched() && b.tel().local_stop_cause == LocalStopCause::PATH_BLOCKED);
        b.step(2);
        check("3 distinct clear observations: released, cause NONE, moving toward the new waypoint",
              !b.core->safety().latched() && b.tel().local_stop_cause == LocalStopCause::NONE && b.pos().x < p.x);
    }
    {
        Bed b;   // a hazard latch that turns into a fault while latched
        b.goTo({10, 0});
        b.step();
        b.direct.set(obs3(occR(0.5), unknownR(), unknownR()));
        b.step();
        check("latched by a hazard: PATH_BLOCKED", b.tel().local_stop_cause == LocalStopCause::PATH_BLOCKED);
        SensorObservation lost;
        lost.validity = Validity::UNAVAILABLE;
        b.direct.set(lost);
        b.step();
        check("the sensor then fails: SYSTEM_FAULT", b.tel().local_stop_cause == LocalStopCause::SYSTEM_FAULT);
    }
    {
        Bed b;   // hardware emergency input
        b.goTo({10, 0});
        b.step();
        SensorObservation e = clearObs();
        e.emergency_input = true;
        b.direct.set(e);
        b.step();
        check("hardware emergency input: SYSTEM_FAULT", b.tel().emergency_stop && b.tel().local_stop_cause == LocalStopCause::SYSTEM_FAULT);
    }
    {
        Bed b;   // stream broken: permanent
        b.goTo({10, 0});
        b.step();
        b.mailbox.markStreamBroken("test");
        b.step();
        b.goTo({-10, 0});
        b.direct.set(clearObs());
        b.step(10);
        check("stream broken: SYSTEM_FAULT and it stays (permanent) whatever arrives afterwards",
              b.tel().emergency_stop && b.tel().local_stop_cause == LocalStopCause::SYSTEM_FAULT);
    }
    {
        Bed b;   // THE recovery: a latch by hazard, then a retreat waypoint whose direction is verified free
        b.goTo({10, 0});
        b.step(5);
        b.direct.set(obs3(occR(0.5), unknownR(), unknownR()));
        b.step();
        Point p = b.pos();
        b.java(JavaCommandType::REROUTE, 1.0, Point{p.x - 10.0, p.y});
        int64_t retreatId = b.nextId;
        b.direct.set(clearObs());   // behind the robot is free
        b.step(3);
        check("PATH_BLOCKED latch + a retreat whose direction is verified free: released and moving away (moved "
              + num(p.x - b.pos().x) + " m)", !b.core->safety().latched() && b.pos().x < p.x);
        check("active_command_id is the retreat's id (" + std::to_string(b.tel().active_command_id) + " == " + std::to_string(retreatId) + ")",
              b.tel().active_command_id == retreatId);
    }
}

void p02_distinctAcquisitions() {
    header("P2: releasing a stop and reconverging after avoidance count distinct measurements, not control ticks");
    {
        Bed b;   // a 2 Hz source on a 5 Hz control loop: every second tick sees the same frame again
        b.goTo({10, 0});
        b.step();
        b.direct.set(obs3(occR(0.5), unknownR(), unknownR()));
        b.step();
        check("latched", b.core->safety().latched());
        SlowSource slow{b, 2};
        int releasedAt = 0;
        for (int i = 1; i <= 8 && releasedAt == 0; ++i) {
            slow.tick(clearObs());
            if (!b.core->safety().latched()) {
                releasedAt = i;
            }
        }
        check("released at the 5th tick (3rd distinct frame, 0.8 s), not at the 3rd tick (got tick " + std::to_string(releasedAt) + ")",
              releasedAt == 5);
    }
    {
        Bed b;   // control: a source that delivers a new frame every tick keeps the old timing (3 ticks)
        b.goTo({10, 0});
        b.step();
        b.direct.set(obs3(occR(0.5), unknownR(), unknownR()));
        b.step();
        SlowSource fast{b, 1};
        int releasedAt = 0;
        for (int i = 1; i <= 8 && releasedAt == 0; ++i) {
            fast.tick(clearObs());
            if (!b.core->safety().latched()) {
                releasedAt = i;
            }
        }
        check("a new frame on every tick: released at the 3rd tick, as before (got tick " + std::to_string(releasedAt) + ")", releasedAt == 3);
    }
    {
        Bed b;   // reconvergence after avoidance
        b.goTo({10, 0});
        b.step();
        b.direct.set(obs3(occR(1.5), freeR(8.0), unknownR()));
        b.step(4);
        check("in LOCAL_AVOIDANCE", b.nav() == NavState::LOCAL_AVOIDANCE);
        SlowSource slow{b, 2};
        int backAt = 0;
        for (int i = 1; i <= 8 && backAt == 0; ++i) {
            slow.tick(clearObs());
            if (b.nav() == NavState::TRACKING_WAYPOINT) {
                backAt = i;
            }
        }
        check("with a 2 Hz source it reconverges at the 5th tick (3rd distinct frame), not the 3rd (got tick " + std::to_string(backAt) + ")",
              backAt == 5);
    }
}

void p03_nearestIsHazardOnly() {
    header("P3: telemetry nearest_obstacle_distance carries only the hazard that governs the motion");
    {
        Bed b;
        b.goTo({10, 0});
        b.direct.set(clearObs(0.9));   // verified free for 0.9 m only, no obstacle anywhere
        b.step(5);
        check("a 0.9 m free range is not an obstacle: nearest absent, no emergency (speed " + num(b.tel().measured_speed_mps) + ")",
              !b.tel().nearest_obstacle_m && !b.tel().emergency_stop);
    }
    {
        Bed b;
        b.goTo({10, 0});
        b.step();
        b.direct.set(obs3(occR(2.5), freeR(8.0), freeR(8.0)));
        b.step();
        check("AHEAD hazard at 2.5 m: nearest 2.5", b.tel().nearest_obstacle_m && std::fabs(*b.tel().nearest_obstacle_m - 2.5) < 1e-9);
    }
    {
        Bed b;
        b.goTo({10, 0});
        b.step();
        b.direct.set(obs3(freeR(8.0), freeR(8.0), occR(0.5)));   // a wall 0.5 m to the RIGHT while heading straight on
        b.step(3);
        check("a hazard beside the path (RIGHT, 0.5 m) does not govern: nearest absent, not stopped",
              !b.tel().nearest_obstacle_m && !b.tel().emergency_stop);
    }
}

void p04_activeCommandIdEcho() {
    header("P4: active_command_id echoes the id of the REROUTE whose waypoint is being executed");
    Bed b;
    b.step();
    check("before any command: 0", b.tel().active_command_id == 0);
    b.java(JavaCommandType::STOP, 0.0);
    b.step();
    check("STOP (id " + std::to_string(b.nextId) + ") does not change it", b.tel().active_command_id == 0);
    b.java(JavaCommandType::REROUTE, 1.0, Point{10, 0});
    int64_t first = b.nextId;
    b.step();
    check("REROUTE with a waypoint: its id (" + std::to_string(first) + ")", b.tel().active_command_id == first);
    b.java(JavaCommandType::CONTINUE, 1.0);
    b.java(JavaCommandType::SLOW_DOWN, 0.5);
    b.step();
    check("CONTINUE and SLOW_DOWN do not change it", b.tel().active_command_id == first);
    b.java(JavaCommandType::REROUTE, 1.0);   // malformed: no waypoint
    b.step();
    check("a REROUTE without a waypoint does not change it", b.tel().active_command_id == first);
    b.goTo({0, 10});
    b.goTo({0, 20});
    int64_t last = b.nextId;
    b.step();
    check("two REROUTEs drained in one tick: the latest wins (" + std::to_string(last) + ", target y " + num(b.core->target().y) + ")",
          b.tel().active_command_id == last && b.core->target().y == 20.0);
}

void p05_ageAndStale() {
    header("P5: a VALID observation of age a is as uncertain as a * speed more metres; a STALE supplementary source may veto, never certify");
    ManualClock clock;
    clock.advance(10.0);
    ScriptedSensor direct("direct");
    PerceptionConfig cfg;
    {
        LocalPerception p(cfg, {{&direct, SourceRole::REQUIRED_FOR_SAFETY}});
        direct.set(frameAt(obs3(occR(3.0), freeR(8.0), freeR(8.0)), clock.now()), false);
        LocalPerceptionState s0 = p.update(clock.now());
        check("age 0: AHEAD hazard 3.000 and LEFT free 8.000 are unchanged",
              std::fabs(*s0.sectors[0].hazard_m - 3.0) < 1e-9 && std::fabs(*s0.sectors[1].free_m - 8.0) < 1e-9);
        direct.set(frameAt(obs3(occR(3.0), freeR(8.0), freeR(8.0)), plusSeconds(clock.now(), -0.3)), false);
        LocalPerceptionState s1 = p.update(clock.now());
        check("age 0.3 s: hazard " + num(*s1.sectors[0].hazard_m) + " = 3.0 - 0.3 and LEFT free " + num(*s1.sectors[1].free_m) + " = 8.0 - 0.3",
              std::fabs(*s1.sectors[0].hazard_m - 2.7) < 1e-6 && std::fabs(*s1.sectors[1].free_m - 7.7) < 1e-6 && s1.required_valid);
        direct.set(frameAt(obs3(occR(3.0, 1.0, 0.1), freeR(8.0), unknownR()), plusSeconds(clock.now(), -0.3)), false);
        LocalPerceptionState s2 = p.update(clock.now());
        check("an existing uncertainty is added to (3.0 - (0.1 + 0.3) = 2.6); an UNKNOWN sector stays UNKNOWN",
              std::fabs(*s2.sectors[0].hazard_m - 2.6) < 1e-6 && s2.sectors[2].state == SectorState::UNKNOWN && !s2.sectors[2].free_m);
        PerceptionConfig fast;
        fast.age_compensation_speed_mps = 2.0;
        LocalPerception p2(fast, {{&direct, SourceRole::REQUIRED_FOR_SAFETY}});
        direct.set(frameAt(obs3(occR(3.0), freeR(8.0), freeR(8.0)), plusSeconds(clock.now(), -0.3)), false);
        check("the compensation speed is configurable (2.0 m/s: hazard 2.400)", std::fabs(*p2.update(clock.now()).sectors[0].hazard_m - 2.4) < 1e-6);
    }
    {
        ScriptedSensor py("py");
        LocalPerception p(cfg, {{&direct, SourceRole::REQUIRED_FOR_SAFETY}, {&py, SourceRole::SUPPLEMENTARY}});
        direct.set(frameAt(obs3(freeR(8.0), unknownR(), freeR(8.0)), clock.now()), false);   // the required sensor is blind to LEFT
        SensorObservation stale = obs3(occR(2.0), freeR(6.0), unknownR());
        stale.validity = Validity::STALE;
        py.set(frameAt(stale, plusSeconds(clock.now(), -0.8)), false);
        LocalPerceptionState s = p.update(clock.now());
        check("a STALE hazard still vetoes: AHEAD OCCUPIED, hazard " + num(s.sectors[0].hazard_m.value_or(-1)) + " = 2.0 - 0.8",
              s.sectors[0].state == SectorState::OCCUPIED && std::fabs(*s.sectors[0].hazard_m - 1.2) < 1e-6);
        check("a STALE 'free' certifies nothing: LEFT stays UNKNOWN", s.sectors[1].state == SectorState::UNKNOWN);
        check("the required source is VALID: no fault", s.required_valid);
        SensorObservation fresh = stale;
        fresh.validity = Validity::VALID;
        py.set(frameAt(fresh, clock.now()), false);
        LocalPerceptionState sv = p.update(clock.now());
        check("the same frame while VALID does certify LEFT (a valid supplementary source may verify free space)",
              sv.sectors[1].state == SectorState::FREE_VERIFIED && std::fabs(*sv.sectors[1].free_m - 6.0) < 1e-9);
    }
    {
        ScriptedSensor req("req");
        LocalPerception p(cfg, {{&req, SourceRole::REQUIRED_FOR_SAFETY}});
        req.set(frameAt(obs3(occR(2.0), freeR(8.0), freeR(8.0)), plusSeconds(clock.now(), -0.6)), false);
        LocalPerceptionState s = p.update(clock.now());
        check("a REQUIRED source 0.6 s old is STALE: required_valid false (no veto path for required sources)", !s.required_valid);
        check("and nothing from that frame is fused: no hazard, no free range (the stop comes from the fault, not from old data)",
              !s.sectors[0].hazard_m && !s.sectors[1].free_m);
    }
    {
        ScriptedSensor d2("d2"), py2("py2");
        LocalPerception p(cfg, {{&d2, SourceRole::REQUIRED_FOR_SAFETY}, {&py2, SourceRole::SUPPLEMENTARY}});
        d2.set(frameAt(obs3(freeR(8.0), freeR(8.0), freeR(8.0)), clock.now()), false);
        SensorObservation st = obs3(occR(5.0), unknownR(), unknownR());
        st.validity = Validity::STALE;
        py2.set(frameAt(st, plusSeconds(clock.now(), -1.0)), false);
        check("first update: the required frame is new", p.update(clock.now()).sectors[index(Sector::AHEAD)].new_evidence);
        clock.advance(0.2);
        d2.set(frameAt(obs3(freeR(8.0), freeR(8.0), freeR(8.0)), plusSeconds(clock.now(), -0.2)), false);   // same acquired_at as before
        check("same required frame, stale source still stale: not new", !p.update(clock.now()).sectors[index(Sector::AHEAD)].new_evidence);
        py2.set(frameAt(st, plusSeconds(clock.now(), -0.9)), false);   // a stale frame with a different acquired_at
        check("a stale frame with a different acquired_at is not a new acquisition either", !p.update(clock.now()).sectors[index(Sector::AHEAD)].new_evidence);
        d2.set(frameAt(obs3(freeR(8.0), freeR(8.0), freeR(8.0)), clock.now()), false);
        check("a new acquired_at on the required source is new", p.update(clock.now()).sectors[index(Sector::AHEAD)].new_evidence);
    }
}

void p06_startupChecks() {
    header("P6: startup checks (coverage declaration and numeric relations)");
    std::vector<Sector> all = {Sector::AHEAD, Sector::LEFT, Sector::RIGHT};
    SourceCoverage sim{"sim-proximity", SourceRole::REQUIRED_FOR_SAFETY, {{"obstacle", all}}};
    SourceCoverage py{"python-perception", SourceRole::SUPPLEMENTARY, {{"obstacle", all}}};
    check("today's build (sim REQUIRED sees 'obstacle' in every sector, python SUPPLEMENTARY): no findings",
          checkCoverage({sim, py}, {"obstacle"}).empty());
    py.detects["low_box"] = all;
    std::vector<ConfigFinding> f = checkCoverage({sim, py}, {"obstacle", "low_box"});
    int errors = 0, warnings = 0;
    for (const ConfigFinding& x : f) {
        (x.error ? errors : warnings)++;
    }
    check("'low_box' seen only by the SUPPLEMENTARY python source: 1 error (AHEAD) + 2 warnings (LEFT, RIGHT) (got "
          + std::to_string(errors) + "/" + std::to_string(warnings) + ")", errors == 1 && warnings == 2);
    check("the message names the class, the source and the remedy",
          !f.empty() && f[0].message.find("low_box") != std::string::npos && f[0].message.find("python-perception") != std::string::npos
          && f[0].message.find("REQUIRED_FOR_SAFETY") != std::string::npos);
    py.role = SourceRole::REQUIRED_FOR_SAFETY;
    check("the same declaration with python promoted to REQUIRED_FOR_SAFETY: no findings", checkCoverage({sim, py}, {"obstacle", "low_box"}).empty());
    SourceCoverage cone{"cone", SourceRole::REQUIRED_FOR_SAFETY, {{"obstacle", {Sector::AHEAD}}}};
    std::vector<ConfigFinding> fc = checkCoverage({cone}, {"obstacle"});
    check("a required sensor that covers AHEAD only: 2 warnings (LEFT, RIGHT), no error", fc.size() == 2 && !fc[0].error && !fc[1].error);
    SourceCoverage onlySupp{"p", SourceRole::SUPPLEMENTARY, {}};
    std::vector<ConfigFinding> fn = checkCoverage({onlySupp}, {});
    check("no REQUIRED source at all is an error", fn.size() == 1 && fn[0].error);

    RobotConfig c;
    check("default RobotConfig passes the numeric checks", checkRobotConfig(c).empty());
    c.perception.age_compensation_speed_mps = 0.5;
    check("age_compensation_speed_mps below cruise_speed_mps is an error", checkRobotConfig(c).size() == 1 && checkRobotConfig(c)[0].error);
    c = RobotConfig{};
    c.cruise_speed_mps = 2.0;
    check("raising cruise_speed_mps to 2.0 without raising the compensation speed is caught", checkRobotConfig(c).size() == 1);
    c = RobotConfig{};
    c.python.stale_after_s = 3.0;
    check("python stale_after_s above unavailable_after_s is an error", checkRobotConfig(c).size() == 1);

    // Package C, C++ side: the passage width the C++ agent keeps free must equal the one Java's capacity model assumes.
    // Java: GraphEdge.DEFAULT_ROBOT_WIDTH_METERS (0.6) + SAFETY_MARGIN_METERS (0.3). If either side changes, change both.
    RobotConfig d;
    double cppPassage = 2.0 * (d.nav.robot_half_width_m + d.nav.clearance_margin_m);
    check("geometry: C++ 2 * (half width + margin) = " + num(cppPassage) + " m equals Java's 0.6 + 0.3 = 0.9 m", std::fabs(cppPassage - 0.9) < 1e-9);
}

void p07_timestampAndHeading() {
    header("P7: telemetry timestamp is the robot's monotonic clock at the instant the reported pose refers to; heading_rad is the commanded direction");
    Bed b;
    b.clock.advance(100.0);
    b.goTo({0, 10});
    std::vector<int64_t> ts;
    for (int i = 0; i < 4; ++i) {
        b.step();
        ts.push_back(b.tel().timestamp_ms);
    }
    check("timestamps 100400, 100600, 100800, 101000 ms: tick time + control period, the instant of the post-step position (got "
          + std::to_string(ts[0]) + ", " + std::to_string(ts[1]) + ", " + std::to_string(ts[2]) + ", " + std::to_string(ts[3]) + ")",
          ts[0] == 100400 && ts[1] == 100600 && ts[2] == 100800 && ts[3] == 101000);
    check("heading_rad is the COMMANDED direction (waypoint straight up -> pi/2); equal to the body orientation only in the simulator ("
          + num(b.motion->pose().heading_rad, 4) + ")", std::fabs(b.motion->pose().heading_rad - kPi / 2.0) < 1e-6);
}

// ===============================================================================================================
// Package D (timestamped pose infrastructure) - new scenarios
// ===============================================================================================================
SteadyTime tMs(int64_t ms) { return SteadyTime{} + std::chrono::milliseconds(ms); }   // exact, unlike plusSeconds(1.2)

PoseSample poseMs(int64_t ms, double x, double y, std::optional<double> yawRad = std::nullopt) {
    PoseSample s;
    s.t = tMs(ms);
    s.position = {x, y};
    s.body_yaw_rad = yawRad;
    return s;
}

double secondsOf(SteadyTime t) { return secondsBetween(SteadyTime{}, t); }

bool nearly(double a, double b, double eps = 1e-9) { return std::fabs(a - b) < eps; }

bool isOk(const PoseLookup& l) {
    return l.status == PoseLookupStatus::OK_EXACT || l.status == PoseLookupStatus::OK_INTERPOLATED;
}

std::string yawText(const PoseLookup& l) { return l.pose.body_yaw_rad ? num(radToDeg(*l.pose.body_yaw_rad), 3) + " deg" : "absent"; }

void p08_poseHistoryLookups() {
    header("P8: pose history lookups - exact, interpolated, never extrapolated, gap limit, empty history, one sample");
    PoseHistory h{PoseHistoryConfig{}};
    PoseLookup e = h.poseAt(tMs(1000));
    check("empty history: EMPTY, size 0, no oldest or newest (got " + std::string(toString(e.status)) + ")",
          e.status == PoseLookupStatus::EMPTY && h.size() == 0 && !h.oldest() && !h.newest());
    check("first sample accepted", h.record(poseMs(1000, 1.0, 2.0, 0.1)) == PoseRecordResult::ACCEPTED);
    PoseLookup one = h.poseAt(tMs(1000));
    check("one sample: a query exactly on it is OK_EXACT with its pose (got " + std::string(toString(one.status)) + ")",
          one.status == PoseLookupStatus::OK_EXACT && one.pose.position.x == 1.0 && one.pose.position.y == 2.0
          && one.pose.body_yaw_rad && *one.pose.body_yaw_rad == 0.1);
    check("one sample: 1 ms before it is TOO_OLD, 1 ms after it is TOO_NEW",
          h.poseAt(tMs(999)).status == PoseLookupStatus::TOO_OLD && h.poseAt(tMs(1001)).status == PoseLookupStatus::TOO_NEW);
    h.record(poseMs(1200, 1.2, 2.0, 0.1));
    PoseLookup mid = h.poseAt(tMs(1100));
    check("between two samples 200 ms apart: OK_INTERPOLATED, position linear, x 1.100 (got "
          + std::string(toString(mid.status)) + ", x " + num(mid.pose.position.x) + ")",
          mid.status == PoseLookupStatus::OK_INTERPOLATED && nearly(mid.pose.position.x, 1.1) && nearly(mid.pose.position.y, 2.0)
          && mid.pose.body_yaw_rad && nearly(*mid.pose.body_yaw_rad, 0.1) && mid.pose.t == tMs(1100));
    PoseLookup quarter = h.poseAt(tMs(1050));
    check("at 25 % of the bracket: x 1.050 (got " + num(quarter.pose.position.x) + ")",
          quarter.status == PoseLookupStatus::OK_INTERPOLATED && nearly(quarter.pose.position.x, 1.05));
    PoseLookup atOldest = h.poseAt(tMs(1000));
    PoseLookup atNewest = h.poseAt(tMs(1200));
    check("a query exactly at the oldest and exactly at the newest sample: OK_EXACT (x 1.000 and 1.200)",
          atOldest.status == PoseLookupStatus::OK_EXACT && atOldest.pose.position.x == 1.0
          && atNewest.status == PoseLookupStatus::OK_EXACT && atNewest.pose.position.x == 1.2);
    check("never extrapolated: 1 ms after the newest is TOO_NEW, 1 ms before the oldest is TOO_OLD",
          h.poseAt(tMs(1201)).status == PoseLookupStatus::TOO_NEW && h.poseAt(tMs(999)).status == PoseLookupStatus::TOO_OLD);
    h.record(poseMs(1800, 1.8, 2.0, 0.1));   // 600 ms after the previous sample: wider than max_gap_s 0.5
    check("a bracket wider than max_gap_s (600 ms): GAP_TOO_LARGE (got " + std::string(toString(h.poseAt(tMs(1500)).status)) + ")",
          h.poseAt(tMs(1500)).status == PoseLookupStatus::GAP_TOO_LARGE);
    check("... while the samples at both ends of that gap are still served exactly",
          h.poseAt(tMs(1200)).status == PoseLookupStatus::OK_EXACT && h.poseAt(tMs(1800)).status == PoseLookupStatus::OK_EXACT);
    h.record(poseMs(2300, 2.3, 2.0, 0.1));   // exactly max_gap_s after the previous sample
    PoseLookup edge = h.poseAt(tMs(2050));
    check("a bracket of exactly max_gap_s (500 ms) is still interpolated (x " + num(edge.pose.position.x) + ")",
          edge.status == PoseLookupStatus::OK_INTERPOLATED && nearly(edge.pose.position.x, 2.05));
    check("size 4, oldest 1000 ms, newest 2300 ms", h.size() == 4 && h.oldest() == tMs(1000) && h.newest() == tMs(2300));
}

void p09_poseHistoryRecordRules() {
    header("P9: pose history record rules - bounded ring with eviction, duplicate, conflicting duplicate, out of order, invalid");
    PoseHistoryConfig cfg;
    cfg.capacity = 4;
    PoseHistory h(cfg);
    size_t maxSize = 0;
    bool allAccepted = true;
    for (int i = 0; i < 10; ++i) {
        allAccepted = allAccepted && h.record(poseMs(200 * i, 0.2 * i, 0.0)) == PoseRecordResult::ACCEPTED;
        maxSize = std::max(maxSize, h.size());
    }
    check("10 samples into a ring of 4: all accepted, size never above 4 (max " + std::to_string(maxSize) + ", now "
          + std::to_string(h.size()) + ")", allAccepted && maxSize == 4 && h.size() == 4);
    check("the 6 oldest were evicted: oldest 1200 ms, newest 1800 ms", h.oldest() == tMs(1200) && h.newest() == tMs(1800));
    check("an evicted time answers TOO_OLD (1000 ms and 0 ms)",
          h.poseAt(tMs(1000)).status == PoseLookupStatus::TOO_OLD && h.poseAt(tMs(0)).status == PoseLookupStatus::TOO_OLD);
    PoseLookup in = h.poseAt(tMs(1300));
    check("the retained range still interpolates after the wrap-around (1300 ms -> x " + num(in.pose.position.x) + ")",
          in.status == PoseLookupStatus::OK_INTERPOLATED && nearly(in.pose.position.x, 1.3));
    check("the same time with identical data: DUPLICATE_IGNORED (idempotent), size unchanged",
          h.record(poseMs(1800, 0.2 * 9, 0.0)) == PoseRecordResult::DUPLICATE_IGNORED && h.size() == 4);
    PoseRecordResult conflict = h.record(poseMs(1800, 5.0, 0.0));
    check("the same time with different data: REJECTED_CONFLICTING_DUPLICATE, the stored sample stays (x "
          + num(h.poseAt(tMs(1800)).pose.position.x) + ")",
          conflict == PoseRecordResult::REJECTED_CONFLICTING_DUPLICATE && nearly(h.poseAt(tMs(1800)).pose.position.x, 1.8));
    check("an older sample: REJECTED_OUT_OF_ORDER", h.record(poseMs(1700, 1.7, 0.0)) == PoseRecordResult::REJECTED_OUT_OF_ORDER);
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    check("a non-finite x, y or yaw: REJECTED_INVALID (3 cases)",
          h.record(poseMs(2000, nan, 0.0)) == PoseRecordResult::REJECTED_INVALID
          && h.record(poseMs(2000, 0.0, inf)) == PoseRecordResult::REJECTED_INVALID
          && h.record(poseMs(2000, 0.0, 0.0, nan)) == PoseRecordResult::REJECTED_INVALID);
    PoseHistoryStats st = h.stats();
    check("rejections are counted, never thrown: accepted 10, duplicate 1, conflicting 1, out of order 1, invalid 3 (got "
          + std::to_string(st.accepted) + ", " + std::to_string(st.duplicates) + ", " + std::to_string(st.conflicting) + ", "
          + std::to_string(st.out_of_order) + ", " + std::to_string(st.invalid) + "), nothing rejected was stored",
          st.accepted == 10 && st.duplicates == 1 && st.conflicting == 1 && st.out_of_order == 1 && st.invalid == 3
          && h.size() == 4 && h.newest() == tMs(1800));
}

void p10_poseHistoryYaw() {
    header("P10: body yaw in the history - normalised to (-pi, pi], shortest arc across +-pi, ambiguous rotations refused");
    check("normalizeAngle: -pi -> pi, 3 pi - 0.5 -> pi - 0.5, 2 pi + 0.25 -> 0.25, -3 pi + 0.5 -> -pi + 0.5, -0.5 unchanged",
          normalizeAngle(-kPi) == kPi && nearly(normalizeAngle(3.0 * kPi - 0.5), kPi - 0.5)
          && nearly(normalizeAngle(2.0 * kPi + 0.25), 0.25) && nearly(normalizeAngle(-3.0 * kPi + 0.5), -kPi + 0.5)
          && normalizeAngle(-0.5) == -0.5);
    PoseHistory cross{PoseHistoryConfig{}};
    cross.record(poseMs(0, 0.0, 0.0, degToRad(179.0)));
    cross.record(poseMs(200, 0.2, 0.0, degToRad(-179.0)));
    PoseLookup c50 = cross.poseAt(tMs(100));
    check("179 deg -> -179 deg at 50 %: 180 deg along the 2 deg arc, never 0 (got " + yawText(c50) + ")",
          c50.status == PoseLookupStatus::OK_INTERPOLATED && c50.pose.body_yaw_rad && nearly(std::fabs(*c50.pose.body_yaw_rad), kPi));
    PoseLookup c25 = cross.poseAt(tMs(50));
    check("... and 179.5 deg at 25 % (got " + yawText(c25) + ")",
          c25.pose.body_yaw_rad && nearly(*c25.pose.body_yaw_rad, degToRad(179.5)));
    PoseHistory turn{PoseHistoryConfig{}};
    turn.record(poseMs(0, 0.0, 0.0, degToRad(10.0)));
    turn.record(poseMs(200, 0.2, 0.0, degToRad(30.0)));
    PoseLookup t25 = turn.poseAt(tMs(50));
    check("10 deg -> 30 deg at 25 %: 15 deg (got " + yawText(t25) + ")",
          t25.pose.body_yaw_rad && nearly(*t25.pose.body_yaw_rad, degToRad(15.0)));
    PoseHistory flip{PoseHistoryConfig{}};
    flip.record(poseMs(0, 0.0, 0.0, 0.0));
    flip.record(poseMs(200, 0.2, 0.0, kPi));
    PoseLookup f = flip.poseAt(tMs(100));
    check("a 180 deg step is ambiguous: no yaw (got " + yawText(f) + "), the position is still returned (x " + num(f.pose.position.x) + ")",
          f.status == PoseLookupStatus::OK_INTERPOLATED && !f.pose.body_yaw_rad && nearly(f.pose.position.x, 0.1));
    PoseHistory quarterTurn{PoseHistoryConfig{}};
    quarterTurn.record(poseMs(0, 0.0, 0.0, 0.0));
    quarterTurn.record(poseMs(200, 0.2, 0.0, kPi / 2.0));
    PoseLookup qt = quarterTurn.poseAt(tMs(100));
    check("a step of exactly max_yaw_step_rad (90 deg) is refused too: no yaw (got " + yawText(qt) + ")",
          qt.status == PoseLookupStatus::OK_INTERPOLATED && !qt.pose.body_yaw_rad);
    PoseHistory half{PoseHistoryConfig{}};
    half.record(poseMs(0, 0.0, 0.0));   // no yaw known
    half.record(poseMs(200, 0.2, 0.0, 0.5));
    PoseLookup hl = half.poseAt(tMs(100));
    check("one bracketing sample without yaw: no yaw, the position is kept (x " + num(hl.pose.position.x) + ")",
          hl.status == PoseLookupStatus::OK_INTERPOLATED && !hl.pose.body_yaw_rad && nearly(hl.pose.position.x, 0.1));
    check("exact hits keep each sample's own yaw: absent at 0 ms, 0.5 at 200 ms",
          !half.poseAt(tMs(0)).pose.body_yaw_rad && half.poseAt(tMs(200)).pose.body_yaw_rad
          && *half.poseAt(tMs(200)).pose.body_yaw_rad == 0.5);
    PoseHistory norm{PoseHistoryConfig{}};
    norm.record(poseMs(0, 0.0, 0.0, 2.0 * kPi + 0.25));
    PoseLookup nl = norm.poseAt(tMs(0));
    check("record() stores the yaw normalised: 2 pi + 0.25 rad -> 0.25 rad (got "
          + (nl.pose.body_yaw_rad ? num(*nl.pose.body_yaw_rad, 3) + " rad" : std::string("absent")) + ")",
          nl.pose.body_yaw_rad && nearly(*nl.pose.body_yaw_rad, 0.25));
}

void p11_poseHistoryInControlCore() {
    header("P11: ControlCore records the pose of every tick at the instant its snapshot refers to (the D.2 pin)");
    Bed b;
    b.clock.advance(100.0);
    b.goTo({100, 0});
    b.step();
    SteadyTime firstTick = b.clock.now();   // 100.2 s: the robot is at x 0 then and moves at 1.0 m/s from that tick on
    const PoseHistory& hist = b.core->poseHistory();
    PoseLookup seed = b.core->poseAt(firstTick);
    check("after the first tick: 2 samples - the seed at the tick's time (x 0) and the post-step pose one control period later",
          hist.size() == 2 && hist.oldest() == firstTick && hist.newest() == plusSeconds(firstTick, b.cfg.control_period_s)
          && seed.status == PoseLookupStatus::OK_EXACT && seed.pose.position.x == 0.0);
    b.step(4);
    check("after 5 ticks: 6 samples, the newest at the last tick's time + control period",
          hist.size() == 6 && hist.newest() == plusSeconds(b.clock.now(), b.cfg.control_period_s));
    TelemetrySnapshot t = b.tel();
    check("the snapshot timestamp is the last tick's time + control period: 101200 ms (got " + std::to_string(t.timestamp_ms) + ")",
          t.timestamp_ms == 101200);
    PoseLookup pin = b.core->poseAt(tMs(t.timestamp_ms));
    check("D.2 pin: poseAt(snapshot timestamp) is OK_EXACT and equals the snapshot position (x " + num(t.position.x) + ", got "
          + std::string(toString(pin.status)) + " x " + num(pin.pose.position.x) + ")",
          pin.status == PoseLookupStatus::OK_EXACT && pin.pose.position.x == t.position.x && pin.pose.position.y == t.position.y);
    bool analytic = true;
    std::string seen;
    for (int ms : {100250, 100300, 100550, 100990, 101150}) {
        PoseLookup l = b.core->poseAt(tMs(ms));
        double expect = (ms - 100200) / 1000.0;   // x(t) = 1.0 m/s * (t - 100.2 s)
        seen += " " + num(l.pose.position.x);
        if (!isOk(l) || !nearly(l.pose.position.x, expect) || !nearly(l.pose.position.y, 0.0)) {
            analytic = false;
        }
    }
    check("between ticks the history follows the analytic trajectory x(t) = 1.0 m/s * (t - 100.2 s) (x:" + seen + ")", analytic);
    check("before the first tick: TOO_OLD; 1 ms after the newest sample: TOO_NEW",
          b.core->poseAt(tMs(100199)).status == PoseLookupStatus::TOO_OLD
          && b.core->poseAt(tMs(101201)).status == PoseLookupStatus::TOO_NEW);
}

// A motion backend that does not know its orientation: it keeps IMotionBackend's default bodyYaw().
class NoYawBackend final : public IMotionBackend {
public:
    explicit NoYawBackend(MotionConfig config) : inner_(config) {}
    void apply(double speed_mps, double heading_rad) override { inner_.apply(speed_mps, heading_rad); }
    void step(double dt_s) override { inner_.step(dt_s); }
    Pose pose() const override { return inner_.pose(); }
    double measuredSpeed() const override { return inner_.measuredSpeed(); }

private:
    SimulatedMotionBackend inner_;
};

void p12_bodyYaw() {
    header("P12: body yaw is the backend's physical orientation, never the commanded heading; absent when the backend does not know it");
    RobotConfig c;
    c.motion.body_yaw_rad = 0.3;
    Bed b(c);
    b.goTo({0, 10});   // commanded heading +90 deg
    b.step(2);
    std::optional<double> yaw = b.motion->bodyYaw();
    check("the simulated base translates without rotating: commanded heading " + num(radToDeg(b.motion->pose().heading_rad), 1)
          + " deg, body yaw the configured 0.3 rad (got " + (yaw ? num(*yaw, 3) : std::string("absent")) + ")",
          nearly(b.motion->pose().heading_rad, kPi / 2.0) && yaw && *yaw == 0.3);
    check("the snapshot carries body_yaw_rad 0.3, not the heading", b.tel().body_yaw_rad && *b.tel().body_yaw_rad == 0.3);
    PoseLookup l = b.core->poseAt(tMs(b.tel().timestamp_ms));
    check("the history sample at the snapshot time carries the same yaw (" + yawText(l) + ")",
          l.status == PoseLookupStatus::OK_EXACT && l.pose.body_yaw_rad && *l.pose.body_yaw_rad == 0.3);
    Bed d;
    d.goTo({10, 0});
    d.step();
    check("default MotionConfig: body yaw 0.0 is reported (the simulation's defined truth, not 'unknown')",
          d.tel().body_yaw_rad && *d.tel().body_yaw_rad == 0.0);

    RobotConfig nc;
    ManualClock clock;
    NoYawBackend motion(nc.motion);
    CommandMailbox mailbox;
    TelemetryChannel telemetry;
    ScriptedSensor direct("direct");
    LocalPerception perception(nc.perception, {{&direct, SourceRole::REQUIRED_FOR_SAFETY}});
    ControlCore core(nc, clock, motion, mailbox, perception, nullptr, telemetry, [](const std::string&) {});
    mailbox.post(JavaCommand{JavaCommandType::REROUTE, 1, 1.0, Point{10, 0}});
    for (int i = 0; i < 3; ++i) {
        clock.advance(nc.control_period_s);
        core.tick();
    }
    TelemetrySnapshot s = *telemetry.latest();
    PoseLookup exact = core.poseAt(tMs(s.timestamp_ms));
    std::optional<SteadyTime> oldest = core.poseHistory().oldest();
    PoseLookup between = oldest ? core.poseAt(plusSeconds(*oldest, 0.1)) : PoseLookup{};
    check("a backend without orientation: bodyYaw() is nullopt and the snapshot has no body_yaw_rad",
          !motion.bodyYaw() && !s.body_yaw_rad);
    check("... and its history samples have no yaw while the position is kept (x " + num(exact.pose.position.x) + ")",
          exact.status == PoseLookupStatus::OK_EXACT && !exact.pose.body_yaw_rad && nearly(exact.pose.position.x, 0.6)
          && between.status == PoseLookupStatus::OK_INTERPOLATED && !between.pose.body_yaw_rad);
}

void p13_poseHistoryConfigChecks() {
    header("P13: startup checks of the pose history settings (an error refuses to start)");
    RobotConfig ok;
    check("defaults: capacity 128, max gap 0.5 s (>= 2 control periods), max yaw step pi/2 - no finding",
          ok.pose_history.capacity == 128 && ok.pose_history.max_gap_s == 0.5
          && nearly(ok.pose_history.max_yaw_step_rad, kPi / 2.0) && checkRobotConfig(ok).empty());
    RobotConfig gap;
    gap.pose_history.max_gap_s = 0.3;
    std::vector<ConfigFinding> fg = checkRobotConfig(gap);
    check("max_gap_s 0.3 < 2 * control_period_s 0.4: an ERROR (" + (fg.empty() ? std::string("none") : fg[0].message) + ")",
          fg.size() == 1 && fg[0].error && fg[0].message.find("max_gap_s") != std::string::npos);
    RobotConfig cap;
    cap.pose_history.capacity = 1;
    std::vector<ConfigFinding> fc = checkRobotConfig(cap);
    check("capacity 1 < 2: an ERROR (" + (fc.empty() ? std::string("none") : fc[0].message) + ")",
          fc.size() == 1 && fc[0].error && fc[0].message.find("capacity") != std::string::npos);
}

void p14_poseHistoryConcurrentReader() {
    header("P14: the control thread writes the pose history while another thread reads it (watchdog 60 s; also under TSAN)");
    Bed b;
    b.goTo({100000, 0});
    const int kTicks = 3000;
    std::atomic<bool> done{false};
    auto control = std::async(std::launch::async, [&] {
        for (int i = 0; i < kTicks; ++i) b.step();
        done.store(true);
        return true;
    });
    struct ReadStats {
        long ok = 0;
        long refused = 0;
        double worst = 0.0;
    };
    auto reader = std::async(std::launch::async, [&] {
        ReadStats r;
        const PoseHistory& h = b.core->poseHistory();
        int k = 0;
        while (!done.load()) {
            std::optional<SteadyTime> o = h.oldest();
            std::optional<SteadyTime> n = h.newest();
            if (!o || !n) {
                std::this_thread::yield();
                continue;
            }
            SteadyTime q = *o + (*n - *o) * (k % 11) / 10;
            ++k;
            PoseLookup l = h.poseAt(q);
            if (isOk(l)) {
                ++r.ok;
                double expect = secondsOf(q) - 0.2;   // x(t) = 1.0 m/s * (t - 0.2 s): the first tick is at 0.2 s
                r.worst = std::max(r.worst, std::fabs(l.pose.position.x - expect) + std::fabs(l.pose.position.y));
            } else {
                ++r.refused;   // the window moved between oldest()/newest() and poseAt(): an explicit refusal is fine
            }
        }
        return r;
    });
    auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
    bool finished = control.wait_until(deadline) == std::future_status::ready
                    && reader.wait_until(deadline) == std::future_status::ready;
    check("watchdog: writer and reader finished within 60 s (no deadlock)", finished);
    if (!finished) {
        std::cout << "  (aborting: a thread is stuck)" << std::endl;
        std::exit(1);
    }
    control.get();
    ReadStats r = reader.get();
    check("the reader got OK lookups while the writer ran (" + std::to_string(r.ok) + " OK, " + std::to_string(r.refused)
          + " explicit refusals)", r.ok > 0);
    check("every OK lookup lies on the analytic trajectory x(t) = t - 0.2 s (worst error " + fmt(r.worst, 12) + " m <= 1e-6)",
          r.ok > 0 && r.worst <= 1e-6);
    check("the ring stayed bounded: size " + std::to_string(b.core->poseHistory().size()) + " == capacity 128 after "
          + std::to_string(kTicks + 1) + " samples", b.core->poseHistory().size() == 128);
}

// ===============================================================================================================
// Package G (perception time contract, independent acquisition counting) - new scenarios
// ===============================================================================================================

const char* const kSharedDomain = "linux-clock-monotonic";

int64_t nsOf(SteadyTime t) { return std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count(); }

SenderTime sharedStamp(int64_t captureNs, double declaredS = 0.0, const std::string& domain = kSharedDomain) {
    SenderTime s;
    s.domain = domain;
    s.capture_ns = captureNs;
    s.declared_uncertainty_s = declaredS;
    return s;
}

PythonAdapterConfig sharedConfig() {
    PythonAdapterConfig c;
    c.time_mode = PerceptionTimeMode::SHARED_CLOCK;
    return c;
}

// A message stamped with its capture time in the shared domain (frame_id = seq, as msg()).
PerceptionMessage stamped(const std::string& session, uint64_t seq, SteadyTime capture, double uncertaintyMs = 0.0) {
    PerceptionMessage m = msg(session, seq);
    m.sender_age_at_send_ms.reset();
    m.clock_domain = kSharedDomain;
    m.capture_time_ns = nsOf(capture);
    m.capture_uncertainty_ms = uncertaintyMs;
    return m;
}

uint64_t rejected(const PythonPerceptionAdapter& a, RejectReason r) { return a.stats().rejected[static_cast<int>(r)]; }

void g01_clockMappers() {
    header("G1: clock mappers - SHARED is the identity inside ONE named domain with explicit rejects; RELATIVE centre / half-width");
    SharedClockMapper shared(kSharedDomain, 0.002, 0.005);   // floor 2 ms, max future 5 ms
    SteadyTime rx = tMs(100000);
    RejectReason why = RejectReason::COUNT;
    std::optional<MappedTime> zero = shared.map(sharedStamp(0), rx, &why);
    check("SHARED: a capture of 0 ns maps to the clock's epoch exactly", zero && zero->acquired_at == SteadyTime{});
    int64_t big = nsOf(rx) - 1;
    std::optional<MappedTime> large = shared.map(sharedStamp(big), rx, &why);
    check("SHARED: a large capture (" + std::to_string(big) + " ns) maps to the same instant, to the nanosecond",
          large && nsOf(large->acquired_at) == big);
    check("SHARED: the floor applies when the sender declares 0 (uncertainty " + num(large ? large->uncertainty_s : -1, 3) + " s)",
          large && nearly(large->uncertainty_s, 0.002));
    std::optional<MappedTime> declared = shared.map(sharedStamp(big, 0.030), rx, &why);
    check("SHARED: a declared 30 ms above the floor is kept", declared && nearly(declared->uncertainty_s, 0.030));
    why = RejectReason::COUNT;
    check("SHARED: a stamp of another domain -> CLOCK_DOMAIN_MISMATCH, never converted",
          !shared.map(sharedStamp(big, 0.0, "python-time-time"), rx, &why) && why == RejectReason::CLOCK_DOMAIN_MISMATCH);
    SenderTime noStamp;
    noStamp.domain = kSharedDomain;
    why = RejectReason::COUNT;
    check("SHARED: no capture stamp -> MISSING_TIMESTAMP", !shared.map(noStamp, rx, &why) && why == RejectReason::MISSING_TIMESTAMP);
    why = RejectReason::COUNT;
    check("SHARED: a capture 6 ms after receipt (beyond max_future 5 ms) -> TIMESTAMP_IN_FUTURE",
          !shared.map(sharedStamp(nsOf(rx) + 6000000), rx, &why) && why == RejectReason::TIMESTAMP_IN_FUTURE);
    std::optional<MappedTime> soon = shared.map(sharedStamp(nsOf(rx) + 4000000), rx, &why);
    check("SHARED: a capture 4 ms after receipt (within max_future) is accepted as stated, never clamped",
          soon && nsOf(soon->acquired_at) == nsOf(rx) + 4000000);

    RelativeAgeMapper relative(0.002, 0.040);   // floor 2 ms, transport bound 40 ms
    SenderTime aged;
    aged.age_at_send_s = 0.100;
    aged.declared_uncertainty_s = 0.010;
    std::optional<MappedTime> r = relative.map(aged, rx, &why);
    check("RELATIVE: centre = receipt - age - bound/2 = 100 - 0.100 - 0.020 s (got " + num(r ? secondsOf(r->acquired_at) : -1, 3) + ")",
          r && nearly(secondsOf(r->acquired_at), 100.0 - 0.120, 1e-9));
    check("RELATIVE: half-width = max(declared, floor) + bound/2 = 0.010 + 0.020 s (got " + num(r ? r->uncertainty_s : -1, 3) + ")",
          r && nearly(r->uncertainty_s, 0.030));
    check("RELATIVE: [centre - hw, centre + hw] = [rx - 0.150, rx - 0.090], every capture consistent with a delay in [0, bound]",
          r && nearly(secondsOf(r->acquired_at) - r->uncertainty_s, 100.0 - 0.150, 1e-9)
          && nearly(secondsOf(r->acquired_at) + r->uncertainty_s, 100.0 - 0.090, 1e-9));
    SenderTime noAge;
    why = RejectReason::COUNT;
    check("RELATIVE: no age at send -> MISSING_TIMESTAMP", !relative.map(noAge, rx, &why) && why == RejectReason::MISSING_TIMESTAMP);
    PythonAdapterConfig defaults;
    RelativeAgeMapper today(defaults.min_capture_uncertainty_s, defaults.assumed_max_transport_latency_s);
    SenderTime a150;
    a150.age_at_send_s = 0.150;
    std::optional<MappedTime> d = today.map(a150, rx, &why);
    check("RELATIVE with the DEFAULT config (bound 0, floor 0) reproduces today's acquired_at = receipt - age exactly, uncertainty 0",
          d && d->acquired_at == plusSeconds(rx, -0.150) && d->uncertainty_s == 0.0);
}

void g02_adapterTimeContract() {
    header("G2: adapter time contract - age from the capture, a transport delay makes data OLDER, re-sends and late messages change nothing");
    {
        ManualClock clock;
        clock.advance(100.0);
        PythonPerceptionAdapter a(sharedConfig(), 0.45, clock);
        SteadyTime capture = clock.now();
        clock.advance(0.3);   // 0.3 s in transport
        check("SHARED: a message received 0.3 s after its capture is accepted", !a.offer(stamped("s", 1, capture)));
        SensorObservation o = a.snapshot(clock.now());
        check("its acquisition time is the CAPTURE, not the receipt: age " + num(secondsBetween(o.acquired_at, clock.now())) + " s at receipt",
              o.acquired_at == capture && nearly(secondsBetween(o.acquired_at, clock.now()), 0.3) && o.validity == Validity::VALID);
        clock.advance(0.21);
        check("... it goes STALE 0.51 s after the capture, i.e. 0.21 s after receipt (older, never fresher)",
              a.snapshot(clock.now()).validity == Validity::STALE);
    }
    {
        ManualClock clock;
        clock.advance(100.0);
        PythonAdapterConfig c;
        c.assumed_max_transport_latency_s = 0.3;
        PythonPerceptionAdapter a(c, 0.45, clock);
        clock.advance(0.3);   // the true send-to-receive delay equals the bound; the sender stated age 0 at send
        a.offer(msg("s", 1));
        SensorObservation o = a.snapshot(clock.now());
        double conservative = secondsBetween(o.acquired_at, clock.now()) + o.time_uncertainty_s;
        check("RELATIVE with a 0.3 s transport bound: conservative age at receipt " + num(conservative) + " s >= the true 0.300 s",
              conservative >= 0.3 - 1e-9);
    }
    {
        ManualClock clock;
        clock.advance(100.0);
        PythonPerceptionAdapter a(PythonAdapterConfig{}, 0.45, clock);   // today's RELATIVE_AGE mode
        PerceptionMessage first = msg("s", 1);
        first.frame_id = 7;
        a.offer(first);
        clock.advance(0.3);
        PerceptionMessage copy = first;
        copy.sequence = 2;   // a re-sent copy: a new message (new receipt time), the same capture
        check("a re-sent copy (sequence 2, frame_id 7 again) is rejected DUPLICATE_FRAME", a.offer(copy) == RejectReason::DUPLICATE_FRAME);
        clock.advance(0.21);
        check("... so the source still goes STALE on the ORIGINAL schedule (0.51 s after the first receipt)",
              a.snapshot(clock.now()).validity == Validity::STALE);
        copy.sequence = 3;
        a.offer(copy);
        clock.advance(1.5);
        check("... and UNAVAILABLE at 2.01 s, re-sends notwithstanding (2 DUPLICATE_FRAME counted, 1 accepted)",
              a.snapshot(clock.now()).validity == Validity::UNAVAILABLE && rejected(a, RejectReason::DUPLICATE_FRAME) == 2
              && a.stats().accepted == 1);
    }
    {
        ManualClock clock;
        clock.advance(100.0);
        PythonPerceptionAdapter a(sharedConfig(), 0.45, clock);
        SteadyTime t0 = clock.now();
        clock.advance(0.2);
        SteadyTime t1 = clock.now();
        a.offer(stamped("A", 2, t1));
        check("an older capture after a newer one in the same session (higher sequence and frame) -> OUT_OF_ORDER",
              a.offer(stamped("A", 3, t0)) == RejectReason::OUT_OF_ORDER);
        check("... also from a NEW session: a new session_id is accepted only when its capture is not older -> OUT_OF_ORDER",
              a.offer(stamped("B", 1, t0)) == RejectReason::OUT_OF_ORDER);
        PerceptionMessage dup = stamped("A", 4, t1);
        dup.frame_id = 2;
        check("the rejected session-B message changed no session state: A's frame 2 is still the last one (DUPLICATE_FRAME)",
              a.offer(dup) == RejectReason::DUPLICATE_FRAME);
        check("the slot still holds the newest capture", a.snapshot(clock.now()).acquired_at == t1);
    }
    {
        ManualClock clock;
        clock.advance(100.0);
        PythonPerceptionAdapter a(sharedConfig(), 0.45, clock);
        SteadyTime base = clock.now();
        clock.advance(0.5);
        // Two senders interleave; B's messages arrive late. Captures (s after base): A 0.0, B 0.1, A 0.2, B 0.15, A 0.4, B 0.3.
        const std::vector<std::pair<std::string, double>> arrivals = {{"A", 0.0}, {"B", 0.1}, {"A", 0.2}, {"B", 0.15}, {"A", 0.4}, {"B", 0.3}};
        std::string held;
        bool neverBackwards = true;
        double last = -1.0;
        uint64_t seq = 0;
        for (const auto& [session, at] : arrivals) {
            a.offer(stamped(session, ++seq, plusSeconds(base, at)));
            double now = secondsBetween(base, a.snapshot(clock.now()).acquired_at);
            neverBackwards = neverBackwards && now >= last - 1e-12;
            last = now;
            held += (held.empty() ? "" : ", ") + num(now, 2);
        }
        check("interleaved sessions never move the slot backwards (held capture after each arrival: " + held + ")",
              neverBackwards && nearly(last, 0.4, 1e-9) && rejected(a, RejectReason::OUT_OF_ORDER) == 2);
    }
    {
        ManualClock clock;
        clock.advance(100.0);
        PythonPerceptionAdapter a(sharedConfig(), 0.45, clock);
        ScriptedSensor req("req");
        LocalPerception p(PerceptionConfig{}, {{&req, SourceRole::REQUIRED_FOR_SAFETY}, {&a, SourceRole::SUPPLEMENTARY}});
        req.set(clearObs());
        a.offer(withSummary(stamped("s", 1, clock.now(), 200.0), Sector::LEFT, SectorState::OCCUPIED, 3.0, 0.9));   // +-200 ms
        LocalPerceptionState s = p.update(clock.now());
        check("a LEFT hazard at 3.0 m captured just now with a +-0.2 s stamp: hazard " + num(s.sectors[index(Sector::LEFT)].hazard_m.value_or(-1))
              + " = 3.0 - 0.2 s x 1.0 m/s (the uncertainty widens the range uncertainty by uncertainty x speed)",
              s.sectors[index(Sector::LEFT)].hazard_m && nearly(*s.sectors[index(Sector::LEFT)].hazard_m, 2.8, 1e-9));
        check("... and the source's age is the conservative " + num(s.sources[1].age_s) + " s", nearly(s.sources[1].age_s, 0.2, 1e-9));
    }
}

void g03_independentAcquisitionCounting() {
    header("G3: N2 - release and reconverge counts advance only on new measurements of the AHEAD free-space evidence");
    auto leftOnly = [](uint64_t seq) { return withSummary(msg("py", seq), Sector::LEFT, SectorState::FREE_VERIFIED, 6.0, 0.9); };
    auto aheadFree = [](uint64_t seq) { return withSummary(msg("py", seq), Sector::AHEAD, SectorState::FREE_VERIFIED, 7.0, 0.9); };
    // A latched robot whose required sensor delivers ONE clear frame (still VALID for 0.5 s) and then holds it.
    auto latchedWithOneRequiredFrame = [](Bed& b) {
        b.goTo({10, 0});
        b.step();
        b.direct.set(obs3(occR(0.5), unknownR(), unknownR()));
        b.step();
        b.direct.set(frameAt(clearObs(), plusSeconds(b.clock.now(), b.cfg.control_period_s)), false);
    };
    {
        Bed b;
        latchedWithOneRequiredFrame(b);
        bool released = false;
        for (uint64_t i = 1; i <= 3; ++i) {
            b.python->offer(leftOnly(i));   // a NEW supplementary frame every tick, about LEFT only
            b.step();
            released = released || !b.core->safety().latched();
        }
        check("(a) one old, still VALID required frame verifies AHEAD; a supplementary source sends a NEW LEFT-only frame every tick:"
              " the release count does not advance (still latched after 3 ticks, required valid "
              + std::string(b.core->lastPerception().required_valid ? "yes" : "no") + ")",
              !released && b.core->lastPerception().required_valid);
    }
    {
        Bed b;
        b.goTo({10, 0});
        b.step();
        b.direct.set(obs3(occR(1.5), freeR(8.0), unknownR()));
        b.step(4);
        bool avoiding = b.nav() == NavState::LOCAL_AVOIDANCE;
        b.direct.set(frameAt(clearObs(), plusSeconds(b.clock.now(), b.cfg.control_period_s)), false);
        bool reconverged = false;
        for (uint64_t i = 1; i <= 3; ++i) {
            b.python->offer(leftOnly(i));
            b.step();
            reconverged = reconverged || b.nav() == NavState::TRACKING_WAYPOINT;
        }
        check("(a) ... and the reconverge count does not advance either (still LOCAL_AVOIDANCE after 3 ticks)",
              avoiding && !reconverged && b.nav() == NavState::LOCAL_AVOIDANCE);
    }
    {
        Bed b;
        latchedWithOneRequiredFrame(b);
        int releasedAt = 0;
        for (uint64_t i = 1; i <= 3 && releasedAt == 0; ++i) {
            b.python->offer(aheadFree(i));   // a NEW supplementary frame that verifies AHEAD itself
            b.step();
            if (!b.core->safety().latched()) releasedAt = static_cast<int>(i);
        }
        check("(b) a source that CONTRIBUTES AHEAD free space delivers new frames: they count - released at the 3rd tick (got "
              + std::to_string(releasedAt) + ")", releasedAt == 3);
    }
    {
        Bed b;
        b.goTo({10, 0});
        b.step();
        b.direct.set(obs3(occR(1.5), freeR(8.0), unknownR()));
        b.step(4);
        b.direct.set(frameAt(clearObs(), plusSeconds(b.clock.now(), b.cfg.control_period_s)), false);
        int backAt = 0;
        for (uint64_t i = 1; i <= 3 && backAt == 0; ++i) {
            b.python->offer(aheadFree(i));
            b.step();
            if (b.nav() == NavState::TRACKING_WAYPOINT) backAt = static_cast<int>(i);
        }
        check("(b) ... and reconverges at the 3rd tick (got " + std::to_string(backAt) + ")", backAt == 3);
    }
    {
        ManualClock clock;
        clock.advance(10.0);
        ScriptedSensor req("req");
        PythonPerceptionAdapter py(PythonAdapterConfig{}, 0.45, clock);
        LocalPerception p(PerceptionConfig{}, {{&req, SourceRole::REQUIRED_FOR_SAFETY}, {&py, SourceRole::SUPPLEMENTARY}});
        req.set(frameAt(clearObs(), clock.now()), false);
        p.update(clock.now());   // the required frame's first (new) delivery
        bool aheadNew = false;
        bool leftNew = false;
        for (uint64_t i = 1; i <= 3; ++i) {
            PerceptionMessage m = msg("py", i);
            m.obstacles.push_back({0.6, 3.0, 0.0, std::nullopt, 0.9});   // 3 m at +34 deg: lateral 1.69 m -> LEFT
            py.offer(m);
            clock.advance(0.1);
            LocalPerceptionState s = p.update(clock.now());
            aheadNew = aheadNew || s.sectors[index(Sector::AHEAD)].new_evidence;
            leftNew = leftNew || s.sectors[index(Sector::LEFT)].new_evidence;
        }
        check("(c) a source that reports only LEFT hazards (a detection list) sets new evidence in no sector: AHEAD "
              + std::string(aheadNew ? "new" : "not new") + ", LEFT " + (leftNew ? "new" : "not new"), !aheadNew && !leftNew);
    }
    {
        ManualClock clock;
        clock.advance(10.0);
        ScriptedSensor req("req");
        ScriptedSensor sup("sup");
        LocalPerception p(PerceptionConfig{}, {{&req, SourceRole::REQUIRED_FOR_SAFETY}, {&sup, SourceRole::SUPPLEMENTARY}});
        req.set(frameAt(clearObs(), clock.now()), false);
        sup.set(frameAt(clearObs(), clock.now()), false);
        bool both = p.update(clock.now()).sectors[index(Sector::AHEAD)].new_evidence;
        clock.advance(0.1);
        sup.set(frameAt(clearObs(), clock.now()), false);   // only the supplementary source has a new frame
        bool one = p.update(clock.now()).sectors[index(Sector::AHEAD)].new_evidence;
        clock.advance(0.1);
        bool none = p.update(clock.now()).sectors[index(Sector::AHEAD)].new_evidence;
        check("(d) two contributing sources: both new -> new, one new -> new (the combined evidence did change), none new -> not new",
              both && one && !none);
        Bed b;
        b.goTo({10, 0});
        b.step();
        b.direct.set(obs3(occR(1.5), freeR(8.0), unknownR()));
        b.step(4);
        int backAt = 0;
        for (uint64_t i = 1; i <= 4 && backAt == 0; ++i) {
            b.direct.set(clearObs());        // the required source: a new frame every tick
            b.python->offer(aheadFree(i));   // the supplementary source too
            b.step();
            if (b.nav() == NavState::TRACKING_WAYPOINT) backAt = static_cast<int>(i);
        }
        check("(d) ... and with two new contributing frames per tick the count advances ONCE per tick: reconverged at the 3rd tick (got "
              + std::to_string(backAt) + ")", backAt == 3);
    }
}

void g04_sharedClockStartupGuard() {
    header("G4: the startup guard for SHARED_CLOCK mode (checkRobotConfig) - the shared clock is verified, never assumed");
    RobotConfig c;
    check("default RELATIVE_AGE: no finding whatever the probe says", checkRobotConfig(c, std::nullopt).empty() && checkRobotConfig(c, 0.5).empty());
    c.python.time_mode = PerceptionTimeMode::SHARED_CLOCK;
    check("SHARED_CLOCK, domain set, steady_clock == CLOCK_MONOTONIC (probe 0): no finding", checkRobotConfig(c, 0.0).empty());
    std::vector<ConfigFinding> noProbe = checkRobotConfig(c, std::nullopt);
    check("SHARED_CLOCK where the probe cannot run (not Linux): ERROR", noProbe.size() == 1 && noProbe[0].error);
    std::vector<ConfigFinding> off = checkRobotConfig(c, 0.002);
    check("SHARED_CLOCK with steady_clock 2 ms away from CLOCK_MONOTONIC: ERROR naming both clocks",
          off.size() == 1 && off[0].error && off[0].message.find("CLOCK_MONOTONIC") != std::string::npos
          && off[0].message.find("steady_clock") != std::string::npos);
    check("SHARED_CLOCK with a 0.9 ms difference is within the 1 ms tolerance", checkRobotConfig(c, 0.0009).empty());
    c.python.shared_clock_domain.clear();
    std::vector<ConfigFinding> noDomain = checkRobotConfig(c, 0.0);
    check("SHARED_CLOCK with an empty domain: ERROR", noDomain.size() == 1 && noDomain[0].error);
    RobotConfig real;
    real.python.time_mode = PerceptionTimeMode::SHARED_CLOCK;
    std::optional<double> probe = steadyMinusMonotonicSeconds();
    check("this machine's probe: steady_clock - CLOCK_MONOTONIC = " + (probe ? fmt(*probe * 1000.0, 6) + " ms" : std::string("n/a"))
          + " -> SHARED_CLOCK passes the real startup check", probe && std::fabs(*probe) <= 0.001 && checkRobotConfig(real).empty());
}

void g05_concurrentOfferWithRejections() {
    header("G5: offer() from another thread through every new rejection path while snapshots run (TSAN; watchdog 60 s)");
    ManualClock clock;
    clock.advance(100.0);
    PythonPerceptionAdapter a(sharedConfig(), 0.45, clock);
    const int kRounds = 4000;   // 5 messages per round
    std::atomic<bool> done{false};
    auto producer = std::async(std::launch::async, [&] {
        uint64_t seq = 0;
        uint64_t frame = 0;
        for (int i = 0; i < kRounds; ++i) {
            PerceptionMessage fresh = stamped("s", ++seq, clock.now());   // a new capture
            fresh.frame_id = ++frame;
            a.offer(fresh);
            PerceptionMessage copy = fresh;                              // its re-sent copy
            copy.sequence = ++seq;
            a.offer(copy);
            PerceptionMessage late = stamped("s", ++seq, plusSeconds(clock.now(), -1.0));   // a capture 1 s old
            late.frame_id = ++frame;
            a.offer(late);
            PerceptionMessage foreign = stamped("s", ++seq, clock.now());   // another clock domain
            foreign.frame_id = ++frame;
            foreign.clock_domain = "python-time-time";
            a.offer(foreign);
            PerceptionMessage unstamped = stamped("s", ++seq, clock.now());   // no capture stamp
            unstamped.frame_id = ++frame;
            unstamped.capture_time_ns.reset();
            a.offer(unstamped);
        }
        done.store(true);
        return true;
    });
    auto consumer = std::async(std::launch::async, [&] {
        bool monotonic = true;
        SteadyTime last{};
        int snapshots = 0;
        while (!done.load()) {
            clock.advance(0.0005);
            SensorObservation o = a.snapshot(clock.now());
            if (o.validity != Validity::UNAVAILABLE) {
                monotonic = monotonic && o.acquired_at >= last;
                last = o.acquired_at;
            }
            ++snapshots;
        }
        return std::make_pair(monotonic, snapshots);
    });
    auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
    bool finished = producer.wait_until(deadline) == std::future_status::ready
                    && consumer.wait_until(deadline) == std::future_status::ready;
    check("watchdog: producer and consumer finished within 60 s", finished);
    if (!finished) {
        std::cout << "  (aborting: a thread is stuck)" << std::endl;
        std::exit(1);
    }
    producer.get();
    std::pair<bool, int> c = consumer.get();
    AdapterStats st = a.stats();
    check("every message accounted for: offered " + std::to_string(st.offered) + " = accepted " + std::to_string(st.accepted)
          + " + rejected " + std::to_string(st.rejectedTotal()), st.offered == 5u * kRounds && st.accepted + st.rejectedTotal() == st.offered);
    check("each new path rejected every time: DUPLICATE_FRAME, CLOCK_DOMAIN_MISMATCH, MISSING_TIMESTAMP " + std::to_string(kRounds)
          + " each; the late capture OUT_OF_ORDER " + std::to_string(rejected(a, RejectReason::OUT_OF_ORDER)) + " times (0 if the clock outran it)",
          rejected(a, RejectReason::DUPLICATE_FRAME) == static_cast<uint64_t>(kRounds)
          && rejected(a, RejectReason::CLOCK_DOMAIN_MISMATCH) == static_cast<uint64_t>(kRounds)
          && rejected(a, RejectReason::MISSING_TIMESTAMP) == static_cast<uint64_t>(kRounds)
          && st.accepted + rejected(a, RejectReason::OUT_OF_ORDER) == 2u * kRounds);
    check("the held capture time never moved backwards over " + std::to_string(c.second) + " concurrent snapshots", c.first);
}

int main() {
    s01_clearRoute();
    s02_obstacleAheadSlows();
    s03_04_criticalObstacleAndRelease();
    s05_javaStopWins();
    s06_resumeDoesNotClearLocalStop();
    s07_rerouteDuringAvoidance();
    s08_perceptionStaleOrLost();
    s09_directDangerWins();
    s10_noFreeDirection();
    s11_latestWins();
    s12_concurrency();
    s13_telemetry();
    e01_stoppingModelConservative();
    e02_nonPositiveSpeedGuard();
    e03_sessionReset();
    e04_ageFormula();
    e05_harnessToleranceAndRelationships();
    e06_simulatedSensorScript();
    e07_liveLikeLeg();
    e08_newWaypointWhileStopped();
    e09_emergencyAndStreamLoss();
    e10_fusionRules();
    e11_adapterValidation();
    e12_avoidanceDurationLimit();
    e13_batchedCommandsLikeOnePerTick();
    e14_unknownAheadDuringAvoidance();
    p01_stopCause();
    p02_distinctAcquisitions();
    p03_nearestIsHazardOnly();
    p04_activeCommandIdEcho();
    p05_ageAndStale();
    p06_startupChecks();
    p07_timestampAndHeading();
    p08_poseHistoryLookups();
    p09_poseHistoryRecordRules();
    p10_poseHistoryYaw();
    p11_poseHistoryInControlCore();
    p12_bodyYaw();
    p13_poseHistoryConfigChecks();
    p14_poseHistoryConcurrentReader();
    g01_clockMappers();
    g02_adapterTimeContract();
    g03_independentAcquisitionCounting();
    g04_sharedClockStartupGuard();
    g05_concurrentOfferWithRejections();

    std::cout << std::endl << "=== FINAL SUMMARY ===" << std::endl;
    std::cout << g_pass << " passed, " << g_fail << " failed" << std::endl;
    return g_fail == 0 ? 0 : 1;
}
