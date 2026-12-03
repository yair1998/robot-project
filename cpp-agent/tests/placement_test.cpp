// Tests of the BODY-frame perception work (task M1): the pure placement math and the uncertainty ledger, the robot-context
// plumbing, the adapter (BODY acceptance, placement, ledger flag, fallback, diagnostics), the behaviour through ControlCore
// and the startup check. Hermetic: no network, no sleeps, a ManualClock. Exit code 1 on any failure.
//
// Every expected number below is a LITERAL taken from an independent computation (python, math module only; the script is
// kept outside the repository, no python file lives in it). The python expression is in the comment next to the literal.
// Nothing here asks the production code for its own expected value.
//
// Decision applied everywhere (the person's override of the open question D17): for a PLACED observation
//   range_reduction = spatial_bound = u_s + u_pos + r_meas*u_yaw + delta*v_r + v_o*max(0, age_s).

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <functional>
#include <future>
#include <iostream>
#include <limits>
#include <set>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "core/clock.h"
#include "core/command_mailbox.h"
#include "core/control_core.h"
#include "core/geometry.h"
#include "core/local_perception.h"
#include "core/log.h"
#include "core/motion_backend.h"
#include "core/perception_message.h"
#include "core/placement.h"
#include "core/pose_history.h"
#include "core/python_perception_adapter.h"
#include "core/robot_config.h"
#include "core/robot_context.h"
#include "core/sensor_provider.h"
#include "core/source_coverage.h"
#include "core/telemetry_channel.h"

#ifndef VECTORS_FILE
#error "VECTORS_FILE must be defined by the build (path of tests/data/body_to_world_vectors.txt)"
#endif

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

std::string num(double v, int decimals = 6) { return fmt(v, decimals); }
bool nearly(double a, double b, double eps = 1e-9) { return std::fabs(a - b) <= eps; }   // eps 0 means exactly equal
bool sameAngle(double a, double b, double eps = 1e-9) { return std::fabs(std::remainder(a - b, 2.0 * kPi)) < eps; }

constexpr double kCorridor = 0.45;   // NavConfig robot_half_width_m 0.25 + clearance_margin_m 0.2 (the adapter's constructor argument)

std::string describe(const SectorDecision& d) {
    if (d.skipped) {
        return "SKIPPED";
    }
    return std::string(d.retained_behind ? "RETAINED " : "PLACED ") + toString(d.sector);
}

// ===============================================================================================================
// P1 - pure placement math and the ledger
// ===============================================================================================================

void m01_vectors() {
    header("m01: BODY -> world conformance vectors (tests/data/body_to_world_vectors.txt, tolerance 1e-9)");
    std::ifstream f(VECTORS_FILE);
    check("the vectors file opens", f.good());
    std::string line;
    int rows = 0;
    std::set<std::string> names;
    while (std::getline(f, line)) {
        if (!line.empty() && line.back() == '\r') {
            line.pop_back();
        }
        if (line.empty() || line[0] == '#') {
            continue;
        }
        std::istringstream in(line);
        std::string name;
        double px, py, psi, r, th, wx, wy;
        if (!(in >> name >> px >> py >> psi >> r >> th >> wx >> wy)) {
            check("a vector row parses: " + line, false);
            continue;
        }
        Point w = bodyToWorld({px, py}, psi, r, th);
        check("vector " + name + ": W = (" + num(wx, 12) + ", " + num(wy, 12) + "), got (" + num(w.x, 12) + ", " + num(w.y, 12) + ")",
              nearly(w.x, wx) && nearly(w.y, wy));
        ++rows;
        names.insert(name);
    }
    check("at least 12 rows: the 6 worked vectors of Appendix A and at least 6 more (" + std::to_string(rows) + " read)", rows >= 12);
    check("the six Appendix A rows are present",
          names.count("ahead_origin") && names.count("body_yaw_90_ahead") && names.count("body_yaw_90_left")
          && names.count("body_yaw_m90_left") && names.count("wrap_yaw_3") && names.count("zero_range"));
}

struct RefCase {
    const char* name;
    Point robot;
    Point world;
    double h;
    double range;     // expected, python: math.hypot
    double bearing;   // expected, python: normalize(math.atan2(dy, dx) - H) into (-pi, pi]
};

void m02_worldToReference() {
    header("m02: worldToReference - range, bearing relative to an arbitrary reference heading, wrap at +-pi");
    const RefCase cases[] = {
        {"3-4-5 triangle", {0, 0}, {3, 4}, 0.0, 5.0, 0.927295218001612},                      // math.atan2(4, 3)
        {"exactly behind: +pi, never -pi", {0, 0}, {-1, 0}, 0.0, 1.0, 3.141592653589793},      // normalize(math.pi) = +pi
        {"just inside -pi (y = -1e-12)", {0, 0}, {-1, -1e-12}, 0.0, 1.0, -3.141592653588793},
        {"offset robot, H = 3.0", {1, 2}, {1, 5}, 3.0, 3.0, -1.429203673205103},               // pi/2 - 3.0
        {"offset robot, H = -3.0 (wraps)", {1, 2}, {1, 5}, -3.0, 3.0, -1.712388980384690},     // pi/2 + 3.0 - 2*pi
        {"direction -3.0, H = 3.0 (wraps up)", {0, 0}, {std::cos(-3.0), std::sin(-3.0)}, 3.0, 1.0, 0.283185307179586},   // -6.0 + 2*pi
        {"direction 3.0, H = -3.0 (wraps down)", {0, 0}, {2.0 * std::cos(3.0), 2.0 * std::sin(3.0)}, -3.0, 2.0, -0.283185307179586},  // 6.0 - 2*pi
        {"coincident point: range 0, bearing 0, not -H", {4, -3}, {4, -3}, 2.0, 0.0, 0.0},
        {"range below 1e-9: bearing 0, not -H", {0, 0}, {5e-10, 0}, 2.0, 5e-10, 0.0},
        {"H = -pi: pi/2 + pi wraps to -pi/2", {0, 0}, {0, 2}, -kPi, 2.0, -1.570796326794897},  // 3*pi/2 - 2*pi
    };
    for (const RefCase& c : cases) {
        RangeBearing rb = worldToReference(c.world, c.robot, c.h);
        check(std::string(c.name) + ": range " + num(c.range, 9) + ", bearing " + num(c.bearing, 9) + " (got " + num(rb.range_m, 9)
              + ", " + num(rb.bearing_rad, 9) + ")",
              nearly(rb.range_m, c.range, 1e-9) && nearly(rb.bearing_rad, c.bearing, 1e-9));
    }
    int bad = 0;
    int n = 0;
    for (int d = -8; d <= 8; ++d) {
        for (int h = -9; h <= 9; ++h) {
            double dir = d * 0.37;
            double hh = h * 0.53;
            RangeBearing rb = worldToReference({std::cos(dir) * 2.0, std::sin(dir) * 2.0}, {0, 0}, hh);
            ++n;
            if (!(rb.bearing_rad > -kPi && rb.bearing_rad <= kPi) || !sameAngle(rb.bearing_rad, dir - hh) || !nearly(rb.range_m, 2.0)) {
                ++bad;
            }
        }
    }
    check("sweep of " + std::to_string(n) + " directions x reference headings: the bearing is always in (-pi, pi] and equals direction - H modulo 2*pi",
          bad == 0 && n > 200);
}

void m03_boundaries() {
    header("m03: boundaries with exactly representable numbers; rho = 0 is the legacy rule bit for bit");
    constexpr double kTiny = 9.313225746154785e-10;   // 2^-30
    const double halfPi = kPi / 2.0;

    SectorDecision a = classifySector(0.5, halfPi, 0.0, 0.5);
    check("legacy: |lateral| exactly the corridor (0.5 at bearing +pi/2, rho 0) -> AHEAD (" + describe(a) + ")", !a.skipped && a.sector == Sector::AHEAD);
    SectorDecision b = classifySector(1.0, halfPi, 0.5, 0.5);
    check("|lateral| - rho exactly the corridor (1.0 - 0.5 = 0.5) -> AHEAD (" + describe(b) + ")", !b.skipped && b.sector == Sector::AHEAD);
    SectorDecision b2 = classifySector(1.0, halfPi, 0.5 - kTiny, 0.5);
    check("rho smaller by 2^-30: |lateral| - rho just above the corridor -> LEFT (" + describe(b2) + ")", !b2.skipped && b2.sector == Sector::LEFT);
    SectorDecision b3 = classifySector(1.0, -halfPi, 0.5 - kTiny, 0.5);
    check("the same at bearing -pi/2 -> RIGHT (" + describe(b3) + ")", !b3.skipped && b3.sector == Sector::RIGHT);

    SectorDecision c = classifySector(2.0, halfPi, 0.0, kCorridor);
    check("bearing exactly +pi/2 (rho 0) is not behind: LEFT, not skipped (" + describe(c) + ")", !c.skipped && !c.retained_behind && c.sector == Sector::LEFT);
    SectorDecision c2 = classifySector(2.0, -halfPi, 0.0, kCorridor);
    check("bearing exactly -pi/2 (rho 0): RIGHT, not skipped (" + describe(c2) + ")", !c2.skipped && c2.sector == Sector::RIGHT);
    SectorDecision d = classifySector(2.0, std::nextafter(halfPi, 4.0), 0.0, kCorridor);
    check("one ulp above +pi/2 with rho 0 -> skipped (" + describe(d) + ")", d.skipped);
    SectorDecision d2 = classifySector(2.0, std::nextafter(-halfPi, -4.0), 0.0, kCorridor);
    check("one ulp beyond -pi/2 with rho 0 -> skipped (" + describe(d2) + ")", d2.skipped);

    SectorDecision e = classifySector(1.0, kPi, 1.0, kCorridor);   // forward = -1.0 exactly
    check("nominally behind, forward + rho exactly 0 (-1.0 + 1.0) -> RETAINED, AHEAD (" + describe(e) + ")",
          !e.skipped && e.retained_behind && e.sector == Sector::AHEAD && e.forward_m == -1.0);
    SectorDecision e2 = classifySector(1.0, kPi, 1.0 - kTiny, kCorridor);
    check("forward + rho just below 0 (rho smaller by 2^-30) -> skipped (" + describe(e2) + ")", e2.skipped);
    SectorDecision e3 = classifySector(1.0, kPi, 1.0 + kTiny, kCorridor);
    check("forward + rho just above 0 -> RETAINED (" + describe(e3) + ")", !e3.skipped && e3.retained_behind);

    SectorDecision f = classifySector(0.0, 2.5, 0.0, kCorridor);
    check("legacy: range 0 with |bearing| > pi/2 and rho 0 stays skipped (the retention clause is never evaluated) (" + describe(f) + ")", f.skipped);
    SectorDecision f2 = classifySector(0.0, 2.5, 0.1, kCorridor);
    check("with rho > 0 the same point is retained (its uncertainty region reaches forward) (" + describe(f2) + ")", !f2.skipped && f2.retained_behind);
    SectorDecision g = classifySector(2.0, 2.0, 0.0, kCorridor);
    check("legacy: bearing 2.0 rad (> pi/2), rho 0 -> skipped (" + describe(g) + ")", g.skipped);

    RangeBearing same = worldToReference({4, -3}, {4, -3}, 1.0);
    SectorDecision h = classifySector(same.range_m, same.bearing_rad, 0.0, kCorridor);
    check("range 0 -> AHEAD with bearing 0 (" + describe(h) + ", bearing " + num(same.bearing_rad) + ")",
          same.range_m == 0.0 && same.bearing_rad == 0.0 && !h.skipped && !h.retained_behind && h.sector == Sector::AHEAD);

    check("bearing +0.5 at 5 m (lateral 2.397) -> LEFT; -0.5 -> RIGHT",
          classifySector(5.0, 0.5, 0.0, kCorridor).sector == Sector::LEFT && classifySector(5.0, -0.5, 0.0, kCorridor).sector == Sector::RIGHT);

    // rho = 0 is the legacy ROBOT rule: compare with the original two-line rule over a grid, every sample.
    int n = 0, differ = 0;
    for (int ri = 0; ri <= 12; ++ri) {
        for (int bi = -40; bi <= 40; ++bi) {
            double range = ri * 0.25;
            double bearing = bi * 0.0785;   // spans a little beyond +-pi
            ++n;
            bool legacySkip = std::fabs(bearing) > kPi / 2.0;
            double lateral = range * std::sin(bearing);
            Sector legacySector = std::fabs(lateral) <= kCorridor ? Sector::AHEAD : (bearing > 0.0 ? Sector::LEFT : Sector::RIGHT);
            SectorDecision now = classifySector(range, bearing, 0.0, kCorridor);
            if (now.skipped != legacySkip || (!legacySkip && now.sector != legacySector) || now.retained_behind) {
                ++differ;
            }
        }
    }
    check("rho = 0 reproduces the legacy rule (skip beyond +-pi/2, |lateral| <= corridor -> AHEAD) on all " + std::to_string(n)
          + " grid samples, retention never occurs", differ == 0 && n > 1000);
}

Point rotate(Point p, double a) { return {std::cos(a) * p.x - std::sin(a) * p.y, std::sin(a) * p.x + std::cos(a) * p.y}; }

struct Scene {
    Point p_t;
    double psi;
    double r;
    double theta;
    Point p_now;
    double h;
    double rho;
};

void m04_invariance() {
    header("m04: invariance - a common rotation and translation of (P_T, psi, P_now, H) changes neither range, bearing nor sector");
    // python (oracle): the decision of each scene in its original frame is given in the comment.
    const Scene scenes[] = {
        {{0, 0}, 0.0, 5.0, 0.0, {0.4, 0}, 0.0, 0.6},                 // PLACED AHEAD: robot moved forward, range 4.6
        {{1, 2}, 1.2, 3.0, 0.7, {1.5, 2.4}, 1.5, 0.2},               // PLACED LEFT: bearing 0.6132, lateral 1.639
        {{-3, 4}, -2.0, 2.5, -0.9, {-2.5, 3.0}, -2.9, 0.11},         // PLACED RIGHT: bearing -0.3780, lateral -1.091
        {{0, 0}, 0.0, 2.0, 3.0, {0.5, 0.2}, 0.3, 2.5},               // RETAINED AHEAD: behind (bearing 2.8084) but rho 2.5 reaches forward
        {{0, 0}, 0.0, 2.0, 3.0, {0.5, 0.2}, 0.3, 0.26},              // SKIPPED: the same point with rho 0.26 (forward -2.345)
        {{5, -5}, 3.0, 1.0, 0.3, {4.0, -5.5}, 2.7, 0.1},             // PLACED AHEAD: body yaw near +pi, range 0.3425
    };
    const double angles[] = {0.7, -2.1, 3.0, 5.5};
    const Point shifts[] = {{3, -4}, {-100, 250}};
    int cases = 0, bad = 0;
    int ahead = 0, left = 0, right = 0, retained = 0, skipped = 0;
    for (const Scene& s : scenes) {
        Point w = bodyToWorld(s.p_t, s.psi, s.r, s.theta);
        RangeBearing base = worldToReference(w, s.p_now, s.h);
        SectorDecision baseDecision = classifySector(base.range_m, base.bearing_rad, s.rho, kCorridor);
        if (baseDecision.skipped) {
            ++skipped;
        } else if (baseDecision.retained_behind) {
            ++retained;
        } else if (baseDecision.sector == Sector::AHEAD) {
            ++ahead;
        } else if (baseDecision.sector == Sector::LEFT) {
            ++left;
        } else {
            ++right;
        }
        for (double a : angles) {
            for (const Point& t : shifts) {
                Point pt = rotate(s.p_t, a);
                pt = {pt.x + t.x, pt.y + t.y};
                Point pn = rotate(s.p_now, a);
                pn = {pn.x + t.x, pn.y + t.y};
                Point w2 = bodyToWorld(pt, s.psi + a, s.r, s.theta);
                RangeBearing moved = worldToReference(w2, pn, s.h + a);
                SectorDecision movedDecision = classifySector(moved.range_m, moved.bearing_rad, s.rho, kCorridor);
                ++cases;
                if (!nearly(moved.range_m, base.range_m, 1e-9) || !sameAngle(moved.bearing_rad, base.bearing_rad, 1e-9)
                    || movedDecision.skipped != baseDecision.skipped || movedDecision.retained_behind != baseDecision.retained_behind
                    || (!baseDecision.skipped && movedDecision.sector != baseDecision.sector)) {
                    ++bad;
                    std::cout << "    mismatch: scene r=" << s.r << " a=" << a << " base " << describe(baseDecision) << " moved "
                              << describe(movedDecision) << std::endl;
                }
            }
        }
    }
    check("the scenes are diverse: " + std::to_string(ahead) + " AHEAD, " + std::to_string(left) + " LEFT, " + std::to_string(right) + " RIGHT, "
          + std::to_string(retained) + " retained-behind, " + std::to_string(skipped) + " skipped", ahead == 2 && left == 1 && right == 1 && retained == 1 && skipped == 1);
    check("all " + std::to_string(cases) + " rotated/translated copies of 6 scenes give the same range, bearing, sector and skip/retain decision", bad == 0 && cases == 48);
}

struct Geometry {
    const char* name;
    double range;
    double bearing;
};

void m05_monotonicity() {
    header("m05: monotonicity - increasing any uncertainty never moves a hazard out of AHEAD, never skips a retained one, never raises the conservative range");
    const Geometry geometries[] = {
        {"ahead, centred", 3.0, 0.0},
        {"just outside the corridor (lateral 0.60)", 3.0, std::asin(0.2)},
        {"left (lateral 1.40)", 2.0, 0.78},
        {"right (lateral -1.6)", 2.5, -0.7},
        {"exactly +pi/2", 2.0, kPi / 2.0},
        {"behind by 0.2", 0.2, kPi},
        {"behind by 1.0, offset left", 1.0, 2.6},
        {"behind by 2.0, offset right", 2.0, -2.8},
        {"range 0, behind", 0.0, 2.5},
    };
    PlacementLedgerInputs base;
    base.u_s = 0.05;
    base.u_pos = 0.05;
    base.u_yaw = 0.03;
    base.r_meas = 2.0;
    base.delta_s = 0.05;
    base.v_r = 1.0;
    base.v_o = 0.5;
    base.age_s = 0.3;

    struct Param {
        const char* name;
        double PlacementLedgerInputs::*member;
        double step;
    };
    const Param params[] = {
        {"u_s", &PlacementLedgerInputs::u_s, 0.02},          {"u_pos", &PlacementLedgerInputs::u_pos, 0.02},
        {"u_yaw", &PlacementLedgerInputs::u_yaw, 0.01},      {"delta", &PlacementLedgerInputs::delta_s, 0.02},
        {"v_r", &PlacementLedgerInputs::v_r, 0.1},           {"v_o", &PlacementLedgerInputs::v_o, 0.1},
        {"age_s", &PlacementLedgerInputs::age_s, 0.1},
    };
    int comparisons = 0, violations = 0, leftToAhead = 0, skippedToRetained = 0;
    for (const Param& p : params) {
        int paramViolations = 0;
        for (const Geometry& g : geometries) {
            PlacementLedgerInputs in = base;
            in.*(p.member) = 0.0;
            PlacementLedger prevLedger = placementLedger(in);
            SectorDecision prev = classifySector(g.range, g.bearing, prevLedger.spatial_bound_m, kCorridor);
            for (int k = 1; k <= 60; ++k) {
                in.*(p.member) = k * p.step;
                PlacementLedger cur = placementLedger(in);
                SectorDecision now = classifySector(g.range, g.bearing, cur.spatial_bound_m, kCorridor);
                ++comparisons;
                bool bad = cur.spatial_bound_m < prevLedger.spatial_bound_m || cur.range_reduction_m < prevLedger.range_reduction_m
                           || (g.range - cur.range_reduction_m) > (g.range - prevLedger.range_reduction_m)
                           || (!prev.skipped && prev.sector == Sector::AHEAD && (now.skipped || now.sector != Sector::AHEAD))
                           || (!prev.skipped && now.skipped);
                if (bad) {
                    ++paramViolations;
                }
                if (!prev.skipped && !now.skipped && prev.sector == Sector::LEFT && now.sector == Sector::AHEAD) {
                    ++leftToAhead;
                }
                if (prev.skipped && !now.skipped) {
                    ++skippedToRetained;
                }
                prevLedger = cur;
                prev = now;
            }
        }
        violations += paramViolations;
        check(std::string("increasing ") + p.name + " from 0 in 60 steps over 9 geometries: no monotonicity violation (" + std::to_string(paramViolations) + " found)",
              paramViolations == 0);
    }
    check("the sweeps are not vacuous: " + std::to_string(comparisons) + " comparisons, " + std::to_string(leftToAhead)
          + " LEFT->AHEAD flips and " + std::to_string(skippedToRetained) + " skipped->retained flips occurred",
          comparisons == 7 * 9 * 60 && leftToAhead > 0 && skippedToRetained > 0 && violations == 0);

    // The same property on rho directly (a finer grid), including exactly-zero.
    int rhoBad = 0, rhoCases = 0;
    for (const Geometry& g : geometries) {
        SectorDecision prev = classifySector(g.range, g.bearing, 0.0, kCorridor);
        for (int k = 1; k <= 400; ++k) {
            SectorDecision now = classifySector(g.range, g.bearing, k * 0.005, kCorridor);
            ++rhoCases;
            if ((!prev.skipped && prev.sector == Sector::AHEAD && (now.skipped || now.sector != Sector::AHEAD)) || (!prev.skipped && now.skipped)) {
                ++rhoBad;
            }
            prev = now;
        }
    }
    check("rho swept from 0 to 2.0 in steps of 0.005 over 9 geometries (" + std::to_string(rhoCases) + " steps): AHEAD stays AHEAD, a retained hazard is never skipped",
          rhoBad == 0);

    // Unknown is the strictest: a negative term never lowers the bound, an unknown (NaN) term makes it infinite.
    PlacementLedgerInputs neg = base;
    neg.u_pos = -5.0;
    neg.delta_s = -1.0;
    neg.age_s = -3.0;
    PlacementLedgerInputs zero = base;
    zero.u_pos = 0.0;
    zero.delta_s = 0.0;
    zero.age_s = 0.0;
    check("negative u_pos, delta and age count as 0 (bound " + num(placementLedger(neg).spatial_bound_m, 9) + " equals " + num(placementLedger(zero).spatial_bound_m, 9) + ")",
          placementLedger(neg).spatial_bound_m == placementLedger(zero).spatial_bound_m);
    PlacementLedgerInputs nan = base;
    nan.v_o = std::numeric_limits<double>::quiet_NaN();
    PlacementLedger inf = placementLedger(nan);
    check("an unknown (NaN) obstacle speed bound makes both outputs infinite", std::isinf(inf.spatial_bound_m) && std::isinf(inf.range_reduction_m));
    SectorDecision ahead = classifySector(3.0, 0.9, inf.spatial_bound_m, kCorridor);
    SectorDecision behind = classifySector(1.0, kPi, inf.spatial_bound_m, kCorridor);
    check("with an infinite bound a hazard is AHEAD and a nominally-behind one is retained, never dropped (" + describe(ahead) + "; " + describe(behind) + ")",
          !ahead.skipped && ahead.sector == Sector::AHEAD && !behind.skipped && behind.retained_behind);
    PlacementLedgerInputs zeroTimesInf = base;
    zeroTimesInf.r_meas = 0.0;
    zeroTimesInf.u_yaw = std::numeric_limits<double>::infinity();
    check("0 * infinity (r_meas 0, u_yaw infinite) does not produce a NaN bound", std::isinf(placementLedger(zeroTimesInf).spatial_bound_m));
}

// ---------------------------------------------------------------------------------------------------------------
// m12a - the ledger as a pure function. Common inputs: u_pos 0.05, u_yaw 0.03, v_r 1.0 (the assumed bound), corridor half
// width 0.45. The tests use v_o = 0.5 (NOT the 1.0 default) so that v_r != v_o. With the person's override
// range_reduction == spatial_bound, so both outputs are checked against the same independent literal.
// ---------------------------------------------------------------------------------------------------------------
PlacementLedgerInputs ledgerInputs(double u_s, double r_meas, double delta, double age_s) {
    PlacementLedgerInputs in;
    in.u_s = u_s;
    in.u_pos = 0.05;
    in.u_yaw = 0.03;
    in.r_meas = r_meas;
    in.delta_s = delta;
    in.v_r = 1.0;
    in.v_o = 0.5;
    in.age_s = age_s;
    return in;
}

bool bothEqual(const PlacementLedger& l, double expected) {
    return nearly(l.range_reduction_m, expected, 1e-12) && nearly(l.spatial_bound_m, expected, 1e-12);
}

bool noneMatches(const PlacementLedger& l, const std::vector<double>& wrong) {
    for (double w : wrong) {
        if (nearly(l.range_reduction_m, w, 1e-6) || nearly(l.spatial_bound_m, w, 1e-6)) {
            return false;
        }
    }
    return true;
}

void m12a_ledgerValues() {
    header("m12a: the ledger, both outputs (range_reduction and spatial_bound), Appendix A rows U1-U4 recomputed with the override");

    // Row U1 (INPUT CHANGED from the spec, see the report: now - T 0.4 -> 0.3 s). W = (5, 0) from P_T = (0, 0), psi 0, r 5, theta 0;
    // the robot is now at (0.4, 0), H 0 -> range_now 4.6, AHEAD. u_s 0.1, delta 0.1, now - T = 0.3 s -> age_s 0.4.
    PlacementLedger u1 = placementLedger(ledgerInputs(0.1, 5.0, 0.1, 0.4));
    // python: 0.1 + 0.05 + 5.0*0.03 + 0.1*1.0 + 0.5*0.4 = 0.6
    check("U1: range_reduction = spatial_bound = 0.1 + 0.05 + 5.0*0.03 + 0.1*1.0 + 0.5*0.4 = 0.600 (got " + num(u1.range_reduction_m, 9) + " / " + num(u1.spatial_bound_m, 9) + ")",
          bothEqual(u1, 0.6));
    check("U1: the fused hazard would be range_now - reduction = 4.6 - 0.6 = 4.000", nearly(4.6 - u1.range_reduction_m, 4.0, 1e-12));
    // the wrong variants (python: each formula with ONE defect, same inputs): none of them equals the ledger
    //   V1 ego age counted twice 1.0 | V2 generic term only (+yaw) 0.7 | V2b generic term only (u_s+u_pos+age*v_r) 0.55 | V3 v_r for obstacle motion 0.8
    //   V4 delta*v_r missing 0.5 | V5 u_pos missing 0.55 | V6 yaw term missing (the pre-override formula) 0.45 | V7 yaw from the current range 0.588
    //   V8 u_s missing 0.5 | V9 obstacle motion missing 0.4 | V10 age without delta 0.55 | V11 delta*v_o instead of delta*v_r 0.55
    check("U1: none of the 12 wrong variants (double-counted ego age 1.0, generic term only 0.7 and 0.55, v_r for obstacle motion 0.8, "
          "missing delta term 0.5, u_pos 0.55, yaw 0.45, u_s 0.5, obstacle motion 0.4, yaw from the current range 0.588, age without delta 0.55, "
          "delta*v_o 0.55) matches either output",
          noneMatches(u1, {1.0, 0.7, 0.55, 0.8, 0.5, 0.55, 0.45, 0.588, 0.5, 0.4, 0.55, 0.55}));
    check("U1: with the spec's own inputs (now - T 0.4, age_s 0.5) the correct reduction 0.65 would equal the old 'generic term only' variant 0.65 exactly - "
          "which is why the input was changed",
          nearly(placementLedger(ledgerInputs(0.1, 5.0, 0.1, 0.5)).range_reduction_m, 0.65, 1e-12)
          && nearly(0.1 + 0.05 + 0.5 * 1.0, 0.65, 1e-12));

    // Row U2: ego-motion independence. The ledger has no position input at all; the geometry is the transform.
    PlacementLedger u2a = placementLedger(ledgerInputs(0.1, 5.0, 0.1, 0.4));
    PlacementLedger u2b = placementLedger(ledgerInputs(0.1, 5.0, 0.1, 0.4));
    check("U2: the same message gives the same ledger whether the robot moved or not (a ledger has no position input): 0.600 both times",
          bothEqual(u2a, 0.6) && bothEqual(u2b, 0.6));
    Point w = bodyToWorld({0, 0}, 0.0, 5.0, 0.0);
    const double xs[] = {0.0, 0.4, 2.0};
    const double rangesNow[] = {5.0, 4.6, 3.0};     // python: 5.0 - x
    const double hazards[] = {4.4, 4.0, 2.4};       // python: (5.0 - x) - 0.6
    for (int i = 0; i < 3; ++i) {
        RangeBearing rb = worldToReference(w, {xs[i], 0.0}, 0.0);
        SectorDecision d = classifySector(rb.range_m, rb.bearing_rad, u2a.spatial_bound_m, kCorridor);
        check("U2: robot at x = " + num(xs[i], 1) + ": range_now " + num(rangesNow[i], 1) + ", AHEAD, hazard = range_now - 0.6 = " + num(hazards[i], 1)
              + "; the margin is " + num(0.6, 1) + " at every position (got range " + num(rb.range_m, 9) + ", " + describe(d) + ")",
              nearly(rb.range_m, rangesNow[i]) && !d.skipped && d.sector == Sector::AHEAD && nearly(rb.range_m - u2a.range_reduction_m, hazards[i], 1e-12));
    }
    // The yaw term uses r_meas: from the current range it would differ by displacement * u_yaw (0.012 at 0.4 m, 0.060 at 2.0 m).
    check("U2: a yaw term taken from the CURRENT range instead of r_meas would differ from 0.600 by 0.012 (robot at 0.4) and 0.060 (robot at 2.0)",
          nearly(0.1 + 0.05 + 4.6 * 0.03 + 0.1 * 1.0 + 0.5 * 0.4, 0.588, 1e-12) && nearly(0.1 + 0.05 + 3.0 * 0.03 + 0.1 * 1.0 + 0.5 * 0.4, 0.54, 1e-12)
          && !nearly(0.588, u2a.spatial_bound_m, 1e-6) && !nearly(0.54, u2a.spatial_bound_m, 1e-6));

    // Row U3: delta flips LEFT -> AHEAD through the spatial bound. P_T = P_now = (0, 0), psi 0, H 0, r 2.0, theta 0.33,
    // u_s 0, now == T (age_s = delta), v_o 0.5. W = (1.892084687057, 0.648086056790), lateral 0.648086056790;
    // AHEAD iff spatial_bound >= 0.198086056790 (python: 0.648086056790 - 0.45).
    Point w3 = bodyToWorld({0, 0}, 0.0, 2.0, 0.33);
    RangeBearing rb3 = worldToReference(w3, {0, 0}, 0.0);
    check("U3: W = (1.892084687057, 0.648086056790), range 2.0, lateral 0.648086056790",
          nearly(w3.x, 1.892084687057, 1e-11) && nearly(w3.y, 0.648086056790, 1e-11) && nearly(rb3.range_m, 2.0, 1e-12));
    PlacementLedger u3a = placementLedger(ledgerInputs(0.0, 2.0, 0.0, 0.0));
    SectorDecision d3a = classifySector(rb3.range_m, rb3.bearing_rad, u3a.spatial_bound_m, kCorridor);
    // python: 0.05 + 2.0*0.03 = 0.11 ; margin 0.648086 - 0.11 = 0.538086 > 0.45
    check("U3: delta 0: spatial_bound 0.05 + 2.0*0.03 = 0.110, margin 0.538 > 0.45 -> LEFT (got " + num(u3a.spatial_bound_m, 9) + ", " + describe(d3a) + ")",
          bothEqual(u3a, 0.11) && !d3a.skipped && d3a.sector == Sector::LEFT);
    PlacementLedger u3b = placementLedger(ledgerInputs(0.0, 2.0, 0.07, 0.07));
    SectorDecision d3b = classifySector(rb3.range_m, rb3.bearing_rad, u3b.spatial_bound_m, kCorridor);
    // python: 0.05 + 0.06 + 0.07*1.0 + 0.5*0.07 = 0.215 ; margin 0.648086 - 0.215 = 0.433086 <= 0.45
    check("U3: delta 0.07: spatial_bound 0.05 + 0.06 + 0.07*1.0 + 0.5*0.07 = 0.215, margin 0.433 <= 0.45 -> AHEAD (got " + num(u3b.spatial_bound_m, 9) + ", " + describe(d3b) + ")",
          bothEqual(u3b, 0.215) && !d3b.skipped && d3b.sector == Sector::AHEAD);
    // Each single missing term leaves it LEFT at delta 0.07 (python: delta*v_r missing 0.145, obstacle motion missing 0.18, yaw missing 0.155, u_pos missing 0.165):
    // this is the delta that DISCRIMINATES the terms; at the spec's 0.2 every variant would still say AHEAD.
    const double missing[] = {0.145, 0.18, 0.155, 0.165};
    const char* missingNames[] = {"delta*v_r", "obstacle motion", "yaw", "u_pos"};
    for (int i = 0; i < 4; ++i) {
        SectorDecision d = classifySector(rb3.range_m, rb3.bearing_rad, missing[i], kCorridor);
        check(std::string("U3: delta 0.07 without the ") + missingNames[i] + " term (bound " + num(missing[i], 3) + ") would say LEFT, not AHEAD (" + describe(d) + ")",
              !d.skipped && d.sector == Sector::LEFT);
    }
    PlacementLedger u3c = placementLedger(ledgerInputs(0.0, 2.0, 0.2, 0.2));
    SectorDecision d3c = classifySector(rb3.range_m, rb3.bearing_rad, u3c.spatial_bound_m, kCorridor);
    // python: 0.05 + 0.06 + 0.2*1.0 + 0.5*0.2 = 0.41 ; margin 0.238086
    check("U3: delta 0.2 (the spec's value): 0.05 + 0.06 + 0.2 + 0.1 = 0.410, margin 0.238 -> AHEAD (got " + num(u3c.spatial_bound_m, 9) + ", " + describe(d3c) + "); "
          "the revision-2 value 0.31 is retired",
          bothEqual(u3c, 0.41) && !d3c.skipped && d3c.sector == Sector::AHEAD && !nearly(u3c.spatial_bound_m, 0.31, 1e-6));

    // Row U4: obstacle motion grows with age in BOTH outputs. range_now 3.0 (robot unmoved), r 3.0, u_s 0.1, delta 0.
    // python: 0.1 + 0.05 + 3.0*0.03 + 0.5*age
    const double ages[] = {0.0, 0.4, 1.2};
    const double reductions[] = {0.24, 0.44, 0.84};
    const double hazardsU4[] = {2.76, 2.56, 2.16};   // python: 3.0 - reduction
    PlacementLedger u4Base = placementLedger(ledgerInputs(0.1, 3.0, 0.0, 0.0));
    for (int i = 0; i < 3; ++i) {
        PlacementLedger u4 = placementLedger(ledgerInputs(0.1, 3.0, 0.0, ages[i]));
        check("U4: now - T = " + num(ages[i], 1) + ": both outputs " + num(reductions[i], 2) + ", hazard 3.0 - " + num(reductions[i], 2) + " = " + num(hazardsU4[i], 2)
              + "; growth over age 0 is exactly v_o*age = " + num(0.5 * ages[i], 2) + " (got " + num(u4.range_reduction_m, 9) + " / " + num(u4.spatial_bound_m, 9) + ")",
              bothEqual(u4, reductions[i]) && nearly(3.0 - u4.range_reduction_m, hazardsU4[i], 1e-12)
              && nearly(u4.range_reduction_m - u4Base.range_reduction_m, 0.5 * ages[i], 1e-12)
              && nearly(u4.spatial_bound_m - u4Base.spatial_bound_m, 0.5 * ages[i], 1e-12));
    }
    check("U4: the old statement 'the spatial bound is 0.14 in all three, age does not enter it' is retired: the bounds differ across ages",
          !nearly(placementLedger(ledgerInputs(0.1, 3.0, 0.0, 0.4)).spatial_bound_m, 0.14, 1e-6)
          && !nearly(placementLedger(ledgerInputs(0.1, 3.0, 0.0, 1.2)).spatial_bound_m, placementLedger(ledgerInputs(0.1, 3.0, 0.0, 0.0)).spatial_bound_m, 1e-6));

    // Identities.
    PlacementLedger zeros = placementLedger(PlacementLedgerInputs{});
    check("with every uncertainty 0 both outputs are exactly 0: the classification is the legacy rule", zeros.range_reduction_m == 0.0 && zeros.spatial_bound_m == 0.0);
    bool identical = true;
    for (int i = 0; i < 50; ++i) {
        PlacementLedgerInputs in = ledgerInputs(0.013 * i, 0.31 * i, 0.007 * i, 0.09 * i - 0.5);
        PlacementLedger l = placementLedger(in);
        identical = identical && l.range_reduction_m == l.spatial_bound_m;
    }
    check("the person's override: range_reduction == spatial_bound for 50 different inputs (including a negative age)", identical);

    // Rows R1, R2, L: the classification inputs from the geometry.
    Point r1 = bodyToWorld({0, 0}, kPi / 2.0, 2.0, -0.1);
    RangeBearing r1b = worldToReference(r1, {0, 0}, 0.0);
    SectorDecision r1d = classifySector(r1b.range_m, r1b.bearing_rad, placementLedger(ledgerInputs(0.0, 2.0, 0.0, 0.0)).spatial_bound_m, kCorridor);
    check("R1: body yaw pi/2, theta -0.1: W = (0.199666833294, 1.990008330556), range 2.0, bearing 1.470796326795 (inside +-pi/2), lateral 1.990008330556 -> LEFT (got "
          + describe(r1d) + ", bearing " + num(r1b.bearing_rad, 9) + ")",
          nearly(r1.x, 0.199666833294, 1e-11) && nearly(r1.y, 1.990008330556, 1e-11) && nearly(r1b.range_m, 2.0, 1e-12)
          && nearly(r1b.bearing_rad, 1.470796326795, 1e-9) && nearly(r1d.lateral_m, 1.990008330556, 1e-9) && !r1d.skipped && r1d.sector == Sector::LEFT);
    Point r2 = bodyToWorld({0, 0}, kPi / 2.0, 2.0, -0.3);
    RangeBearing r2b = worldToReference(r2, {0, 0}, 0.0);
    SectorDecision r2d = classifySector(r2b.range_m, r2b.bearing_rad, placementLedger(ledgerInputs(0.0, 2.0, 0.0, 0.0)).spatial_bound_m, kCorridor);
    check("R2: theta -0.3: W = (0.591040413323, 1.910672978251), bearing 1.270796326795, lateral 1.910672978251 -> LEFT (got " + describe(r2d) + ")",
          nearly(r2.x, 0.591040413323, 1e-11) && nearly(r2.y, 1.910672978251, 1e-11) && nearly(r2b.bearing_rad, 1.270796326795, 1e-9)
          && nearly(r2d.lateral_m, 1.910672978251, 1e-9) && !r2d.skipped && r2d.sector == Sector::LEFT);
    Point rl = bodyToWorld({0, 0}, 0.0, 2.0, 0.35);
    RangeBearing rlb = worldToReference(rl, {0, 0}, 0.0);
    double rhoDefault = placementLedger(ledgerInputs(0.0, 2.0, 0.0, 0.0)).spatial_bound_m;   // python: 0.05 + 2.0*0.03 = 0.11
    SectorDecision rld = classifySector(rlb.range_m, rlb.bearing_rad, rhoDefault, kCorridor);
    check("L: theta 0.35: W = (1.878745425695, 0.685795614911); with the default u_yaw spatial_bound 0.11, margin 0.576 > 0.45 -> LEFT (got " + describe(rld) + ")",
          nearly(rl.x, 1.878745425695, 1e-11) && nearly(rl.y, 0.685795614911, 1e-11) && nearly(rhoDefault, 0.11, 1e-12) && !rld.skipped && rld.sector == Sector::LEFT);
    PlacementLedgerInputs wide = ledgerInputs(0.0, 2.0, 0.0, 0.0);
    wide.u_yaw = 0.1;
    double rhoWide = placementLedger(wide).spatial_bound_m;   // python: 0.05 + 2.0*0.1 = 0.25
    SectorDecision rwd = classifySector(rlb.range_m, rlb.bearing_rad, rhoWide, kCorridor);
    check("L: with u_yaw = 0.1 the bound is 0.25, margin 0.436 <= 0.45 -> AHEAD (the conservative corridor test at work) (got " + describe(rwd) + ")",
          nearly(rhoWide, 0.25, 1e-12) && !rwd.skipped && rwd.sector == Sector::AHEAD);

    // Rows T, B, B2 (geometry + the ledger's bound).
    Point wt = bodyToWorld({0, 0}, 0.0, 5.0, 0.0);
    RangeBearing rt = worldToReference(wt, {0.4, 0}, 0.0);
    check("T: W = (5, 0), robot now at (0.4, 0), H 0 -> range 4.6, bearing 0, AHEAD (the range shrank by exactly the displacement)",
          nearly(rt.range_m, 4.6, 1e-12) && rt.bearing_rad == 0.0 && classifySector(rt.range_m, rt.bearing_rad, 0.6, kCorridor).sector == Sector::AHEAD);
    Point wb = bodyToWorld({0, 0}, 0.0, 2.0, 0.0);
    RangeBearing rbp = worldToReference(wb, {3.0, 0}, 0.0);
    SectorDecision passedLegacy = classifySector(rbp.range_m, rbp.bearing_rad, 0.0, kCorridor);
    SectorDecision passedSmall = classifySector(rbp.range_m, rbp.bearing_rad, 0.11, kCorridor);
    SectorDecision passedWide = classifySector(rbp.range_m, rbp.bearing_rad, 1.2, kCorridor);
    check("B: W = (2, 0), robot now at (3, 0): range 1.0, bearing pi, forward -1.0 -> skipped when the bound is below 1.0 (0 and 0.11), retained at 1.2 ("
          + describe(passedLegacy) + "; " + describe(passedSmall) + "; " + describe(passedWide) + ")",
          nearly(rbp.range_m, 1.0, 1e-12) && nearly(std::fabs(rbp.bearing_rad), kPi, 1e-12) && passedLegacy.skipped && passedSmall.skipped
          && !passedWide.skipped && passedWide.retained_behind);
    RangeBearing rb2 = worldToReference(wb, {2.2, 0}, 0.0);
    SectorDecision b2Legacy = classifySector(rb2.range_m, rb2.bearing_rad, 0.0, kCorridor);
    double b2Small = placementLedger(ledgerInputs(0.0, 2.0, 0.0, 0.0)).spatial_bound_m;    // python: 0.05 + 0.06 = 0.11 < 0.2
    double b2Large = placementLedger(ledgerInputs(0.15, 2.0, 0.0, 0.0)).spatial_bound_m;   // python: 0.15 + 0.05 + 0.06 = 0.26 >= 0.2
    SectorDecision b2Skip = classifySector(rb2.range_m, rb2.bearing_rad, b2Small, kCorridor);
    SectorDecision b2Keep = classifySector(rb2.range_m, rb2.bearing_rad, b2Large, kCorridor);
    check("B2: W = (2, 0), robot now at (2.2, 0): range 0.2, bearing pi, forward -0.2: every uncertainty 0 -> skipped (legacy); bound 0.11 < 0.2 -> skipped; "
          "bound 0.26 >= 0.2 -> RETAINED and AHEAD (lateral 0) (" + describe(b2Legacy) + "; " + describe(b2Skip) + "; " + describe(b2Keep) + ")",
          nearly(rb2.range_m, 0.2, 1e-9) && nearly(b2Small, 0.11, 1e-12) && nearly(b2Large, 0.26, 1e-12) && b2Legacy.skipped && b2Skip.skipped
          && !b2Keep.skipped && b2Keep.retained_behind && b2Keep.sector == Sector::AHEAD);
}

// ===============================================================================================================
// P2 - robot context plumbing (no behaviour change)
// ===============================================================================================================

// A source that is clear to `range` metres with confidence 0.9 in every sector, stamped with the snapshot time.
SensorObservation clearObservation(SteadyTime now, double range = 8.0, double confidence = 0.9) {
    SensorObservation o;
    o.validity = Validity::VALID;
    o.confidence = confidence;
    o.acquired_at = now;
    for (SectorReading& s : o.sectors) {
        s.state = SectorState::FREE_VERIFIED;
        s.free_range_m = range;
        s.range_uncertainty_m = 0.0;
        s.confidence = confidence;
    }
    return o;
}

// Does NOT override setRobotContext: the default no-op must leave it unaffected.
class PlainSensor final : public ISensorProvider {
public:
    explicit PlainSensor(std::string id) : id_(std::move(id)) {}
    const std::string& id() const override { return id_; }
    SensorObservation snapshot(SteadyTime now) override {
        snapshots.push_back(now);
        SensorObservation o = clearObservation(now);
        o.source_id = id_;
        return o;
    }
    std::vector<SteadyTime> snapshots;

private:
    std::string id_;
};

struct SeenContext {
    RobotContext context;
    PoseLookup lookup;   // history->poseAt(context.now), taken INSIDE setRobotContext (thread-safe read of the core's history)
};

class RecordingSensor final : public ISensorProvider {
public:
    explicit RecordingSensor(std::string id) : id_(std::move(id)) {}
    const std::string& id() const override { return id_; }
    void setRobotContext(const RobotContext& c) override {
        SeenContext s;
        s.context = c;
        if (c.history != nullptr) {
            s.lookup = c.history->poseAt(c.now);
        }
        seen.push_back(s);
        events += 'C';
    }
    SensorObservation snapshot(SteadyTime now) override {
        snapshots.push_back(now);
        events += 'S';
        SensorObservation o = clearObservation(now);
        o.source_id = id_;
        return o;
    }
    std::vector<SeenContext> seen;
    std::vector<SteadyTime> snapshots;
    std::string events;   // 'C' per pushed context, 'S' per snapshot, in call order

private:
    std::string id_;
};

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

void m06_robotContext() {
    header("m06: ControlCore pushes exactly one RobotContext per tick, right before the update, carrying that tick's values");
    RobotConfig cfg;
    cfg.motion.body_yaw_rad = 0.3;
    cfg.perception.age_compensation_speed_mps = 1.7;   // not the default 1.0: a copy of the wrong field cannot pass
    ManualClock clock;
    clock.advance(100.0);
    SimulatedMotionBackend motion(cfg.motion);
    CommandMailbox mailbox;
    TelemetryChannel telemetry;
    RecordingSensor recording("recording");
    PlainSensor plain("plain");
    LocalPerception perception(cfg.perception, {{&recording, SourceRole::REQUIRED_FOR_SAFETY}, {&plain, SourceRole::SUPPLEMENTARY}});
    ControlCore core(cfg, clock, motion, mailbox, perception, nullptr, telemetry, [](const std::string&) {});

    std::vector<SteadyTime> tickTimes;
    std::vector<Point> positionBefore;
    std::vector<bool> targetActive;
    std::vector<Point> targetOfTick;
    auto tick = [&](bool hasTarget, Point target) {
        clock.advance(cfg.control_period_s);
        tickTimes.push_back(clock.now());
        positionBefore.push_back(motion.pose().position);   // the pose before the step: what navigation uses this tick
        targetActive.push_back(hasTarget);
        targetOfTick.push_back(target);
        core.tick();
    };

    tick(false, {});
    tick(false, {});                                                   // 2 ticks without a target
    mailbox.post(JavaCommand{JavaCommandType::REROUTE, 1, 1.0, Point{10.0, 5.0}});
    for (int i = 0; i < 4; ++i) {
        tick(true, {10.0, 5.0});                                       // 4 ticks towards (10, 5)
    }
    Point here = motion.pose().position;
    Point closeBy{here.x + 0.1, here.y};                                  // 0.1 m ahead: reached within one step
    mailbox.post(JavaCommand{JavaCommandType::REROUTE, 2, 1.0, closeBy});
    tick(true, closeBy);
    tick(false, {});
    tick(false, {});                                                   // the target is gone again after the arrival
    const size_t n = tickTimes.size();

    std::string expectedEvents;
    for (size_t i = 0; i < n; ++i) {
        expectedEvents += "CS";
    }
    check("every tick delivers exactly one context, immediately before the snapshot of the same tick: events " + recording.events
          + " (" + std::to_string(recording.seen.size()) + " contexts, " + std::to_string(recording.snapshots.size()) + " snapshots)",
          n == 9 && recording.events == expectedEvents && recording.seen.size() == n && recording.snapshots.size() == n);
    if (recording.seen.size() != n || recording.snapshots.size() != n) {
        check("the remaining m06 checks need exactly one context per tick: not met, so they are not evaluated", false);
        return;   // never index past a wrong count: a missing context must fail the test, not crash it
    }

    bool nowOk = true, positionOk = true, yawOk = true, boundOk = true, historyOk = true, lookupOk = true, distinct = true;
    for (size_t k = 0; k < n; ++k) {
        const SeenContext& s = recording.seen[k];
        nowOk = nowOk && s.context.now == tickTimes[k] && s.context.now == recording.snapshots[k];
        positionOk = positionOk && s.context.position.x == positionBefore[k].x && s.context.position.y == positionBefore[k].y;
        yawOk = yawOk && s.context.body_yaw_rad && *s.context.body_yaw_rad == 0.3;
        boundOk = boundOk && s.context.robot_speed_bound_mps == 1.7;
        historyOk = historyOk && s.context.history == &core.poseHistory();
        // inside the push the core's history already holds the pose of this tick: the seed on the first tick, the previous tick's
        // post-step sample (stamped one control period ahead of ITS tick = this tick's time) afterwards
        lookupOk = lookupOk && s.lookup.status == PoseLookupStatus::OK_EXACT && s.lookup.pose.position.x == positionBefore[k].x
                   && s.lookup.pose.position.y == positionBefore[k].y && s.lookup.pose.body_yaw_rad && *s.lookup.pose.body_yaw_rad == 0.3;
        if (k > 0) {
            distinct = distinct && s.context.now > recording.seen[k - 1].context.now;
        }
    }
    check("context.now equals the tick time and the `now` of the snapshot of the same tick, on all 9 ticks", nowOk);
    check("context.position equals the pose BEFORE the step (what navigation uses), exactly, on all 9 ticks", positionOk);
    check("context.body_yaw_rad equals the backend's body yaw (0.3 rad) on all 9 ticks", yawOk);
    check("context.robot_speed_bound_mps equals perception.age_compensation_speed_mps (1.7, a non-default value) on all 9 ticks", boundOk);
    check("context.history is the core's own pose history, on all 9 ticks", historyOk);
    check("the pushed history answers poseAt(context.now) inside the push: OK_EXACT, the position of this tick and the yaw 0.3 (history leads the clock by one period)", lookupOk);
    check("the contexts of consecutive ticks have strictly increasing `now` (a context never describes another tick)", distinct);

    bool headingOk = true;
    std::string seenHeadings;
    for (size_t k = 0; k < n; ++k) {
        const std::optional<double>& h = recording.seen[k].context.reference_heading_rad;
        if (targetActive[k]) {
            // expected: the bearing from the pose before the step to the active waypoint, from std::atan2 (not from the code under test)
            double expected = std::atan2(targetOfTick[k].y - positionBefore[k].y, targetOfTick[k].x - positionBefore[k].x);
            headingOk = headingOk && h && nearly(*h, expected, 1e-12);
            seenHeadings += " " + (h ? num(*h, 4) : std::string("none"));
        } else {
            headingOk = headingOk && !h;
            seenHeadings += " -";
        }
    }
    check("reference_heading_rad is the bearing to the active waypoint while there is a target and nullopt without one (ticks:" + seenHeadings + ")", headingOk);
    check("the arrival really removed the target: the last two ticks carry no heading, the tick that reached it did",
          recording.seen[6].context.reference_heading_rad && !recording.seen[7].context.reference_heading_rad && !recording.seen[8].context.reference_heading_rad
          && !recording.seen[0].context.reference_heading_rad && !recording.seen[1].context.reference_heading_rad);

    check("a provider that does not override setRobotContext is unaffected: its 9 snapshots carry the same `now` as the recording provider's",
          plain.snapshots.size() == n && plain.snapshots == recording.snapshots);

    // No behaviour change: the same run around a provider that ignores the context gives the identical trajectory.
    {
        RobotConfig c2 = cfg;
        ManualClock clock2;
        clock2.advance(100.0);
        SimulatedMotionBackend motion2(c2.motion);
        CommandMailbox mailbox2;
        TelemetryChannel telemetry2;
        PlainSensor required("plain-required");
        PlainSensor supplementary("plain");
        LocalPerception perception2(c2.perception, {{&required, SourceRole::REQUIRED_FOR_SAFETY}, {&supplementary, SourceRole::SUPPLEMENTARY}});
        ControlCore core2(c2, clock2, motion2, mailbox2, perception2, nullptr, telemetry2, [](const std::string&) {});
        std::vector<Point> trace2;
        auto tick2 = [&]() {
            clock2.advance(c2.control_period_s);
            core2.tick();
            trace2.push_back(motion2.pose().position);
        };
        tick2();
        tick2();
        mailbox2.post(JavaCommand{JavaCommandType::REROUTE, 1, 1.0, Point{10.0, 5.0}});
        for (int i = 0; i < 4; ++i) {
            tick2();
        }
        mailbox2.post(JavaCommand{JavaCommandType::REROUTE, 2, 1.0, closeBy});
        tick2();
        tick2();
        tick2();
        bool same = trace2.size() == n;
        for (size_t k = 0; k + 1 < n && same; ++k) {
            same = trace2[k].x == positionBefore[k + 1].x && trace2[k].y == positionBefore[k + 1].y;   // positionBefore[k+1] = position after tick k
        }
        check("the trajectory of 9 ticks is bit-identical with a provider that ignores the context (the push changes no behaviour)", same);
    }

    // A backend that does not know its orientation: the context says so (nullopt), it never invents a yaw.
    {
        RobotConfig c3;
        ManualClock clock3;
        NoYawBackend motion3(c3.motion);
        CommandMailbox mailbox3;
        TelemetryChannel telemetry3;
        RecordingSensor rec3("recording");
        LocalPerception perception3(c3.perception, {{&rec3, SourceRole::REQUIRED_FOR_SAFETY}});
        ControlCore core3(c3, clock3, motion3, mailbox3, perception3, nullptr, telemetry3, [](const std::string&) {});
        clock3.advance(c3.control_period_s);
        core3.tick();
        clock3.advance(c3.control_period_s);
        core3.tick();
        check("a backend without orientation: body_yaw_rad is nullopt in the context, and the history sample has no yaw either",
              rec3.seen.size() == 2 && !rec3.seen[0].context.body_yaw_rad && !rec3.seen[1].context.body_yaw_rad
              && rec3.seen[1].lookup.status == PoseLookupStatus::OK_EXACT && !rec3.seen[1].lookup.pose.body_yaw_rad);
    }
}

// ===============================================================================================================
// P3 - the adapter: BODY acceptance, placement, the ledger flag, the fallback, diagnostics
// ===============================================================================================================

const char* const kSharedDomain = "linux-clock-monotonic";

int64_t nsOf(SteadyTime t) { return std::chrono::duration_cast<std::chrono::nanoseconds>(t.time_since_epoch()).count(); }
SteadyTime tMs(int64_t ms) { return SteadyTime{} + std::chrono::milliseconds(ms); }   // exact, unlike plusSeconds(99.7)

PerceivedObstacle ob(double bearing, double range, double uncertainty = 0.0, double confidence = 0.8) {
    PerceivedObstacle o;
    o.bearing_rad = bearing;
    o.range_m = range;
    o.range_uncertainty_m = uncertainty;
    o.confidence = confidence;
    return o;
}

// Every BODY test builds the adapter with body_frame_enabled = true unless it tests the switch. SHARED_CLOCK: the capture stamp is
// exact, so T and delta are exact. v_o defaults to 0.5 (NOT the 1.0 default) so that v_r (1.0) != v_o: a defect that merges or
// double-counts the two speed bounds cannot hide.
PythonAdapterConfig bodyConfig(double v_o = 0.5, bool enabled = true) {
    PythonAdapterConfig c;
    c.time_mode = PerceptionTimeMode::SHARED_CLOCK;
    c.body_frame_enabled = enabled;
    c.obstacle_speed_bound_mps = v_o;
    return c;
}

bool sameOpt(const std::optional<double>& a, const std::optional<double>& b, double eps = 1e-12) {
    return a.has_value() == b.has_value() && (!a || nearly(*a, *b, eps));
}

bool sameReading(const SectorReading& a, const SectorReading& b, double eps = 1e-12) {
    return a.state == b.state && sameOpt(a.hazard_range_m, b.hazard_range_m, eps) && sameOpt(a.free_range_m, b.free_range_m, eps)
           && sameOpt(a.range_uncertainty_m, b.range_uncertainty_m, eps) && sameOpt(a.confidence, b.confidence, eps);
}

bool sameSectors(const SensorObservation& a, const SensorObservation& b, double eps = 1e-12) {
    for (int i = 0; i < kSectorCount; ++i) {
        if (!sameReading(a.sectors[i], b.sectors[i], eps)) {
            return false;
        }
    }
    return true;
}

bool sameObstacle(const ObstaclePlacement& a, const ObstaclePlacement& b, double eps = 1e-12) {
    return nearly(a.world.x, b.world.x, eps) && nearly(a.world.y, b.world.y, eps) && nearly(a.range_m, b.range_m, eps)
           && nearly(a.bearing_rad, b.bearing_rad, eps) && a.sector == b.sector && a.skipped_behind == b.skipped_behind
           && a.retained_behind == b.retained_behind && nearly(a.range_reduction_m, b.range_reduction_m, eps)
           && nearly(a.spatial_bound_m, b.spatial_bound_m, eps);
}

bool sameDiagnostics(const PlacementDiagnostics& a, const PlacementDiagnostics& b, double eps = 1e-12) {
    if (a.mode != b.mode || a.obstacles.size() != b.obstacles.size() || (a.mode == PlacementMode::FALLBACK && a.reason != b.reason)) {
        return false;
    }
    for (size_t i = 0; i < a.obstacles.size(); ++i) {
        if (!sameObstacle(a.obstacles[i], b.obstacles[i], eps)) {
            return false;
        }
    }
    return true;
}

bool hazardOnly(const SensorObservation& o) {
    for (const SectorReading& s : o.sectors) {
        if (s.state == SectorState::FREE_VERIFIED || s.free_range_m) {
            return false;
        }
    }
    return true;
}

struct AdapterBed {
    PythonAdapterConfig cfg;
    ManualClock clock;
    PoseHistory history;
    std::vector<std::string> logs;
    PlainSensor direct{"direct"};   // the required source: clear to 8 m, confidence 0.9, stamped with every snapshot time
    std::unique_ptr<PythonPerceptionAdapter> adapter;
    std::unique_ptr<LocalPerception> perception;
    uint64_t seq = 0;

    explicit AdapterBed(PythonAdapterConfig c = bodyConfig(), bool withSink = false) : cfg(std::move(c)), history(PoseHistoryConfig{}) {
        clock.advance(100.0);   // the robot clock reads 100.0 s
        LogSink sink;
        if (withSink) {
            sink = [this](const std::string& line) { logs.push_back(line); };
        }
        adapter = std::make_unique<PythonPerceptionAdapter>(cfg, kCorridor, clock, sink);
        perception = std::make_unique<LocalPerception>(
                PerceptionConfig{}, std::vector<PerceptionSource>{{&direct, SourceRole::REQUIRED_FOR_SAFETY},
                                                                    {adapter.get(), SourceRole::SUPPLEMENTARY}});
    }

    SteadyTime now() const { return clock.now(); }
    void advance(double seconds) { clock.advance(seconds); }
    void sample(int64_t ms, double x, double y, std::optional<double> yaw = 0.0) { history.record(PoseSample{tMs(ms), {x, y}, yaw}); }
    // The standard hand-fed history: the robot at x = -0.1 / 0 / 0.1 at 99.6 / 99.7 / 99.8 s, body yaw 0.
    void standardHistory() {
        sample(99600, -0.1, 0.0);
        sample(99700, 0.0, 0.0);
        sample(99800, 0.1, 0.0);
    }
    RobotContext context(Point position, std::optional<double> reference, std::optional<double> yaw = 0.0, double v_r = 1.0) const {
        RobotContext c;
        c.now = clock.now();
        c.position = position;
        c.body_yaw_rad = yaw;
        c.reference_heading_rad = reference;
        c.robot_speed_bound_mps = v_r;
        c.history = &history;
        return c;
    }
    // A BODY message captured at `capture`, with the sender's capture uncertainty; the next sequence and frame id.
    PerceptionMessage body(SteadyTime capture, double uncertaintyMs, std::vector<PerceivedObstacle> obstacles) const {
        PerceptionMessage m;
        m.schema_version = 1;
        m.robot_id = "robot-1";
        m.session_id = "s";
        m.sequence = seq + 1;
        m.frame_id = seq + 1;
        m.source_id = "py-body";
        m.frame = "BODY";
        m.clock_domain = kSharedDomain;
        m.capture_time_ns = nsOf(capture);
        m.capture_uncertainty_ms = uncertaintyMs;
        m.obstacles = std::move(obstacles);
        return m;
    }
    bool accept(const PerceptionMessage& m) {
        if (adapter->offer(m)) {
            return false;
        }
        seq = m.sequence;
        return true;
    }
    SensorObservation observe(const RobotContext& c) {
        adapter->setRobotContext(c);
        return adapter->snapshot(clock.now());
    }
    LocalPerceptionState fuse(const RobotContext& c) {
        perception->setRobotContext(c);
        return perception->update(clock.now());
    }
};

uint64_t fallbackCount(const AdapterStats& s, PlacementFallback r) { return s.fallback_snapshots[static_cast<size_t>(r)]; }
uint64_t fallbackTotal(const AdapterStats& s) {
    uint64_t n = 0;
    for (uint64_t c : s.fallback_snapshots) {
        n += c;
    }
    return n;
}
uint64_t rejectedCount(const AdapterStats& s, RejectReason r) { return s.rejected[static_cast<size_t>(r)]; }

void m07_validation() {
    header("m07: BODY validation - opt-in, hazard-only, bounded size, ROBOT unchanged, a rejection changes nothing");
    const SteadyTime cap = tMs(99950);   // captured 50 ms before the clock's 100.0 s

    check("defaults: BODY off, at most 64 obstacles, u_pos 0.05 m, u_yaw 0.03 rad, v_o 1.0 m/s (uncalibrated placeholders)",
          !PythonAdapterConfig{}.body_frame_enabled && PythonAdapterConfig{}.max_obstacles_per_message == 64
          && PythonAdapterConfig{}.placement_position_uncertainty_m == 0.05 && PythonAdapterConfig{}.placement_yaw_uncertainty_rad == 0.03
          && PythonAdapterConfig{}.obstacle_speed_bound_mps == 1.0 && PythonAdapterConfig{}.time_mode == PerceptionTimeMode::RELATIVE_AGE);
    {
        AdapterBed b;
        check("a BODY message is accepted when BODY is enabled", b.accept(b.body(cap, 20.0, {ob(0.0, 2.0)})) && b.adapter->stats().accepted == 1);

        PerceptionMessage withSummary = b.body(cap, 20.0, {ob(0.0, 2.0)});
        withSummary.sector_summary.emplace();
        std::optional<RejectReason> r = b.adapter->offer(withSummary);
        check("BODY + sector_summary -> BODY_WITH_SECTOR_SUMMARY (a BODY message is hazard-only)", r && *r == RejectReason::BODY_WITH_SECTOR_SUMMARY);
        check("a rejected message changes nothing: the same sequence and frame id are accepted next, the slot was not touched",
              b.accept(b.body(cap, 20.0, {ob(0.0, 2.0)})) && b.adapter->stats().accepted == 2
              && rejectedCount(b.adapter->stats(), RejectReason::BODY_WITH_SECTOR_SUMMARY) == 1);

        std::vector<PerceivedObstacle> many(65, ob(0.0, 2.0));
        std::vector<PerceivedObstacle> limit(64, ob(0.0, 2.0));
        r = b.adapter->offer(b.body(cap, 20.0, many));
        check("65 BODY obstacles (> 64) -> TOO_MANY_OBSTACLES", r && *r == RejectReason::TOO_MANY_OBSTACLES);
        check("exactly 64 BODY obstacles are accepted", b.accept(b.body(cap, 20.0, limit)));
        PerceptionMessage robotMany = b.body(cap, 20.0, many);
        robotMany.frame = "ROBOT";
        check("a ROBOT message with the same 65 obstacles is unaffected (the cap is BODY only)", !b.adapter->offer(robotMany));

        std::vector<PerceivedObstacle> nanFirst(65, ob(0.0, 2.0));
        nanFirst[0].range_m = std::numeric_limits<double>::quiet_NaN();
        PerceptionMessage nanBig = b.body(cap, 20.0, nanFirst);
        nanBig.sequence += 10;   // keep it ahead of the ROBOT message accepted above
        nanBig.frame_id += 10;
        r = b.adapter->offer(nanBig);
        check("the size check comes before any per-obstacle work: 65 obstacles with a NaN first are TOO_MANY_OBSTACLES, not NON_FINITE_VALUE",
              r && *r == RejectReason::TOO_MANY_OBSTACLES);
        PerceptionMessage nanSmall = b.body(cap, 20.0, {ob(0.0, std::numeric_limits<double>::quiet_NaN())});
        nanSmall.sequence += 10;
        nanSmall.frame_id += 10;
        r = b.adapter->offer(nanSmall);
        check("(control) the same NaN in a small message is NON_FINITE_VALUE", r && *r == RejectReason::NON_FINITE_VALUE);

        PerceptionMessage map = b.body(cap, 20.0, {ob(0.0, 2.0)});
        map.sequence += 10;
        map.frame_id += 10;
        map.frame = "MAP";
        r = b.adapter->offer(map);
        check("frame \"MAP\" is still UNSUPPORTED_FRAME with BODY enabled", r && *r == RejectReason::UNSUPPORTED_FRAME);
    }
    {
        // The existing checks apply to BODY exactly as to ROBOT.
        struct Case {
            const char* name;
            RejectReason expected;
            std::function<void(PerceptionMessage&)> mutate;
        };
        const double nan = std::numeric_limits<double>::quiet_NaN();
        const std::vector<Case> cases = {
            {"unknown schema version", RejectReason::UNKNOWN_SCHEMA_VERSION, [](PerceptionMessage& m) { m.schema_version = 2; }},
            {"wrong robot id", RejectReason::WRONG_ROBOT_ID, [](PerceptionMessage& m) { m.robot_id = "robot-2"; }},
            {"NaN range", RejectReason::NON_FINITE_VALUE, [nan](PerceptionMessage& m) { m.obstacles[0].range_m = nan; }},
            {"infinite bearing", RejectReason::NON_FINITE_VALUE, [](PerceptionMessage& m) { m.obstacles[0].bearing_rad = std::numeric_limits<double>::infinity(); }},
            {"negative range", RejectReason::NEGATIVE_VALUE, [](PerceptionMessage& m) { m.obstacles[0].range_m = -1.0; }},
            {"negative width", RejectReason::NEGATIVE_VALUE, [](PerceptionMessage& m) { m.obstacles[0].width_m = -0.1; }},
            {"negative capture uncertainty", RejectReason::NEGATIVE_VALUE, [](PerceptionMessage& m) { m.capture_uncertainty_ms = -1.0; }},
            {"confidence 1.5", RejectReason::CONFIDENCE_OUT_OF_RANGE, [](PerceptionMessage& m) { m.obstacles[0].confidence = 1.5; }},
            {"the sequence of the last accepted one", RejectReason::OUT_OF_ORDER, [](PerceptionMessage& m) { m.sequence = 1; m.frame_id = 5; }},
            {"the frame id of the last accepted one", RejectReason::DUPLICATE_FRAME, [](PerceptionMessage& m) { m.frame_id = 1; }},
            {"no capture stamp", RejectReason::MISSING_TIMESTAMP, [](PerceptionMessage& m) { m.capture_time_ns.reset(); }},
            {"another clock domain", RejectReason::CLOCK_DOMAIN_MISMATCH, [](PerceptionMessage& m) { m.clock_domain = "python-time-time"; }},
            {"a capture one second in the future", RejectReason::TIMESTAMP_IN_FUTURE, [](PerceptionMessage& m) { m.capture_time_ns = nsOf(tMs(101000)); }},
        };
        AdapterBed b;
        b.accept(b.body(cap, 20.0, {ob(0.0, 2.0)}));   // sequence 1 / frame 1 is the last accepted
        bool all = true;
        std::string names;
        for (const Case& c : cases) {
            PerceptionMessage m = b.body(cap, 20.0, {ob(0.0, 2.0)});
            c.mutate(m);
            std::optional<RejectReason> r = b.adapter->offer(m);
            bool ok = r && *r == c.expected;
            all = all && ok;
            if (!ok) {
                names += std::string(" [") + c.name + " -> " + (r ? toString(*r) : "ACCEPTED") + "]";
            }
        }
        check("the existing checks apply to BODY: 13 malformed messages each rejected with exactly its reason" + names, all);
        check("none of the 13 rejections changed the slot or the tracking: the next sequence is accepted",
              b.accept(b.body(cap, 20.0, {ob(0.0, 2.0)})) && b.adapter->stats().accepted == 2);
    }
    {
        // width_m is accepted and ignored.
        AdapterBed with;
        AdapterBed without;
        PerceptionMessage a = with.body(tMs(99700), 100.0, {ob(0.0, 5.0, 0.1)});
        a.obstacles[0].width_m = 3.0;
        PerceptionMessage c = without.body(tMs(99700), 100.0, {ob(0.0, 5.0, 0.1)});
        with.standardHistory();
        without.standardHistory();
        bool accepted = with.accept(a) && without.accept(c);
        SensorObservation oa = with.observe(with.context({0.4, 0.0}, 0.0));
        SensorObservation oc = without.observe(without.context({0.4, 0.0}, 0.0));
        check("width_m is accepted and ignored: the placement and the sector readings are identical with and without a width",
              accepted && sameDiagnostics(with.adapter->lastPlacement(), without.adapter->lastPlacement()) && sameSectors(oa, oc)
              && with.adapter->lastPlacement().mode == PlacementMode::PLACED);
    }
    {
        // BODY is opt-in: with the default (disabled) it is UNSUPPORTED_FRAME exactly as before, and nothing else is affected.
        AdapterBed b(bodyConfig(0.5, false));
        PerceptionMessage m = b.body(cap, 20.0, {ob(0.0, 2.0)});
        std::optional<RejectReason> r = b.adapter->offer(m);
        check("body_frame_enabled = false (the default): a BODY message is UNSUPPORTED_FRAME", r && *r == RejectReason::UNSUPPORTED_FRAME);
        PerceptionMessage withSummary = b.body(cap, 20.0, {ob(0.0, 2.0)});
        withSummary.sector_summary.emplace();
        r = b.adapter->offer(withSummary);
        check("... also a BODY message with a summary (the frame check comes first: not BODY_WITH_SECTOR_SUMMARY)", r && *r == RejectReason::UNSUPPORTED_FRAME);
        AdapterStats st = b.adapter->stats();
        check("... it changes nothing: offered 2, accepted 0, no BODY counter moved", st.offered == 2 && st.accepted == 0 && st.rejectedTotal() == 2
              && rejectedCount(st, RejectReason::BODY_WITH_SECTOR_SUMMARY) == 0 && rejectedCount(st, RejectReason::TOO_MANY_OBSTACLES) == 0);
        std::vector<PerceivedObstacle> many(65, ob(0.0, 2.0));
        PerceptionMessage robot = b.body(cap, 20.0, many);
        robot.frame = "ROBOT";
        check("... and ROBOT is unaffected: a ROBOT message (even with 65 obstacles) is accepted", b.accept(robot));
        SensorObservation o = b.observe(b.context({0.0, 0.0}, 0.0));
        check("... and it gives the legacy hazard (the BODY switch changed nothing for ROBOT): AHEAD OCCUPIED at 2.0 m",
              o.sectors[index(Sector::AHEAD)].state == SectorState::OCCUPIED && *o.sectors[index(Sector::AHEAD)].hazard_range_m == 2.0
              && !o.time_terms_included && b.adapter->lastPlacement().mode == PlacementMode::NONE);
    }
}

void m08_modeIndependence() {
    header("m08: SHARED_CLOCK and RELATIVE_AGE give identical placement for an equal mapped capture time");
    // SHARED: a stamp at 99.7 s. RELATIVE: received at 100.0 s with an age at send of 300 ms -> the same centre 99.7 s, the same
    // half-width 0.1 s (no transport bound).
    AdapterBed shared(bodyConfig());
    PythonAdapterConfig relCfg;
    relCfg.body_frame_enabled = true;
    relCfg.obstacle_speed_bound_mps = 0.5;
    relCfg.time_mode = PerceptionTimeMode::RELATIVE_AGE;
    AdapterBed relative(relCfg);
    shared.standardHistory();
    relative.standardHistory();
    const std::vector<PerceivedObstacle> obstacles = {ob(0.0, 5.0, 0.1), ob(0.9, 2.0, 0.0), ob(3.0, 1.0, 0.0), ob(-0.7, 2.5, 0.05)};
    PerceptionMessage ms = shared.body(tMs(99700), 100.0, obstacles);
    PerceptionMessage mr = relative.body(tMs(99700), 100.0, obstacles);
    mr.clock_domain.clear();
    mr.capture_time_ns.reset();
    mr.sender_age_at_send_ms = 300.0;
    bool accepted = shared.accept(ms) && relative.accept(mr);
    SensorObservation os = shared.observe(shared.context({0.4, 0.0}, 0.0));
    SensorObservation orl = relative.observe(relative.context({0.4, 0.0}, 0.0));
    check("both messages are accepted and map to the same acquisition time (99.7 s) and half-width (0.1 s)",
          accepted && os.acquired_at == tMs(99700) && orl.acquired_at == tMs(99700) && nearly(os.time_uncertainty_s, 0.1) && nearly(orl.time_uncertainty_s, 0.1));
    check("the placement diagnostics are identical in both time modes (4 obstacles: world point, range, bearing, sector, reduction, bound)",
          shared.adapter->lastPlacement().mode == PlacementMode::PLACED && sameDiagnostics(shared.adapter->lastPlacement(), relative.adapter->lastPlacement()));
    check("the sector readings and the validity are identical in both time modes", sameSectors(os, orl) && os.validity == orl.validity);
}

// ---- m09 - the fallback matrix: every unplaceable case keeps the veto, conservatively and counted ----------------------
//
// One BODY obstacle {bearing 0.0, range 3.0, u_s 0.1, confidence 0.8} captured 0.4 s before the clock (T = 99.6 s). With
// delta = 0 (age_s 0.4), v_r = 1.0 and v_o = 0.5 (python oracle, rows F1/F2):
//   stored = u_s + v_o*age = 0.1 + 0.2 = 0.3        generic = age*v_r = 0.4        fused hazard_m = 3.0 - 0.3 - 0.4 = 2.3
//   ROBOT control (legacy, lumped, no v_o): 3.0 - 0.1 - 0.4*1.0 = 2.5
// With delta = 0.1 (age_s 0.5):  stored 0.35, generic 0.5, hazard 2.15; ROBOT control 2.4 (3.0 - 0.1 - 0.5).
struct FallbackScenario {
    std::function<void(AdapterBed&)> feed;                                  // the hand-fed history
    std::function<std::optional<RobotContext>(AdapterBed&)> context;        // nullopt = no context is ever pushed
};

void feedGoodHistory(AdapterBed& b) {   // two samples around T = 99.6 s with a yaw
    b.sample(99500, -0.1, 0.0);
    b.sample(99700, 0.1, 0.0);
}
std::optional<RobotContext> goodContext(AdapterBed& b) { return b.context({0.4, 0.0}, 0.0); }

void fallbackCase(const std::string& name, PlacementFallback expected, const FallbackScenario& s, double uncertaintyMs, double expectStored,
                  double expectHazard, double robotControlHazard) {
    // Observation level: the adapter's own output.
    {
        AdapterBed b;
        s.feed(b);
        bool accepted = b.accept(b.body(tMs(99600), uncertaintyMs, {ob(0.0, 3.0, 0.1)}));
        std::optional<RobotContext> c = s.context(b);
        if (c) {
            b.adapter->setRobotContext(*c);
        }
        SensorObservation o = b.adapter->snapshot(b.now());
        PlacementDiagnostics d = b.adapter->lastPlacement();
        AdapterStats st = b.adapter->stats();
        bool allThree = true;
        for (const SectorReading& r : o.sectors) {
            allThree = allThree && r.state == SectorState::OCCUPIED && r.hazard_range_m && nearly(*r.hazard_range_m, 3.0)
                       && r.range_uncertainty_m && nearly(*r.range_uncertainty_m, expectStored, 1e-9) && !r.free_range_m;
        }
        check(name + ": FALLBACK " + toString(expected) + ", all three sectors OCCUPIED at 3.0 m with uncertainty " + num(expectStored, 2)
              + " (u_s + v_o*age), never FREE, time_terms_included false",
              accepted && d.mode == PlacementMode::FALLBACK && d.reason == expected && d.obstacles.size() == 1 && allThree && !o.time_terms_included
              && o.validity != Validity::UNAVAILABLE);
        check(name + ": counters - fallback_snapshots[" + toString(expected) + "] 1, fallback_obstacles 1, nothing placed, one snapshot",
              fallbackCount(st, expected) == 1 && fallbackTotal(st) == 1 && st.fallback_obstacles == 1 && st.placed_snapshots == 0
              && st.placed_obstacles == 0 && st.behind_skipped == 0 && st.behind_retained == 0 && st.snapshots == 1);
        check(name + ": the diagnostics carry the sender's range 3.0 and the reduction " + num(expectStored, 2) + " and no skip/retain flag",
              d.obstacles.size() == 1 && nearly(d.obstacles[0].range_m, 3.0) && nearly(d.obstacles[0].range_reduction_m, expectStored, 1e-9)
              && !d.obstacles[0].skipped_behind && !d.obstacles[0].retained_behind);
    }
    // Fused through LocalPerception::update: robot motion (v_r) and obstacle motion (v_o) each once.
    {
        AdapterBed b;
        s.feed(b);
        b.accept(b.body(tMs(99600), uncertaintyMs, {ob(0.0, 3.0, 0.1)}));
        std::optional<RobotContext> c = s.context(b);
        if (c) {
            b.perception->setRobotContext(*c);
        }
        LocalPerceptionState f = b.perception->update(b.now());
        bool ok = f.required_valid;
        std::string got;
        for (int i = 0; i < kSectorCount; ++i) {
            ok = ok && f.sectors[i].state == SectorState::OCCUPIED && f.sectors[i].hazard_m && nearly(*f.sectors[i].hazard_m, expectHazard, 1e-8);
            got += " " + (f.sectors[i].hazard_m ? num(*f.sectors[i].hazard_m, 6) : std::string("-"));
        }
        check(name + ": fused hazard_m = 3.0 - 0.1 - (1.0 + 0.5) * age = " + num(expectHazard, 2) + " in AHEAD, LEFT and RIGHT (got" + got + ")", ok);
    }
    // The same inputs on the ROBOT frame keep the legacy lumped term: no v_o.
    {
        AdapterBed b;
        s.feed(b);
        PerceptionMessage m = b.body(tMs(99600), uncertaintyMs, {ob(0.0, 3.0, 0.1)});
        m.frame = "ROBOT";
        b.accept(m);
        std::optional<RobotContext> c = s.context(b);
        if (c) {
            b.perception->setRobotContext(*c);
        }
        LocalPerceptionState f = b.perception->update(b.now());
        const FusedSector& ahead = f.sectors[index(Sector::AHEAD)];
        check(name + ": ROBOT control with the same inputs keeps the legacy 3.0 - 0.1 - age*v_r = " + num(robotControlHazard, 2) + " in AHEAD only (no v_o) (got "
              + (ahead.hazard_m ? num(*ahead.hazard_m, 6) : std::string("-")) + ")",
              ahead.state == SectorState::OCCUPIED && ahead.hazard_m && nearly(*ahead.hazard_m, robotControlHazard, 1e-8)
              && f.sectors[index(Sector::LEFT)].state != SectorState::OCCUPIED && f.sectors[index(Sector::RIGHT)].state != SectorState::OCCUPIED);
    }
}

void m09_fallbackMatrix() {
    header("m09: fallback matrix - every unplaceable case keeps the veto at the expected ranges; robot and obstacle motion each once");
    const FallbackScenario noContext{feedGoodHistory, [](AdapterBed&) -> std::optional<RobotContext> { return std::nullopt; }};
    const FallbackScenario staleContext{feedGoodHistory, [](AdapterBed& b) -> std::optional<RobotContext> {
        RobotContext c = b.context({0.4, 0.0}, 0.0);
        c.now = plusSeconds(b.now(), -0.2);   // the context of the PREVIOUS tick: never used
        return c;
    }};
    const FallbackScenario noHistory{feedGoodHistory, [](AdapterBed& b) -> std::optional<RobotContext> {
        RobotContext c = b.context({0.4, 0.0}, 0.0);
        c.history = nullptr;
        return c;
    }};
    const FallbackScenario noReference{feedGoodHistory, [](AdapterBed& b) -> std::optional<RobotContext> { return b.context({0.4, 0.0}, std::nullopt, std::nullopt); }};
    const FallbackScenario empty{[](AdapterBed&) {}, goodContext};
    const FallbackScenario tooOld{[](AdapterBed& b) { b.sample(99700, 0.1, 0.0); b.sample(99900, 0.3, 0.0); }, goodContext};
    const FallbackScenario tooNew{[](AdapterBed& b) { b.sample(99300, -0.3, 0.0); b.sample(99500, -0.1, 0.0); }, goodContext};
    const FallbackScenario gap{[](AdapterBed& b) { b.sample(99200, -0.4, 0.0); b.sample(99900, 0.3, 0.0); }, goodContext};
    const FallbackScenario noYaw{[](AdapterBed& b) { b.sample(99500, -0.1, 0.0, std::nullopt); b.sample(99700, 0.1, 0.0, std::nullopt); }, goodContext};

    // F1: delta 0 (age 0.4): stored 0.3, fused 2.3, ROBOT control 2.5.
    fallbackCase("NO_CONTEXT (none pushed)", PlacementFallback::NO_CONTEXT, noContext, 0.0, 0.3, 2.3, 2.5);
    fallbackCase("NO_CONTEXT (a stale context, ctx.now != now)", PlacementFallback::NO_CONTEXT, staleContext, 0.0, 0.3, 2.3, 2.5);
    fallbackCase("NO_HISTORY", PlacementFallback::NO_HISTORY, noHistory, 0.0, 0.3, 2.3, 2.5);
    fallbackCase("NO_REFERENCE", PlacementFallback::NO_REFERENCE, noReference, 0.0, 0.3, 2.3, 2.5);
    fallbackCase("EMPTY", PlacementFallback::EMPTY, empty, 0.0, 0.3, 2.3, 2.5);
    fallbackCase("TOO_OLD", PlacementFallback::TOO_OLD, tooOld, 0.0, 0.3, 2.3, 2.5);
    fallbackCase("TOO_NEW", PlacementFallback::TOO_NEW, tooNew, 0.0, 0.3, 2.3, 2.5);
    fallbackCase("GAP_TOO_LARGE", PlacementFallback::GAP_TOO_LARGE, gap, 0.0, 0.3, 2.3, 2.5);
    fallbackCase("NO_YAW", PlacementFallback::NO_YAW, noYaw, 0.0, 0.3, 2.3, 2.5);
    // F2: delta 0.1 (age 0.5): stored 0.35, fused 2.15, ROBOT control 2.4 - robot motion and obstacle motion still once each.
    fallbackCase("F2 NO_CONTEXT, delta 0.1", PlacementFallback::NO_CONTEXT, noContext, 100.0, 0.35, 2.15, 2.4);
    fallbackCase("F2 GAP_TOO_LARGE, delta 0.1", PlacementFallback::GAP_TOO_LARGE, gap, 100.0, 0.35, 2.15, 2.4);
    check("the F1/F2 retired values are not the BODY answer: the old 2.5 / 2.4 left out obstacle motion",
          !nearly(3.0 - 0.1 - 0.4 * (1.0 + 0.5), 2.5, 1e-6) && !nearly(3.0 - 0.1 - 0.5 * (1.0 + 0.5), 2.4, 1e-6));

    // Precedence: first match wins, in the contract's order.
    struct Precedence {
        const char* name;
        PlacementFallback expected;
        FallbackScenario scenario;
    };
    const std::vector<Precedence> precedence = {
        {"NO_CONTEXT beats everything (nothing pushed, empty history)", PlacementFallback::NO_CONTEXT,
         {[](AdapterBed&) {}, [](AdapterBed&) -> std::optional<RobotContext> { return std::nullopt; }}},
        {"NO_HISTORY beats the later checks (no history pointer, no reference)", PlacementFallback::NO_HISTORY,
         {feedGoodHistory, [](AdapterBed& b) -> std::optional<RobotContext> { RobotContext c = b.context({0.4, 0.0}, std::nullopt, std::nullopt); c.history = nullptr; return c; }}},
        {"the poseAt status beats NO_YAW (T after the newest sample, samples without yaw)", PlacementFallback::TOO_NEW,
         {[](AdapterBed& b) { b.sample(99300, 0.0, 0.0, std::nullopt); b.sample(99500, 0.1, 0.0, std::nullopt); }, goodContext}},
        {"NO_YAW beats NO_REFERENCE (no yaw at T and no reference or body yaw in the context)", PlacementFallback::NO_YAW,
         {[](AdapterBed& b) { b.sample(99500, -0.1, 0.0, std::nullopt); b.sample(99700, 0.1, 0.0, std::nullopt); },
          [](AdapterBed& b) -> std::optional<RobotContext> { return b.context({0.4, 0.0}, std::nullopt, std::nullopt); }}},
    };
    for (const Precedence& p : precedence) {
        AdapterBed b;
        p.scenario.feed(b);
        b.accept(b.body(tMs(99600), 0.0, {ob(0.0, 3.0, 0.1)}));
        std::optional<RobotContext> c = p.scenario.context(b);
        if (c) {
            b.adapter->setRobotContext(*c);
        }
        b.adapter->snapshot(b.now());
        PlacementDiagnostics d = b.adapter->lastPlacement();
        check(std::string("precedence: ") + p.name + " -> " + toString(p.expected) + " (got " + toString(d.reason) + ")",
              d.mode == PlacementMode::FALLBACK && d.reason == p.expected);
    }
    {
        // The context that carries only a body yaw (no waypoint) is enough: the reference heading falls back to the body yaw.
        AdapterBed b;
        b.standardHistory();
        b.accept(b.body(tMs(99700), 100.0, {ob(0.0, 5.0, 0.1)}));
        b.observe(b.context({0.4, 0.0}, std::nullopt, 0.0));
        check("no waypoint but a body yaw: PLACED (H = the body yaw), not a fallback", b.adapter->lastPlacement().mode == PlacementMode::PLACED);
    }
}

// ---- m10 - retry, expiry, no residue --------------------------------------------------------------------------------
//
// One BODY obstacle {bearing 0, range 5.0, u_s 0.1}. Python oracle (U1 inputs, now - T = 0.3 s, delta 0.1, age 0.4, v_r 1.0, v_o 0.5):
//   FALLBACK (all three sectors): stored 0.1 + 0.5*0.4 = 0.3, generic 0.4 -> hazard_m 5.0 - 0.7 = 4.3
//   PLACED (robot now at (0.4, 0): range_now 4.6, AHEAD only): reduction = bound = 0.6 -> hazard_m 4.0

bool occupiedIn(const LocalPerceptionState& f, Sector s) { return f.sectors[index(s)].state == SectorState::OCCUPIED; }

bool hazardIs(const LocalPerceptionState& f, Sector s, double v, double eps = 1e-8) {
    const FusedSector& x = f.sectors[index(s)];
    return x.state == SectorState::OCCUPIED && x.hazard_m && nearly(*x.hazard_m, v, eps);
}

bool allThreeHazard(const LocalPerceptionState& f, double v) {
    return hazardIs(f, Sector::AHEAD, v) && hazardIs(f, Sector::LEFT, v) && hazardIs(f, Sector::RIGHT, v);
}

bool sameFused(const LocalPerceptionState& a, const LocalPerceptionState& b, double eps = 1e-9) {
    if (a.required_valid != b.required_valid || !sameOpt(a.nearest_m, b.nearest_m, eps)) {
        return false;
    }
    for (int i = 0; i < kSectorCount; ++i) {
        if (a.sectors[i].state != b.sectors[i].state || !sameOpt(a.sectors[i].hazard_m, b.sectors[i].hazard_m, eps)
            || !sameOpt(a.sectors[i].free_m, b.sectors[i].free_m, eps)) {
            return false;
        }
    }
    return true;
}

void m10_retryExpiryNoResidue() {
    header("m10: a cause that clears is retried at the next snapshot with no new message; a cause that cannot clear lives and dies with the message");
    const std::vector<PerceivedObstacle> one = {ob(0.0, 5.0, 0.1)};

    {   // (a) NO_CONTEXT, then the context arrives
        AdapterBed b;
        b.standardHistory();
        b.accept(b.body(tMs(99700), 100.0, one));
        LocalPerceptionState first = b.perception->update(b.now());   // no context was ever pushed
        LocalPerceptionState second = b.fuse(b.context({0.4, 0.0}, 0.0));   // the next snapshot: the context is there
        check("(a) NO_CONTEXT: all three sectors vetoed at 5.0 - 0.3 - 0.4 = 4.3 (got " + (first.sectors[0].hazard_m ? num(*first.sectors[0].hazard_m, 6) : std::string("-")) + ")",
              allThreeHazard(first, 4.3));
        check("(a) then the context arrives: PLACED at the next snapshot with no new message - AHEAD 4.0, LEFT and RIGHT no longer vetoed (no residue)",
              b.adapter->lastPlacement().mode == PlacementMode::PLACED && hazardIs(second, Sector::AHEAD, 4.0) && !occupiedIn(second, Sector::LEFT)
              && !occupiedIn(second, Sector::RIGHT) && b.adapter->stats().accepted == 1);
    }
    {   // (b) TOO_NEW, then the next pose sample arrives
        AdapterBed b;
        b.sample(99300, -0.4, 0.0);
        b.sample(99500, -0.2, 0.0);   // the newest sample is before T = 99.7 s
        b.accept(b.body(tMs(99700), 100.0, one));
        LocalPerceptionState first = b.fuse(b.context({0.4, 0.0}, 0.0));
        PlacementDiagnostics d1 = b.adapter->lastPlacement();
        b.sample(99800, 0.1, 0.0);    // the next pose sample: T lies between 99.5 (x -0.2) and 99.8 (x 0.1): x(99.7) = 0.0
        LocalPerceptionState second = b.fuse(b.context({0.4, 0.0}, 0.0));
        check("(b) TOO_NEW: vetoed in all three sectors, never extrapolated",
              d1.mode == PlacementMode::FALLBACK && d1.reason == PlacementFallback::TOO_NEW && allThreeHazard(first, 4.3));
        check("(b) then the next pose sample arrives: PLACED, AHEAD 4.0 (the interpolated pose at T is (0, 0)), LEFT and RIGHT clear",
              b.adapter->lastPlacement().mode == PlacementMode::PLACED && hazardIs(second, Sector::AHEAD, 4.0) && !occupiedIn(second, Sector::LEFT));
    }
    {   // (c) EMPTY, then the first sample
        AdapterBed b;
        b.accept(b.body(tMs(99700), 100.0, one));
        LocalPerceptionState first = b.fuse(b.context({0.4, 0.0}, 0.0));
        PlacementDiagnostics d1 = b.adapter->lastPlacement();
        b.sample(99700, 0.0, 0.0);   // the first pose sample, exactly at T
        LocalPerceptionState second = b.fuse(b.context({0.4, 0.0}, 0.0));
        check("(c) EMPTY: vetoed in all three sectors", d1.mode == PlacementMode::FALLBACK && d1.reason == PlacementFallback::EMPTY && allThreeHazard(first, 4.3));
        check("(c) then the first sample: PLACED, AHEAD 4.0, LEFT and RIGHT clear",
              b.adapter->lastPlacement().mode == PlacementMode::PLACED && hazardIs(second, Sector::AHEAD, 4.0) && !occupiedIn(second, Sector::LEFT));
    }
    {   // (d) GAP_TOO_LARGE cannot clear: it vetoes while VALID and while STALE and is gone when the message is UNAVAILABLE
        // The capture is at 100.0 s with delta 0 and u_s 0.1; samples at 99.6 and 100.4 s are 0.8 s apart (max gap 0.5 s).
        AdapterBed b;
        b.sample(99600, -0.4, 0.0);
        b.sample(100400, 0.4, 0.0);
        b.accept(b.body(tMs(100000), 0.0, one));
        struct Step {
            double advance;
            double age;
            Validity validity;
            double hazard;   // python oracle: 5.0 - (0.1 + 0.5*age) - age*1.0
        };
        const Step steps[] = {{0.1, 0.1, Validity::VALID, 4.75}, {0.2, 0.3, Validity::VALID, 4.45}, {0.3, 0.6, Validity::STALE, 4.0}, {0.9, 1.5, Validity::STALE, 2.65}};
        bool vetoed = true, reason = true;
        std::string got;
        for (const Step& s : steps) {
            b.advance(s.advance);
            LocalPerceptionState f = b.fuse(b.context({0.0, 0.0}, 0.0));
            vetoed = vetoed && allThreeHazard(f, s.hazard) && f.sources[1].validity == s.validity;
            reason = reason && b.adapter->lastPlacement().mode == PlacementMode::FALLBACK && b.adapter->lastPlacement().reason == PlacementFallback::GAP_TOO_LARGE;
            got += " " + (f.sectors[0].hazard_m ? num(*f.sectors[0].hazard_m, 3) : std::string("-"));
        }
        check("(d) GAP_TOO_LARGE: FALLBACK at every snapshot, VALID (age 0.1, 0.3) and STALE (0.6, 1.5): hazard_m 4.75, 4.45, 4.0, 2.65 in all three sectors (got" + got + ")",
              vetoed && reason);
        AdapterStats during = b.adapter->stats();
        b.advance(0.6);   // age 2.1 s: UNAVAILABLE
        LocalPerceptionState gone = b.fuse(b.context({0.0, 0.0}, 0.0));
        AdapterBed reference;    // the same instant with no Python source at all
        reference.advance(2.1);
        LocalPerceptionState without = reference.fuse(reference.context({0.0, 0.0}, 0.0));
        check("(d) at unavailable_after_s the message is UNAVAILABLE: the fused state equals the state with no Python source (all FREE_VERIFIED 8.0)",
              gone.sources[1].validity == Validity::UNAVAILABLE && sameFused(gone, without) && gone.sectors[0].state == SectorState::FREE_VERIFIED
              && b.adapter->lastPlacement().mode == PlacementMode::NONE);
        b.advance(0.3);
        b.fuse(b.context({0.0, 0.0}, 0.0));
        AdapterStats after = b.adapter->stats();
        check("(d) the counters stop growing once it is UNAVAILABLE: fallback_snapshots[GAP_TOO_LARGE] " + std::to_string(fallbackCount(during, PlacementFallback::GAP_TOO_LARGE))
              + " before and " + std::to_string(fallbackCount(after, PlacementFallback::GAP_TOO_LARGE)) + " after two more snapshots",
              fallbackCount(during, PlacementFallback::GAP_TOO_LARGE) == fallbackCount(after, PlacementFallback::GAP_TOO_LARGE)
              && fallbackTotal(after) == fallbackTotal(during) && after.fallback_obstacles == during.fallback_obstacles && after.snapshots == during.snapshots + 2
              && after.placed_snapshots == 0);

        // (e) a newer message after (d) is evaluated from scratch: PLACED immediately
        b.sample(102300, 1.0, 0.0);   // the pose at the new capture time (hand-fed)
        bool accepted = b.accept(b.body(tMs(102300), 0.0, {ob(0.0, 3.0, 0.0)}));   // the clock reads 102.4 s: age 0.1
        LocalPerceptionState fresh = b.fuse(b.context({1.0, 0.0}, 0.0));
        // python: reduction = bound = 0 + 0.05 + 3.0*0.03 + 0*1.0 + 0.5*0.1 = 0.19 ; range_now 3.0 ; hazard 2.81
        check("(e) a newer message after (d) is PLACED immediately: AHEAD 3.0 - 0.19 = 2.81, LEFT and RIGHT clear, no residue of the old veto",
              accepted && b.adapter->lastPlacement().mode == PlacementMode::PLACED && hazardIs(fresh, Sector::AHEAD, 2.81) && !occupiedIn(fresh, Sector::LEFT)
              && !occupiedIn(fresh, Sector::RIGHT) && b.adapter->stats().placed_snapshots == 1);
    }
    {   // (f) the output depends only on the stored message and the pushed context
        AdapterBed history;   // went through other snapshots first
        history.standardHistory();
        history.accept(history.body(tMs(99700), 100.0, one));
        history.perception->update(history.now());                       // NO_CONTEXT
        history.fuse(history.context({0.0, 0.0}, std::nullopt, std::nullopt));   // NO_REFERENCE
        history.fuse(history.context({7.0, 3.0}, 1.0));                  // PLACED, elsewhere
        SensorObservation a = history.observe(history.context({0.4, 0.0}, 0.0));
        PlacementDiagnostics da = history.adapter->lastPlacement();
        AdapterBed fresh;
        fresh.standardHistory();
        fresh.accept(fresh.body(tMs(99700), 100.0, one));
        SensorObservation c = fresh.observe(fresh.context({0.4, 0.0}, 0.0));
        check("(f) the same message and context on a fresh adapter give identical SectorReadings and diagnostics (no hidden state feeds back)",
              sameSectors(a, c) && sameDiagnostics(da, fresh.adapter->lastPlacement()) && da.mode == PlacementMode::PLACED);
    }
}

// ---- m11 - BODY reduces to the unchanged ROBOT path --------------------------------------------------------------------
int rankOf(const SensorObservation& o) {   // 0 AHEAD, 1 LEFT/RIGHT, 2 no hazard at all (skipped)
    if (o.sectors[index(Sector::AHEAD)].state == SectorState::OCCUPIED) {
        return 0;
    }
    if (o.sectors[index(Sector::LEFT)].state == SectorState::OCCUPIED || o.sectors[index(Sector::RIGHT)].state == SectorState::OCCUPIED) {
        return 1;
    }
    return 2;
}

void m11_equivalence() {
    header("m11: with every uncertainty 0, a BODY message and the equivalent ROBOT message are identical; BODY is only ever MORE conservative");
    // Degenerate setup: u_s 0, u_pos 0, u_yaw 0, delta 0, a capture exactly at `now` (every age term 0, so the spatial bound is
    // exactly 0), the body yaw equal to the reference heading (both 0) and the robot unmoved at the origin.
    PythonAdapterConfig degenerate = bodyConfig();
    degenerate.placement_position_uncertainty_m = 0.0;
    degenerate.placement_yaw_uncertainty_rad = 0.0;
    const std::vector<PerceivedObstacle> obstacles = {
        ob(0.0, 3.0, 0.0, 0.8), ob(0.9, 2.0, 0.0, 0.9), ob(-0.7, 2.5, 0.0, 0.6), ob(2.0, 1.0, 0.0, 0.9),   // AHEAD, LEFT, RIGHT, behind
        ob(0.15, 3.0, 0.0, 0.7), ob(0.16, 3.0, 0.0, 0.7),                                                    // lateral 0.4488 (AHEAD) and 0.4783 (LEFT)
        ob(-1.6, 1.0, 0.0, 0.9), ob(1.5, 2.0, 0.0, 0.5), ob(0.3, 1.2, 0.0, 0.8),                             // behind, just inside +pi/2, closer AHEAD
    };
    AdapterBed bodyBed(degenerate);
    AdapterBed robotBed(degenerate);
    bodyBed.sample(100000, 0.0, 0.0);
    PerceptionMessage mb = bodyBed.body(tMs(100000), 0.0, obstacles);
    PerceptionMessage mr = robotBed.body(tMs(100000), 0.0, obstacles);
    mr.frame = "ROBOT";
    bool accepted = bodyBed.accept(mb) && robotBed.accept(mr);
    SensorObservation bodyObs = bodyBed.observe(bodyBed.context({0.0, 0.0}, 0.0));
    SensorObservation robotObs = robotBed.observe(robotBed.context({0.0, 0.0}, 0.0));
    check("the BODY and the ROBOT message give identical SectorReadings in every field (state, hazard range, free range, uncertainty, confidence)",
          accepted && sameSectors(bodyObs, robotObs) && bodyObs.validity == robotObs.validity && bodyObs.acquired_at == robotObs.acquired_at
          && nearly(bodyObs.time_uncertainty_s, robotObs.time_uncertainty_s));
    check("... and the BODY observation is the PLACED one (time_terms_included true) while the ROBOT one keeps the generic term (false)",
          bodyObs.time_terms_included && !robotObs.time_terms_included && bodyBed.adapter->lastPlacement().mode == PlacementMode::PLACED
          && bodyBed.adapter->lastPlacement().obstacles.size() == obstacles.size());
    check("... the readings are non-trivial: AHEAD, LEFT and RIGHT are all OCCUPIED and no sector is FREE",
          bodyObs.sectors[0].state == SectorState::OCCUPIED && bodyObs.sectors[1].state == SectorState::OCCUPIED && bodyObs.sectors[2].state == SectorState::OCCUPIED
          && hazardOnly(bodyObs));
    {
        AdapterBed b2(degenerate);
        AdapterBed r2(degenerate);
        b2.sample(100000, 0.0, 0.0);
        b2.accept(b2.body(tMs(100000), 0.0, obstacles));
        PerceptionMessage m = r2.body(tMs(100000), 0.0, obstacles);
        m.frame = "ROBOT";
        r2.accept(m);
        LocalPerceptionState fb = b2.fuse(b2.context({0.0, 0.0}, 0.0));
        LocalPerceptionState fr = r2.fuse(r2.context({0.0, 0.0}, 0.0));
        check("... and the fused results (state, hazard_m, free_m, nearest_m) are identical through LocalPerception::update", sameFused(fb, fr));
    }
    {
        // a hazard at range 0 is AHEAD in both
        AdapterBed b2(degenerate);
        AdapterBed r2(degenerate);
        b2.sample(100000, 0.0, 0.0);
        b2.accept(b2.body(tMs(100000), 0.0, {ob(0.5, 0.0, 0.0, 0.9)}));
        PerceptionMessage m = r2.body(tMs(100000), 0.0, {ob(0.5, 0.0, 0.0, 0.9)});
        m.frame = "ROBOT";
        r2.accept(m);
        SensorObservation x = b2.observe(b2.context({0.0, 0.0}, 0.0));
        SensorObservation y = r2.observe(r2.context({0.0, 0.0}, 0.0));
        check("a hazard at range 0 (bearing 0.5): AHEAD at range 0 in both frames", sameSectors(x, y) && x.sectors[0].state == SectorState::OCCUPIED
              && x.sectors[0].hazard_range_m && *x.sectors[0].hazard_range_m == 0.0);
    }

    // With u_s > 0 BODY may only be MORE conservative: per obstacle, rank(BODY) <= rank(ROBOT), AHEAD < LEFT/RIGHT < skipped.
    PythonAdapterConfig defaults = bodyConfig();   // u_pos 0.05, u_yaw 0.03 (defaults), v_o 0.5
    AdapterBed b3(defaults);
    AdapterBed r3(defaults);
    b3.sample(100000, 0.0, 0.0);
    int compared = 0, reversed = 0, strictlyMore = 0, aheadForLeft = 0, retainedForSkipped = 0;
    for (int bi = -12; bi <= 12; ++bi) {
        for (double range : {0.5, 1.0, 2.0, 3.0, 5.0}) {
            double bearing = bi * 0.25;
            std::vector<PerceivedObstacle> one = {ob(bearing, range, 0.3, 0.8)};
            b3.accept(b3.body(tMs(100000), 0.0, one));
            PerceptionMessage m = r3.body(tMs(100000), 0.0, one);
            m.frame = "ROBOT";
            r3.accept(m);
            int rb = rankOf(b3.observe(b3.context({0.0, 0.0}, 0.0)));
            int rr = rankOf(r3.observe(r3.context({0.0, 0.0}, 0.0)));
            ++compared;
            if (rb > rr) {
                ++reversed;
            }
            if (rb < rr) {
                ++strictlyMore;
            }
            if (rb == 0 && rr == 1) {
                ++aheadForLeft;
            }
            if (rb < 2 && rr == 2) {
                ++retainedForSkipped;
            }
        }
    }
    check("u_s = 0.3 on a 25 x 5 grid of single obstacles (" + std::to_string(compared) + " compared): BODY is never less conservative than ROBOT (reversed: "
          + std::to_string(reversed) + ")", compared == 125 && reversed == 0);
    check("... and it really is more conservative where it should be: " + std::to_string(aheadForLeft) + " obstacles AHEAD in BODY that ROBOT calls LEFT/RIGHT, "
          + std::to_string(retainedForSkipped) + " nominally-behind obstacles retained that ROBOT skips (" + std::to_string(strictlyMore) + " in total)",
          aheadForLeft > 0 && retainedForSkipped > 0 && strictlyMore == aheadForLeft + retainedForSkipped);
    {
        // The one documented difference: a hazard at range 0 BEHIND the robot. ROBOT skips it (bearing > pi/2); BODY has no direction
        // for a point on the robot and keeps it AHEAD at range 0: unknown is the strictest.
        AdapterBed b4(degenerate);
        AdapterBed r4(degenerate);
        b4.sample(100000, 0.0, 0.0);
        b4.accept(b4.body(tMs(100000), 0.0, {ob(2.5, 0.0, 0.0, 0.9)}));
        PerceptionMessage m = r4.body(tMs(100000), 0.0, {ob(2.5, 0.0, 0.0, 0.9)});
        m.frame = "ROBOT";
        r4.accept(m);
        int rb = rankOf(b4.observe(b4.context({0.0, 0.0}, 0.0)));
        int rr = rankOf(r4.observe(r4.context({0.0, 0.0}, 0.0)));
        check("a hazard at range 0 behind the robot: ROBOT skips it (rank " + std::to_string(rr) + "), BODY keeps it AHEAD (rank " + std::to_string(rb) + ") - more conservative, never the reverse",
              rr == 2 && rb == 0);
    }
}

// ---- m12b-m12f - the ledger through the adapter and LocalPerception::update -------------------------------------------
// Python oracle with the person's override (range_reduction = spatial_bound), row U1 with the changed input now - T = 0.3 s:
//   W = (5, 0) from P_T = (0, 0), r 5 (r_meas), u_s 0.1, delta 0.1, age 0.4, u_pos 0.05, u_yaw 0.03, v_r 1.0, v_o 0.5, robot now (0.4, 0)
//   reduction = bound = 0.1 + 0.05 + 5.0*0.03 + 0.1*1.0 + 0.5*0.4 = 0.6 ; range_now 4.6 ; fused hazard_m = 4.0

void m12b_ledgerThroughPerception() {
    header("m12b: the ledger through LocalPerception::update (row U1): ego-motion once, delta, obstacle motion, u_pos, yaw each once");
    AdapterBed b;
    b.standardHistory();
    b.accept(b.body(tMs(99700), 100.0, {ob(0.0, 5.0, 0.1)}));
    RobotContext c = b.context({0.4, 0.0}, 0.0);
    SensorObservation o = b.observe(c);
    PlacementDiagnostics d = b.adapter->lastPlacement();
    AdapterBed fused;
    fused.standardHistory();
    fused.accept(fused.body(tMs(99700), 100.0, {ob(0.0, 5.0, 0.1)}));
    LocalPerceptionState f = fused.fuse(fused.context({0.4, 0.0}, 0.0));
    const double hazard = f.sectors[index(Sector::AHEAD)].hazard_m.value_or(-1.0);
    check("U1: the placed obstacle: world (5, 0), range_now 4.6, bearing 0, AHEAD (got range " + (d.obstacles.empty() ? std::string("-") : num(d.obstacles[0].range_m, 9)) + ")",
          d.mode == PlacementMode::PLACED && d.obstacles.size() == 1 && nearly(d.obstacles[0].world.x, 5.0) && nearly(d.obstacles[0].world.y, 0.0)
          && nearly(d.obstacles[0].range_m, 4.6) && nearly(d.obstacles[0].bearing_rad, 0.0) && d.obstacles[0].sector == Sector::AHEAD);
    check("U1: the observation is the placed one (time_terms_included true); the stored uncertainty is the whole reduction 0.600; the hazard range is 4.6",
          o.time_terms_included && o.sectors[0].state == SectorState::OCCUPIED && o.sectors[0].hazard_range_m && nearly(*o.sectors[0].hazard_range_m, 4.6)
          && o.sectors[0].range_uncertainty_m && nearly(*o.sectors[0].range_uncertainty_m, 0.6, 1e-9));
    check("U1: lastPlacement reports range_reduction = spatial_bound = 0.600 (python: 0.1 + 0.05 + 5.0*0.03 + 0.1*1.0 + 0.5*0.4)",
          !d.obstacles.empty() && nearly(d.obstacles[0].range_reduction_m, 0.6, 1e-9) && nearly(d.obstacles[0].spatial_bound_m, 0.6, 1e-9));
    check("U1: fused hazard_m = 4.6 - 0.6 = 4.000 (got " + num(hazard, 9) + "); LEFT and RIGHT carry no hazard", nearly(hazard, 4.0, 1e-8)
          && !occupiedIn(f, Sector::LEFT) && !occupiedIn(f, Sector::RIGHT));
    // The wrong variants (python: each formula with one defect) must NOT produce 4.0 or 0.6: hazard 3.6 / 3.9 / 4.05 / 3.8 / 4.1 / 4.05 / 4.15 /
    // 4.012 / 4.1 / 4.2 / 4.05 / 4.05 and the matching bounds 1.0 / 0.7 / 0.55 / 0.8 / 0.5 / 0.55 / 0.45 / 0.588 / 0.5 / 0.4 / 0.55 / 0.55.
    const double wrongHazards[] = {3.6, 3.9, 4.05, 3.8, 4.1, 4.05, 4.15, 4.012, 4.1, 4.2, 4.05, 4.05};
    const double wrongBounds[] = {1.0, 0.7, 0.55, 0.8, 0.5, 0.55, 0.45, 0.588, 0.5, 0.4, 0.55, 0.55};
    bool hazardOk = true, boundOk = true;
    for (double w : wrongHazards) {
        hazardOk = hazardOk && !nearly(hazard, w, 1e-6);
    }
    for (double w : wrongBounds) {
        boundOk = boundOk && !d.obstacles.empty() && !nearly(d.obstacles[0].spatial_bound_m, w, 1e-6);
    }
    check("U1: the fused hazard matches none of the 12 wrong variants (ego age counted twice 3.6, generic only 3.9 / 4.05, v_r for obstacle motion 3.8, missing delta 4.1, "
          "missing u_pos 4.05, missing yaw 4.15, yaw from the current range 4.012, ...)", hazardOk);
    check("U1: the reported spatial bound matches none of the wrong variants (yaw term from the CURRENT range 0.588, u_s missing 0.5, obstacle motion missing 0.4, ...)", boundOk);
}

void m12c_egoMotionIndependence() {
    header("m12c: ego-motion is geometry, never margin (row U2): the same message, the robot unmoved or moved - the margin is identical");
    AdapterBed b;
    b.standardHistory();
    b.accept(b.body(tMs(99700), 100.0, {ob(0.0, 5.0, 0.1)}));
    const double xs[] = {0.0, 0.4, 2.0};
    const double ranges[] = {5.0, 4.6, 3.0};     // python: 5.0 - x
    const double hazards[] = {4.4, 4.0, 2.4};    // python: (5.0 - x) - 0.6
    double firstBound = -1.0;
    double firstMargin = -1.0;
    for (int i = 0; i < 3; ++i) {
        LocalPerceptionState f = b.fuse(b.context({xs[i], 0.0}, 0.0));
        PlacementDiagnostics d = b.adapter->lastPlacement();
        double range = d.obstacles.empty() ? -1.0 : d.obstacles[0].range_m;
        double hazard = f.sectors[index(Sector::AHEAD)].hazard_m.value_or(-1.0);
        double margin = range - hazard;
        if (i == 0) {
            firstBound = d.obstacles[0].spatial_bound_m;
            firstMargin = margin;
        }
        check("robot at x = " + num(xs[i], 1) + ": range_now " + num(ranges[i], 1) + ", hazard_m " + num(hazards[i], 1) + ", range_now - hazard_m = 0.600 (got "
              + num(range, 6) + ", " + num(hazard, 6) + ", " + num(margin, 6) + "); spatial bound " + num(d.obstacles[0].spatial_bound_m, 6) + " (the same at every position)",
              nearly(range, ranges[i], 1e-9) && nearly(hazard, hazards[i], 1e-8) && nearly(margin, 0.6, 1e-8) && nearly(d.obstacles[0].spatial_bound_m, 0.6, 1e-9)
              && nearly(d.obstacles[0].spatial_bound_m, firstBound, 1e-12) && nearly(margin, firstMargin, 1e-9) && d.obstacles[0].sector == Sector::AHEAD);
    }
    // The yaw term uses r_meas: from the current range it would be 0.588 at x = 0.4 and 0.540 at x = 2.0 (python), not 0.600.
    check("a yaw term taken from the current range would give 0.588 and 0.540: not the 0.600 the adapter reports",
          !nearly(0.588, firstBound, 1e-6) && !nearly(0.540, firstBound, 1e-6));
}

void m12d_deltaAndAge() {
    header("m12d: delta and age are separated (rows U3, U4): delta flips LEFT -> AHEAD through the spatial bound; obstacle motion grows with age in both outputs");
    // U3: P_T = P_now = (0, 0), psi 0, H 0, r 2.0, theta 0.33, u_s 0, now == T (age_s = delta), v_o 0.5.
    // W = (1.892084687057, 0.648086056790); AHEAD iff the bound >= 0.198086056790 (python).
    struct Row {
        double deltaMs;
        double bound;       // python: 0.05 + 2.0*0.03 + delta*1.0 + 0.5*delta
        Sector sector;
        double hazard;      // python: 2.0 - bound
    };
    const Row rows[] = {{0.0, 0.11, Sector::LEFT, 1.89}, {70.0, 0.215, Sector::AHEAD, 1.785}, {200.0, 0.41, Sector::AHEAD, 1.59}};
    for (const Row& r : rows) {
        AdapterBed b;
        b.sample(100000, 0.0, 0.0);
        b.accept(b.body(tMs(100000), r.deltaMs, {ob(0.33, 2.0, 0.0)}));
        LocalPerceptionState f = b.fuse(b.context({0.0, 0.0}, 0.0));
        PlacementDiagnostics d = b.adapter->lastPlacement();
        check("U3: delta " + num(r.deltaMs / 1000.0, 3) + ": spatial bound " + num(r.bound, 3) + " -> " + toString(r.sector) + ", hazard_m " + num(r.hazard, 3) + " (got "
              + (d.obstacles.empty() ? std::string("-") : num(d.obstacles[0].spatial_bound_m, 6) + " " + toString(d.obstacles[0].sector)) + ", hazard "
              + (f.sectors[index(r.sector)].hazard_m ? num(*f.sectors[index(r.sector)].hazard_m, 6) : std::string("-")) + ")",
              d.obstacles.size() == 1 && nearly(d.obstacles[0].spatial_bound_m, r.bound, 1e-9) && d.obstacles[0].sector == r.sector && hazardIs(f, r.sector, r.hazard)
              && nearly(d.obstacles[0].range_m, 2.0, 1e-12));
    }
    // (At delta 0.07 every single missing term - delta*v_r 0.145, obstacle motion 0.18, yaw 0.155, u_pos 0.165 - would leave the obstacle LEFT, see m12a:
    // only the full ledger flips it, so the AHEAD asserted above can fail for a defective adapter.)

    // U4: robot unmoved, r 3.0, u_s 0.1, delta 0; now - T = 0, 0.4, 1.2 s.
    struct Age {
        int64_t captureMs;
        double tau;
        double bound;     // python: 0.1 + 0.05 + 3.0*0.03 + 0.5*tau
        double hazard;    // python: 3.0 - bound
        Validity validity;
    };
    const Age ages[] = {{100000, 0.0, 0.24, 2.76, Validity::VALID}, {99600, 0.4, 0.44, 2.56, Validity::VALID}, {98800, 1.2, 0.84, 2.16, Validity::STALE}};
    double base = -1.0;
    for (const Age& a : ages) {
        AdapterBed b;
        b.sample(a.captureMs, 0.0, 0.0);
        b.accept(b.body(tMs(a.captureMs), 0.0, {ob(0.0, 3.0, 0.1)}));
        LocalPerceptionState f = b.fuse(b.context({0.0, 0.0}, 0.0));
        PlacementDiagnostics d = b.adapter->lastPlacement();
        double bound = d.obstacles.empty() ? -1.0 : d.obstacles[0].spatial_bound_m;
        double reduction = d.obstacles.empty() ? -1.0 : d.obstacles[0].range_reduction_m;
        if (a.tau == 0.0) {
            base = bound;
        }
        check("U4: now - T = " + num(a.tau, 1) + " (" + toString(a.validity) + "): range_reduction = spatial_bound = " + num(a.bound, 2) + ", hazard_m " + num(a.hazard, 2)
              + ", growth over age 0 exactly v_o*age = " + num(0.5 * a.tau, 2) + " (got " + num(reduction, 6) + " / " + num(bound, 6) + ", hazard "
              + (f.sectors[0].hazard_m ? num(*f.sectors[0].hazard_m, 6) : std::string("-")) + ")",
              nearly(reduction, a.bound, 1e-9) && nearly(bound, a.bound, 1e-9) && hazardIs(f, Sector::AHEAD, a.hazard) && nearly(bound - base, 0.5 * a.tau, 1e-9)
              && f.sources[1].validity == a.validity);
    }
}

// A provider that hands LocalPerception exactly what it was told, to test the time_terms_included flag on its own.
class FlagSource final : public ISensorProvider {
public:
    FlagSource(bool flag, Validity validity, double age_s) : flag_(flag), validity_(validity), age_s_(age_s) {}
    const std::string& id() const override { return id_; }
    SensorObservation snapshot(SteadyTime now) override {
        SensorObservation o;
        o.source_id = id_;
        o.validity = validity_;
        o.acquired_at = plusSeconds(now, -age_s_);
        o.time_terms_included = flag_;
        SectorReading& ahead = o.sectors[index(Sector::AHEAD)];
        ahead.state = SectorState::OCCUPIED;
        ahead.hazard_range_m = 3.0;
        ahead.range_uncertainty_m = 0.1;
        ahead.confidence = 0.8;
        SectorReading& left = o.sectors[index(Sector::LEFT)];   // a free claim: only a VALID source may certify it
        left.state = SectorState::FREE_VERIFIED;
        left.free_range_m = 6.0;
        left.range_uncertainty_m = 0.0;
        left.confidence = 0.9;
        return o;
    }

private:
    std::string id_ = "flag";
    bool flag_;
    Validity validity_;
    double age_s_;
};

void m12e_flag() {
    header("m12e: time_terms_included - false gets the generic age*speed added exactly as before, true gets nothing (VALID and STALE-supplementary)");
    struct Row {
        bool flag;
        Validity validity;
        double age;
        double aheadHazard;   // python: 3.0 - 0.1 - (flag ? 0 : age*1.0)
        double leftFree;      // VALID only: 6.0 - (flag ? 0 : age); STALE: the free claim is dropped (veto-only): the direct sensor's 8.0
    };
    const Row rows[] = {
        {false, Validity::VALID, 0.3, 2.6, 5.7},
        {true, Validity::VALID, 0.3, 2.9, 6.0},
        {false, Validity::STALE, 0.8, 2.1, 8.0},
        {true, Validity::STALE, 0.8, 2.9, 8.0},
    };
    for (const Row& r : rows) {
        ManualClock clock;
        clock.advance(100.0);
        PlainSensor direct("direct");
        FlagSource flag(r.flag, r.validity, r.age);
        LocalPerception p(PerceptionConfig{}, {{&direct, SourceRole::REQUIRED_FOR_SAFETY}, {&flag, SourceRole::SUPPLEMENTARY}});
        LocalPerceptionState f = p.update(clock.now());
        const FusedSector& ahead = f.sectors[index(Sector::AHEAD)];
        const FusedSector& left = f.sectors[index(Sector::LEFT)];
        check(std::string("flag ") + (r.flag ? "true" : "false") + ", " + toString(r.validity) + " source of age " + num(r.age, 1) + ": AHEAD hazard_m " + num(r.aheadHazard, 1)
              + ", LEFT free_m " + num(r.leftFree, 1) + (r.flag ? " (nothing added)" : " (age * 1.0 added)") + " (got " + (ahead.hazard_m ? num(*ahead.hazard_m, 6) : std::string("-"))
              + ", " + (left.free_m ? num(*left.free_m, 6) : std::string("-")) + ")",
              ahead.state == SectorState::OCCUPIED && ahead.hazard_m && nearly(*ahead.hazard_m, r.aheadHazard, 1e-8) && left.free_m && nearly(*left.free_m, r.leftFree, 1e-8)
              && f.sources[1].validity == r.validity);
    }
}

void m12f_behindRetention() {
    header("m12f: a nominally-behind placed obstacle is skipped (counted) when forward + bound < 0 and RETAINED (counted, classified by the bound) when >= 0");
    // B2 through the adapter: W = (2, 0) from P_T = (0, 0), psi 0, r 2.0, theta 0; the robot now at (2.2, 0); H 0; now == T, delta 0.
    // python: forward = -0.2 ; bound = u_s + 0.05 + 2.0*0.03 -> u_s 0: 0.11 (skipped), u_s 0.15: 0.26 (retained, AHEAD), all zero: 0 (skipped, legacy)
    {
        AdapterBed b;
        b.sample(100000, 0.0, 0.0);
        b.accept(b.body(tMs(100000), 0.0, {ob(0.0, 2.0, 0.0)}));
        LocalPerceptionState f = b.fuse(b.context({2.2, 0.0}, 0.0));
        AdapterStats st = b.adapter->stats();
        PlacementDiagnostics d = b.adapter->lastPlacement();
        check("B2, bound 0.11 < 0.2: skipped as behind: no hazard, behind_skipped 1, nothing retained",
              d.mode == PlacementMode::PLACED && d.obstacles.size() == 1 && d.obstacles[0].skipped_behind && !d.obstacles[0].retained_behind && nearly(d.obstacles[0].spatial_bound_m, 0.11, 1e-9)
              && st.behind_skipped == 1 && st.behind_retained == 0 && st.placed_obstacles == 0 && st.placed_snapshots == 1
              && !occupiedIn(f, Sector::AHEAD) && !occupiedIn(f, Sector::LEFT) && !occupiedIn(f, Sector::RIGHT));
    }
    {
        AdapterBed b;
        b.sample(100000, 0.0, 0.0);
        b.accept(b.body(tMs(100000), 0.0, {ob(0.0, 2.0, 0.15)}));
        LocalPerceptionState f = b.fuse(b.context({2.2, 0.0}, 0.0));
        AdapterStats st = b.adapter->stats();
        PlacementDiagnostics d = b.adapter->lastPlacement();
        check("B2, bound 0.26 >= 0.2: RETAINED (behind_retained 1) and classified by the bound: AHEAD OCCUPIED, immediate (hazard_m = max(0, 0.2 - 0.26) = 0)",
              d.mode == PlacementMode::PLACED && d.obstacles.size() == 1 && !d.obstacles[0].skipped_behind && d.obstacles[0].retained_behind && d.obstacles[0].sector == Sector::AHEAD
              && nearly(d.obstacles[0].spatial_bound_m, 0.26, 1e-9) && st.behind_retained == 1 && st.behind_skipped == 0 && st.placed_obstacles == 1
              && hazardIs(f, Sector::AHEAD, 0.0));
    }
    {
        PythonAdapterConfig zero = bodyConfig();
        zero.placement_position_uncertainty_m = 0.0;
        zero.placement_yaw_uncertainty_rad = 0.0;
        AdapterBed b(zero);
        b.sample(100000, 0.0, 0.0);
        b.accept(b.body(tMs(100000), 0.0, {ob(0.0, 2.0, 0.0)}));
        b.fuse(b.context({2.2, 0.0}, 0.0));
        PlacementDiagnostics d = b.adapter->lastPlacement();
        check("the same geometry with every uncertainty term 0 is skipped (legacy): bound exactly 0",
              d.obstacles.size() == 1 && d.obstacles[0].skipped_behind && d.obstacles[0].spatial_bound_m == 0.0 && b.adapter->stats().behind_skipped == 1);
    }
    {
        // Row B: the robot has driven past the obstacle: W = (2, 0), robot now at (3, 0): range 1.0, forward -1.0 -> skipped (bound 0.11 < 1.0).
        AdapterBed b;
        b.sample(100000, 0.0, 0.0);
        b.accept(b.body(tMs(100000), 0.0, {ob(0.0, 2.0, 0.0)}));
        b.observe(b.context({3.0, 0.0}, 0.0));
        PlacementDiagnostics d = b.adapter->lastPlacement();
        check("B: the robot has driven past (range 1.0, bearing pi, forward -1.0): skipped as behind",
              d.obstacles.size() == 1 && d.obstacles[0].skipped_behind && nearly(d.obstacles[0].range_m, 1.0, 1e-9) && nearly(std::fabs(d.obstacles[0].bearing_rad), kPi, 1e-9));
    }
    // Retained AND classified by the bound as LEFT: robot at the origin, H 0, r 3.0, theta 1.7 (97 deg): forward -0.3865, lateral 2.975.
    // python: u_s 0 -> bound 0.14 skipped; u_s 0.2 -> 0.34 skipped; u_s 0.5 -> 0.64 retained, LEFT, hazard 3.0 - 0.64 = 2.36
    const double uS[] = {0.0, 0.2, 0.5};
    for (double u : uS) {
        AdapterBed b;
        b.sample(100000, 0.0, 0.0);
        b.accept(b.body(tMs(100000), 0.0, {ob(1.7, 3.0, u)}));
        LocalPerceptionState f = b.fuse(b.context({0.0, 0.0}, 0.0));
        PlacementDiagnostics d = b.adapter->lastPlacement();
        bool retained = u == 0.5;
        check("behind-left obstacle (r 3.0, 97 deg), u_s " + num(u, 1) + ": bound " + num(0.05 + 0.09 + u, 2) + (retained ? " >= 0.3865: RETAINED, classified LEFT, hazard_m 2.36" : " < 0.3865: skipped"),
              d.obstacles.size() == 1 && nearly(d.obstacles[0].spatial_bound_m, 0.05 + 0.09 + u, 1e-9)
              && (retained ? (d.obstacles[0].retained_behind && d.obstacles[0].sector == Sector::LEFT && hazardIs(f, Sector::LEFT, 2.36) && b.adapter->stats().behind_retained == 1)
                           : (d.obstacles[0].skipped_behind && !occupiedIn(f, Sector::LEFT) && b.adapter->stats().behind_skipped == 1)));
    }
    {
        // Retention never occurs in a fallback: there is no skip there, every obstacle vetoes in all three sectors.
        AdapterBed b;
        b.standardHistory();
        b.accept(b.body(tMs(99700), 0.0, {ob(kPi, 1.0, 0.0)}));
        RobotContext c = b.context({0.4, 0.0}, 0.0);
        c.history = nullptr;   // NO_HISTORY
        SensorObservation o = b.observe(c);
        PlacementDiagnostics d = b.adapter->lastPlacement();
        check("in a fallback a behind obstacle (bearing pi) is vetoed in all three sectors: no skip, no retention",
              d.mode == PlacementMode::FALLBACK && d.obstacles.size() == 1 && !d.obstacles[0].skipped_behind && !d.obstacles[0].retained_behind
              && o.sectors[0].state == SectorState::OCCUPIED && o.sectors[1].state == SectorState::OCCUPIED && o.sectors[2].state == SectorState::OCCUPIED
              && b.adapter->stats().behind_skipped == 0 && b.adapter->stats().behind_retained == 0);
    }
    {
        // Never for the ROBOT frame: a behind obstacle is skipped however large its uncertainty.
        AdapterBed b;
        PerceptionMessage m = b.body(tMs(100000), 0.0, {ob(2.8, 1.0, 5.0)});
        m.frame = "ROBOT";
        b.accept(m);
        SensorObservation o = b.observe(b.context({0.0, 0.0}, 0.0));
        check("a ROBOT-frame obstacle behind the robot is skipped even with u_s 5.0 (no retention for ROBOT); the mode is NONE and no BODY counter moves",
              rankOf(o) == 2 && b.adapter->lastPlacement().mode == PlacementMode::NONE && b.adapter->stats().behind_retained == 0 && b.adapter->stats().behind_skipped == 0
              && b.adapter->stats().placed_snapshots == 0 && fallbackTotal(b.adapter->stats()) == 0);
    }
}

void m12g_referenceHeading() {
    header("m12g: body yaw != reference heading (rows R1, R2): the sectors follow the REFERENCE heading; without a target it is the body yaw");
    // R1/R2 (python oracle): the body at capture points along +y (psi = pi/2), the robot has not moved, the waypoint is along +x (H = 0).
    struct Row {
        double theta;
        double wx, wy, bearing, lateral;
    };
    const Row rows[] = {{-0.1, 0.199666833294, 1.990008330556, 1.470796326795, 1.990008330556}, {-0.3, 0.591040413323, 1.910672978251, 1.270796326795, 1.910672978251}};
    for (const Row& r : rows) {
        AdapterBed b;
        b.sample(99700, 0.0, 0.0, kPi / 2.0);
        b.sample(100000, 0.0, 0.0, kPi / 2.0);
        b.accept(b.body(tMs(99700), 0.0, {ob(r.theta, 2.0, 0.0)}));
        b.observe(b.context({0.0, 0.0}, 0.0, kPi / 2.0));   // reference heading 0 (the waypoint), current body yaw pi/2
        PlacementDiagnostics d = b.adapter->lastPlacement();
        check("theta " + num(r.theta, 1) + ": world (" + num(r.wx, 6) + ", " + num(r.wy, 6) + "), range 2.0, bearing " + num(r.bearing, 6) + " relative to the waypoint heading -> LEFT (got "
              + (d.obstacles.empty() ? std::string("-") : num(d.obstacles[0].bearing_rad, 9) + " " + toString(d.obstacles[0].sector)) + ")",
              d.mode == PlacementMode::PLACED && d.obstacles.size() == 1 && nearly(d.obstacles[0].world.x, r.wx, 1e-9) && nearly(d.obstacles[0].world.y, r.wy, 1e-9)
              && nearly(d.obstacles[0].range_m, 2.0, 1e-9) && nearly(d.obstacles[0].bearing_rad, r.bearing, 1e-9) && d.obstacles[0].sector == Sector::LEFT
              && !d.obstacles[0].skipped_behind);
    }
    {
        // No target: the reference heading is the CURRENT body yaw (pi/2 here), not the yaw at capture (0). An obstacle 0.1 rad left of the body's
        // forward axis at capture (psi 0) is then 1.4708 rad to the RIGHT of the reference (python: 0.1 - pi/2 = -1.470796326795): RIGHT.
        AdapterBed b;
        b.sample(99700, 0.0, 0.0, 0.0);
        b.sample(100000, 0.0, 0.0, 0.0);
        b.accept(b.body(tMs(99700), 0.0, {ob(0.1, 2.0, 0.0)}));
        b.observe(b.context({0.0, 0.0}, std::nullopt, kPi / 2.0));
        PlacementDiagnostics d = b.adapter->lastPlacement();
        check("no target: H = the current body yaw (pi/2): the obstacle is at bearing -1.470796326795 -> RIGHT (got "
              + (d.obstacles.empty() ? std::string("-") : num(d.obstacles[0].bearing_rad, 9) + " " + toString(d.obstacles[0].sector)) + ")",
              d.mode == PlacementMode::PLACED && d.obstacles.size() == 1 && nearly(d.obstacles[0].bearing_rad, -1.470796326795, 1e-9) && d.obstacles[0].sector == Sector::RIGHT);
    }
    {
        // With a target the yaw at capture and the current body yaw are both irrelevant to the sector frame: the same capture with H = 0 and
        // current yaw pi/2 (above, R1) differs from the same capture with H = 0 and current yaw 0 only in what the context says, not in the result.
        AdapterBed a;
        AdapterBed c;
        a.sample(99700, 0.0, 0.0, kPi / 2.0);
        c.sample(99700, 0.0, 0.0, kPi / 2.0);
        a.accept(a.body(tMs(99700), 0.0, {ob(-0.1, 2.0, 0.0)}));
        c.accept(c.body(tMs(99700), 0.0, {ob(-0.1, 2.0, 0.0)}));
        a.observe(a.context({0.0, 0.0}, 0.0, kPi / 2.0));
        c.observe(c.context({0.0, 0.0}, 0.0, 0.0));
        check("with a target the CURRENT body yaw in the context does not matter (H = 0 either way): identical placement",
              sameDiagnostics(a.adapter->lastPlacement(), c.adapter->lastPlacement()) && a.adapter->lastPlacement().mode == PlacementMode::PLACED);
    }
}

// ---- m13 - hazard-only ------------------------------------------------------------------------------------------------
// A VALID required source that is blind (every sector UNKNOWN): with it, nothing but the Python source can say anything.
class BlindSensor final : public ISensorProvider {
public:
    explicit BlindSensor(std::string id) : id_(std::move(id)) {}
    const std::string& id() const override { return id_; }
    SensorObservation snapshot(SteadyTime now) override {
        SensorObservation o;
        o.source_id = id_;
        o.validity = Validity::VALID;
        o.confidence = 0.9;
        o.acquired_at = now;
        return o;
    }

private:
    std::string id_;
};

void m13_hazardOnly() {
    header("m13: hazard-only - a BODY observation never makes a sector FREE_VERIFIED or sets a free range (placed, fallback, VALID, STALE, empty)");
    const std::vector<PerceivedObstacle> mixed = {ob(0.0, 5.0, 0.1), ob(0.9, 2.0, 0.0), ob(-0.7, 2.5, 0.05), ob(kPi, 1.0, 0.0), ob(1.7, 3.0, 0.5)};
    {
        AdapterBed b;
        b.standardHistory();
        b.accept(b.body(tMs(99700), 100.0, mixed));
        SensorObservation o = b.observe(b.context({0.4, 0.0}, 0.0));
        check("placed (VALID): no sector is FREE_VERIFIED and none has a free range; AHEAD, LEFT and RIGHT carry hazards",
              b.adapter->lastPlacement().mode == PlacementMode::PLACED && hazardOnly(o) && o.sectors[0].state == SectorState::OCCUPIED
              && o.sectors[1].state == SectorState::OCCUPIED && o.sectors[2].state == SectorState::OCCUPIED && o.time_terms_included);
    }
    {
        AdapterBed b;
        b.sample(99000, -0.7, 0.0);
        b.sample(99100, -0.6, 0.0);
        b.accept(b.body(tMs(99000), 100.0, mixed));   // age 1.0 + 0.1 = 1.1 s: STALE
        SensorObservation o = b.observe(b.context({0.4, 0.0}, 0.0));
        check("placed (STALE, age 1.1 s): still hazards, still no free space",
              o.validity == Validity::STALE && b.adapter->lastPlacement().mode == PlacementMode::PLACED && hazardOnly(o) && o.sectors[0].state == SectorState::OCCUPIED);
    }
    {
        AdapterBed b;
        b.standardHistory();
        b.accept(b.body(tMs(99700), 100.0, mixed));
        RobotContext c = b.context({0.4, 0.0}, 0.0);
        c.history = nullptr;
        SensorObservation o = b.observe(c);
        check("fallback (NO_HISTORY): all three sectors vetoed, none FREE, no free range",
              b.adapter->lastPlacement().mode == PlacementMode::FALLBACK && hazardOnly(o) && o.sectors[0].state == SectorState::OCCUPIED
              && o.sectors[1].state == SectorState::OCCUPIED && o.sectors[2].state == SectorState::OCCUPIED && !o.time_terms_included);
    }
    {
        // Through LocalPerception with a BLIND required source: the Python hazards stand and nothing becomes free, nothing is new evidence.
        AdapterBed b;
        b.standardHistory();
        b.accept(b.body(tMs(99700), 100.0, mixed));
        BlindSensor blind("blind");
        LocalPerception p(PerceptionConfig{}, {{&blind, SourceRole::REQUIRED_FOR_SAFETY}, {b.adapter.get(), SourceRole::SUPPLEMENTARY}});
        p.setRobotContext(b.context({0.4, 0.0}, 0.0));
        LocalPerceptionState f = p.update(b.now());
        bool noFree = true, noEvidence = true;
        for (const FusedSector& s : f.sectors) {
            noFree = noFree && s.state != SectorState::FREE_VERIFIED && !s.free_m;
            noEvidence = noEvidence && !s.new_evidence;
        }
        check("fused with a blind required source: the Python hazards stand (AHEAD, LEFT, RIGHT OCCUPIED), no sector is FREE_VERIFIED, no free_m, and a hazard-only source never supplies new_evidence",
              f.required_valid && occupiedIn(f, Sector::AHEAD) && occupiedIn(f, Sector::LEFT) && occupiedIn(f, Sector::RIGHT) && noFree && noEvidence);
    }
    {
        // A capture with zero obstacles ("nothing seen") verifies nothing: every sector stays UNKNOWN.
        AdapterBed b;
        b.standardHistory();
        b.accept(b.body(tMs(99700), 100.0, {}));
        BlindSensor blind("blind");
        LocalPerception p(PerceptionConfig{}, {{&blind, SourceRole::REQUIRED_FOR_SAFETY}, {b.adapter.get(), SourceRole::SUPPLEMENTARY}});
        p.setRobotContext(b.context({0.4, 0.0}, 0.0));
        LocalPerceptionState f = p.update(b.now());
        bool allUnknown = true;
        for (const FusedSector& s : f.sectors) {
            allUnknown = allUnknown && s.state == SectorState::UNKNOWN && !s.free_m && !s.hazard_m && !s.new_evidence;
        }
        check("an empty BODY capture is placed as nothing and verifies nothing: every fused sector stays UNKNOWN (mode NONE)",
              allUnknown && b.adapter->lastPlacement().mode == PlacementMode::NONE && f.sources[1].validity == Validity::VALID);
    }
}

// ---- m14 - diagnostics and edge-triggered logging ---------------------------------------------------------------------
void m14_diagnosticsContents() {
    // Scenario (python oracle): P_T = (0, 0) psi 0 at T = 99.7 s, robot now (0.4, 0), H 0, delta 0.1, age 0.4, v_r 1.0, v_o 0.5.
    //   (a) r 5.0 theta 0 u_s 0.1 : world (5, 0)             range 4.6      bearing 0     AHEAD    reduction = bound 0.60
    //   (b) r 1.0 theta pi        : world (-1, 0)            range 1.4      bearing pi    SKIPPED  reduction = bound 0.38 (forward -1.4)
    //   (c) r 2.0 theta 0.9       : world (1.243219936541, 1.566653819255) range 1.779163862821 bearing 1.077034544181 LEFT 0.41
    //   fallback at age 0.4: reduction = u_s + 0.5*0.4 = 0.3 / 0.2 / 0.2, range = the sender's 5.0 / 1.0 / 2.0
    header("m14: lastPlacement() contents and the placement counters (NONE for no message, UNAVAILABLE and empty captures)");
    AdapterBed b;
    check("before any snapshot lastPlacement() is mode NONE with no obstacles",
          b.adapter->lastPlacement().mode == PlacementMode::NONE && b.adapter->lastPlacement().obstacles.empty());
    b.observe(b.context({0.4, 0.0}, 0.0));
    check("a snapshot with no message at all: mode NONE, no counter moves",
          b.adapter->lastPlacement().mode == PlacementMode::NONE && b.adapter->stats().snapshots == 1 && b.adapter->stats().placed_snapshots == 0
          && fallbackTotal(b.adapter->stats()) == 0);
    b.standardHistory();
    b.accept(b.body(tMs(99700), 100.0, {ob(0.0, 5.0, 0.1), ob(kPi, 1.0, 0.0), ob(0.9, 2.0, 0.0)}));
    b.observe(b.context({0.4, 0.0}, 0.0));
    PlacementDiagnostics d = b.adapter->lastPlacement();
    check("PLACED: three obstacles in the diagnostics", d.mode == PlacementMode::PLACED && d.obstacles.size() == 3);
    if (d.obstacles.size() == 3) {
        const ObstaclePlacement& a = d.obstacles[0];
        const ObstaclePlacement& s = d.obstacles[1];
        const ObstaclePlacement& c = d.obstacles[2];
        check("(a) world (5, 0), range 4.6, bearing 0, AHEAD, reduction = bound = 0.60, kept",
              nearly(a.world.x, 5.0) && nearly(a.world.y, 0.0) && nearly(a.range_m, 4.6) && nearly(a.bearing_rad, 0.0) && a.sector == Sector::AHEAD
              && !a.skipped_behind && !a.retained_behind && nearly(a.range_reduction_m, 0.6, 1e-9) && nearly(a.spatial_bound_m, 0.6, 1e-9));
        check("(b) world (-1, 0), range 1.4, bearing pi, skipped as behind (forward -1.4 + bound 0.38 < 0), reduction = bound = 0.38",
              nearly(s.world.x, -1.0) && nearly(s.world.y, 0.0) && nearly(s.range_m, 1.4) && nearly(std::fabs(s.bearing_rad), kPi) && s.skipped_behind && !s.retained_behind
              && nearly(s.range_reduction_m, 0.38, 1e-9) && nearly(s.spatial_bound_m, 0.38, 1e-9));
        check("(c) world (1.243219936541, 1.566653819255), range 1.779163862821, bearing 1.077034544181, LEFT, reduction = bound = 0.41",
              nearly(c.world.x, 1.243219936541, 1e-9) && nearly(c.world.y, 1.566653819255, 1e-9) && nearly(c.range_m, 1.779163862821, 1e-9)
              && nearly(c.bearing_rad, 1.077034544181, 1e-9) && c.sector == Sector::LEFT && !c.skipped_behind && !c.retained_behind
              && nearly(c.range_reduction_m, 0.41, 1e-9) && nearly(c.spatial_bound_m, 0.41, 1e-9));
    }
    AdapterStats st = b.adapter->stats();
    check("counters after the PLACED snapshot: placed_snapshots 1, placed_obstacles 2, behind_skipped 1, behind_retained 0, no fallback",
          st.placed_snapshots == 1 && st.placed_obstacles == 2 && st.behind_skipped == 1 && st.behind_retained == 0 && fallbackTotal(st) == 0 && st.fallback_obstacles == 0);

    RobotContext broken = b.context({0.4, 0.0}, 0.0);
    broken.history = nullptr;
    b.observe(broken);
    PlacementDiagnostics f = b.adapter->lastPlacement();
    check("FALLBACK (NO_HISTORY): mode, reason, and per obstacle the sender's range 5.0 / 1.0 / 2.0 with reduction 0.3 / 0.2 / 0.2 (u_s + v_o*age) and no placement fields",
          f.mode == PlacementMode::FALLBACK && f.reason == PlacementFallback::NO_HISTORY && f.obstacles.size() == 3
          && nearly(f.obstacles[0].range_m, 5.0) && nearly(f.obstacles[1].range_m, 1.0) && nearly(f.obstacles[2].range_m, 2.0)
          && nearly(f.obstacles[0].range_reduction_m, 0.3, 1e-9) && nearly(f.obstacles[1].range_reduction_m, 0.2, 1e-9) && nearly(f.obstacles[2].range_reduction_m, 0.2, 1e-9)
          && !f.obstacles[0].skipped_behind && !f.obstacles[1].retained_behind && f.obstacles[0].spatial_bound_m == 0.0);
    st = b.adapter->stats();
    check("counters after the FALLBACK snapshot: fallback_snapshots[NO_HISTORY] 1, fallback_obstacles 3, placed unchanged (1 / 2)",
          fallbackCount(st, PlacementFallback::NO_HISTORY) == 1 && fallbackTotal(st) == 1 && st.fallback_obstacles == 3 && st.placed_snapshots == 1 && st.placed_obstacles == 2);

    AdapterStats before = b.adapter->stats();
    b.advance(2.0);   // the capture is 2.4 s old: UNAVAILABLE
    b.observe(b.context({0.4, 0.0}, 0.0));
    AdapterStats afterUnavailable = b.adapter->stats();
    check("UNAVAILABLE: mode NONE, no obstacles, and none of the placement counters moves (only `snapshots`)",
          b.adapter->lastPlacement().mode == PlacementMode::NONE && b.adapter->lastPlacement().obstacles.empty() && afterUnavailable.snapshots == before.snapshots + 1
          && afterUnavailable.placed_snapshots == before.placed_snapshots && fallbackTotal(afterUnavailable) == fallbackTotal(before)
          && afterUnavailable.placed_obstacles == before.placed_obstacles && afterUnavailable.fallback_obstacles == before.fallback_obstacles
          && afterUnavailable.behind_skipped == before.behind_skipped);
    b.sample(102000, 1.0, 0.0);
    b.accept(b.body(tMs(102000), 0.0, {}));   // an empty capture
    b.observe(b.context({1.0, 0.0}, 0.0));
    AdapterStats afterEmpty = b.adapter->stats();
    check("a message with zero obstacles: mode NONE and none of the placement counters moves",
          b.adapter->lastPlacement().mode == PlacementMode::NONE && afterEmpty.snapshots == afterUnavailable.snapshots + 1
          && afterEmpty.placed_snapshots == afterUnavailable.placed_snapshots && fallbackTotal(afterEmpty) == fallbackTotal(afterUnavailable));
}

enum class Tick { PLACED, NO_HISTORY, NO_REFERENCE, EMPTY_CAPTURE };

// 20 ticks of 0.2 s, one fresh capture per tick. A persistent fallback starts at tick 2 and lasts until tick 14: 2.0 s after its first
// tick (tick 12) it reaches python.unavailable_after_s.
void runLogTimeline(AdapterBed& b, std::vector<SensorObservation>& observations, std::vector<PlacementDiagnostics>& diagnostics) {
    std::vector<Tick> steps = {Tick::PLACED, Tick::PLACED, Tick::NO_HISTORY, Tick::NO_HISTORY};
    for (int i = 0; i < 11; ++i) {
        steps.push_back(Tick::NO_REFERENCE);
    }
    for (Tick t : {Tick::PLACED, Tick::PLACED, Tick::NO_HISTORY, Tick::EMPTY_CAPTURE, Tick::PLACED}) {
        steps.push_back(t);
    }
    for (Tick kind : steps) {
        b.advance(0.2);
        int64_t nowMs = nsOf(b.now()) / 1000000;
        double x = (nowMs - 100000) / 1000.0;
        b.sample(nowMs - 50, x - 0.05, 0.0, 0.0);   // the pose at this tick's capture time
        std::vector<PerceivedObstacle> obstacles;
        if (kind != Tick::EMPTY_CAPTURE) {
            obstacles.push_back(ob(0.0, 5.0, 0.1));
        }
        b.accept(b.body(tMs(nowMs - 50), 20.0, obstacles));
        RobotContext c = b.context({x, 0.0}, 0.0);
        if (kind == Tick::NO_HISTORY) {
            c.history = nullptr;
        } else if (kind == Tick::NO_REFERENCE) {
            c.reference_heading_rad.reset();
            c.body_yaw_rad.reset();
        }
        observations.push_back(b.observe(c));
        diagnostics.push_back(b.adapter->lastPlacement());
    }
}

void m14_logging() {
    header("m14: edge-triggered logging - one line per change, one escalation per episode, one on recovery, never one per tick; identical readings with and without a sink");
    AdapterBed withSink(bodyConfig(), true);
    AdapterBed withoutSink(bodyConfig(), false);
    std::vector<SensorObservation> obsA, obsB;
    std::vector<PlacementDiagnostics> diagA, diagB;
    runLogTimeline(withSink, obsA, diagA);
    runLogTimeline(withoutSink, obsB, diagB);

    bool modes = diagA.size() == 20;
    for (size_t i = 0; modes && i < diagA.size(); ++i) {
        PlacementMode expected = (i <= 1 || i == 15 || i == 16 || i == 19) ? PlacementMode::PLACED : (i == 18 ? PlacementMode::NONE : PlacementMode::FALLBACK);
        modes = modes && diagA[i].mode == expected;
    }
    check("the timeline does what it says: PLACED, PLACED, FALLBACK x13 (NO_HISTORY x2, NO_REFERENCE x11), PLACED x2, FALLBACK, NONE (empty capture), PLACED", modes);

    const std::vector<std::string> expected = {
        "[python] placement fallback: NO_HISTORY",
        "[python] placement fallback: NO_REFERENCE",
        "[python] placement fallback persists: NO_REFERENCE for 2.0 s - all sectors vetoed while frames keep arriving",
        "[python] placement restored",
        "[python] placement fallback: NO_HISTORY",
    };
    std::string got;
    for (const std::string& l : withSink.logs) {
        got += "\n      " + l;
    }
    check("the edge-triggered lines, exactly these 5 in this order (2 fallback ticks -> one line; a reason change -> one line; the episode reaching unavailable_after_s "
          "-> exactly one escalation; recovery -> one line; an empty capture ends an episode silently; no line per tick):" + got, withSink.logs == expected);
    int persists = 0;
    for (const std::string& l : withSink.logs) {
        if (l.find("persists") != std::string::npos) {
            ++persists;
        }
    }
    check("exactly one escalation line although the fallback went on for 2 more ticks after it", persists == 1);

    bool identical = obsA.size() == obsB.size();
    for (size_t i = 0; identical && i < obsA.size(); ++i) {
        identical = sameSectors(obsA[i], obsB[i], 0.0) && obsA[i].validity == obsB[i].validity && obsA[i].time_terms_included == obsB[i].time_terms_included
                    && sameDiagnostics(diagA[i], diagB[i], 0.0);
    }
    check("the SectorReadings (and the diagnostics) of all 20 snapshots are bit-identical with and without a sink; the sink-less adapter wrote nothing",
          identical && withoutSink.logs.empty());

    AdapterBed quiet(bodyConfig(), true);
    quiet.standardHistory();
    quiet.accept(quiet.body(tMs(99700), 100.0, {ob(0.0, 5.0, 0.1)}));
    for (int i = 0; i < 6; ++i) {
        quiet.observe(quiet.context({0.4, 0.0}, 0.0));
    }
    check("no lines when every snapshot is PLACED (6 snapshots)", quiet.logs.empty() && quiet.adapter->stats().placed_snapshots == 6);
}

// ---- m15 - concurrency (the binary is also built under ThreadSanitizer) -----------------------------------------------------
struct ReaderResult {
    bool monotonic = true;
    bool bounded = true;
    long reads = 0;
};

void m15_concurrency() {
    header("m15: offer() at full speed against a snapshot loop whose context and history change, plus a thread reading stats() and lastPlacement() (TSAN; watchdog 60 s)");
    AdapterBed b;
    const int kMessages = 20000;
    std::atomic<bool> done{false};
    int summaries = 0, oversized = 0;
    auto producer = std::async(std::launch::async, [&] {
        uint64_t seq = 0;
        for (int i = 0; i < kMessages; ++i) {
            ++seq;
            std::vector<PerceivedObstacle> obstacles;
            for (int k = 0; k < 1 + i % 3; ++k) {
                obstacles.push_back(ob(((i + k) % 7 - 3) * 0.3, 1.0 + (i + k) % 5, 0.05, 0.8));
            }
            bool summary = i % 17 == 0;
            bool oversize = !summary && i % 23 == 0;
            if (oversize) {
                obstacles.assign(65, ob(0.0, 2.0, 0.0, 0.8));
            }
            PerceptionMessage m = b.body(plusSeconds(b.clock.now(), -0.02), 20.0, obstacles);
            m.sequence = seq;
            m.frame_id = seq;
            if (summary) {
                m.sector_summary.emplace();
                ++summaries;
            }
            if (oversize) {
                ++oversized;
            }
            b.adapter->offer(m);
        }
        done.store(true);
        return true;
    });
    auto consumer = std::async(std::launch::async, [&] {   // the control thread: clock, history, context, snapshot
        int iterations = 0;
        double x = 0.0;
        while (!done.load()) {
            b.clock.advance(0.0005);
            SteadyTime now = b.clock.now();
            x += 0.0005;
            b.history.record(PoseSample{now, {x, 0.0}, iterations % 5 == 0 ? std::optional<double>() : std::optional<double>(0.0)});   // some samples carry no yaw
            RobotContext c = b.context({x, 0.0}, 0.0);
            switch (iterations % 6) {
                case 1: c.history = nullptr; break;
                case 2: c.reference_heading_rad.reset(); c.body_yaw_rad.reset(); break;
                case 3: c.now = plusSeconds(now, -0.0005); break;   // a stale context
                default: break;
            }
            b.adapter->setRobotContext(c);
            b.adapter->snapshot(now);
            ++iterations;
        }
        return iterations;
    });
    auto reader = std::async(std::launch::async, [&] {
        ReaderResult r;
        uint64_t lastOffered = 0, lastSnapshots = 0, lastPlaced = 0;
        while (!done.load()) {
            AdapterStats s = b.adapter->stats();
            PlacementDiagnostics d = b.adapter->lastPlacement();
            PoseLookup l = b.history.poseAt(b.clock.now());   // the history's reads are thread-safe from a third thread too
            (void)l;
            r.monotonic = r.monotonic && s.offered >= lastOffered && s.snapshots >= lastSnapshots && s.placed_snapshots >= lastPlaced;
            r.bounded = r.bounded && d.obstacles.size() <= 64;
            lastOffered = s.offered;
            lastSnapshots = s.snapshots;
            lastPlaced = s.placed_snapshots;
            ++r.reads;
        }
        return r;
    });
    auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(60);
    bool finished = producer.wait_until(deadline) == std::future_status::ready && consumer.wait_until(deadline) == std::future_status::ready
                    && reader.wait_until(deadline) == std::future_status::ready;
    check("watchdog: the offer thread, the snapshot loop and the reader finished within 60 s", finished);
    if (!finished) {
        std::cout << "  (aborting: a thread is stuck)" << std::endl;
        std::exit(1);
    }
    producer.get();
    int iterations = consumer.get();
    ReaderResult rr = reader.get();
    AdapterStats st = b.adapter->stats();
    check("every message accounted for: offered " + std::to_string(st.offered) + " = accepted " + std::to_string(st.accepted) + " + rejected " + std::to_string(st.rejectedTotal())
          + " (BODY_WITH_SECTOR_SUMMARY " + std::to_string(rejectedCount(st, RejectReason::BODY_WITH_SECTOR_SUMMARY)) + ", TOO_MANY_OBSTACLES "
          + std::to_string(rejectedCount(st, RejectReason::TOO_MANY_OBSTACLES)) + ")",
          st.offered == static_cast<uint64_t>(kMessages) && st.accepted + st.rejectedTotal() == st.offered
          && rejectedCount(st, RejectReason::BODY_WITH_SECTOR_SUMMARY) == static_cast<uint64_t>(summaries)
          && rejectedCount(st, RejectReason::TOO_MANY_OBSTACLES) == static_cast<uint64_t>(oversized)
          && st.rejectedTotal() == static_cast<uint64_t>(summaries + oversized));
    uint64_t usable = st.placed_snapshots + fallbackTotal(st);
    check("the placement counters are consistent over " + std::to_string(iterations) + " snapshots: placed " + std::to_string(st.placed_snapshots) + " + fallback "
          + std::to_string(fallbackTotal(st)) + " <= snapshots " + std::to_string(st.snapshots) + "; both paths ran (placed > 0, fallback > 0, at least 3 different reasons)",
          st.snapshots == static_cast<uint64_t>(iterations) && usable <= st.snapshots && st.placed_snapshots > 0 && fallbackTotal(st) > 0
          && (fallbackCount(st, PlacementFallback::NO_HISTORY) > 0) + (fallbackCount(st, PlacementFallback::NO_CONTEXT) > 0)
                     + (fallbackCount(st, PlacementFallback::NO_REFERENCE) > 0) + (fallbackCount(st, PlacementFallback::NO_YAW) > 0) >= 3);
    check("the reader (" + std::to_string(rr.reads) + " reads) saw only non-decreasing counters and never more than 64 obstacles in the diagnostics: memory stays bounded",
          rr.monotonic && rr.bounded && b.adapter->lastPlacement().obstacles.size() <= 64);
}

// ===============================================================================================================
// P4 - behaviour through ControlCore (scripted offers, no network)
// ===============================================================================================================
//
// ControlCore + SimulatedMotionBackend + a scripted "direct" source (REQUIRED_FOR_SAFETY: clear to 8 m, confidence 0.9, except for the
// windows a test switches on) + the Python adapter (SUPPLEMENTARY) + a ManualClock. Remember F4: the pose history LEADS the clock by one
// control period in the simulation, so with exactly periodic ticks poseAt(now - k*period) is an exact sample and TOO_NEW does not occur;
// a LATE tick can produce it (m20b). Tick k runs at clock 100.0 + 0.2*k; the robot is at x = 0.2*(k-1) at the start of tick k while it
// cruises at 1.0 m/s along +x. Every expected number below is a literal from the python oracle (oracle_p4: math only).

class DirectSensor final : public ISensorProvider {
public:
    const std::string& id() const override { return id_; }
    SensorObservation snapshot(SteadyTime now) override {
        SensorObservation o = clearObservation(now);
        o.source_id = id_;
        if (ahead_hazard_m) {
            SectorReading r;
            r.state = SectorState::OCCUPIED;
            r.hazard_range_m = *ahead_hazard_m;
            r.free_range_m = *ahead_hazard_m;   // free up to the hazard
            r.range_uncertainty_m = 0.0;
            r.confidence = 0.9;
            o.sectors[index(Sector::AHEAD)] = r;
        }
        return o;
    }
    std::optional<double> ahead_hazard_m;   // window: the required sensor sees a hazard AHEAD

private:
    std::string id_ = "direct";
};

RobotConfig coreConfig() {
    RobotConfig c;
    c.python.time_mode = PerceptionTimeMode::SHARED_CLOCK;
    c.python.body_frame_enabled = true;
    c.python.obstacle_speed_bound_mps = 0.5;   // v_r (the compensation speed) stays 1.0: v_r != v_o
    return c;
}

struct CoreBed {
    RobotConfig cfg;
    ManualClock clock;
    SimulatedMotionBackend motion;
    CommandMailbox mailbox;
    TelemetryChannel telemetry;
    DirectSensor direct;
    PythonPerceptionAdapter adapter;
    LocalPerception perception;
    ControlCore core;
    std::vector<std::string> logs;
    uint64_t seq = 0;
    int64_t nextId = 0;

    explicit CoreBed(RobotConfig c = coreConfig())
        : cfg(std::move(c)),
          motion(cfg.motion),
          adapter(cfg.python, cfg.nav.robot_half_width_m + cfg.nav.clearance_margin_m, clock),
          perception(cfg.perception, {{&direct, SourceRole::REQUIRED_FOR_SAFETY}, {&adapter, SourceRole::SUPPLEMENTARY}}),
          core(cfg, clock, motion, mailbox, perception, nullptr, telemetry, [this](const std::string& line) { logs.push_back(line); }) {
        clock.advance(100.0);
    }

    SteadyTime now() const { return clock.now(); }
    void advance() { clock.advance(cfg.control_period_s); }   // the next tick instant
    void tick() { core.tick(); }
    void step() {
        advance();
        tick();
    }
    void goTo(Point p, double speed = 1.0) { mailbox.post(JavaCommand{JavaCommandType::REROUTE, ++nextId, speed, p}); }
    Point pos() const { return motion.pose().position; }
    TelemetrySnapshot tel() const { return *telemetry.latest(); }

    PerceptionMessage frame(SteadyTime capture, double uncertaintyMs, std::vector<PerceivedObstacle> obstacles) const {
        PerceptionMessage m;
        m.schema_version = 1;
        m.robot_id = "robot-1";
        m.session_id = "s";
        m.sequence = seq + 1;
        m.frame_id = seq + 1;
        m.source_id = "py-body";
        m.frame = "BODY";
        m.clock_domain = kSharedDomain;
        m.capture_time_ns = nsOf(capture);
        m.capture_uncertainty_ms = uncertaintyMs;
        m.obstacles = std::move(obstacles);
        return m;
    }
    bool offer(const PerceptionMessage& m) {
        if (adapter.offer(m)) {
            return false;
        }
        seq = m.sequence;
        return true;
    }
    // The sender's own view of a static world point: range and bearing in the body frame at the capture instant, from the pose it had then.
    PerceivedObstacle seen(Point world, SteadyTime capture, double uncertainty = 0.0, double confidence = 0.8) const {
        PoseLookup at = core.poseAt(capture);
        double yaw = at.pose.body_yaw_rad.value_or(0.0);
        double dx = world.x - at.pose.position.x;
        double dy = world.y - at.pose.position.y;
        return ob(std::atan2(dy, dx) - yaw, std::hypot(dx, dy), uncertainty, confidence);
    }
};

void m16_translation() {
    header("m16: translation between capture and consumption - the obstacle is static, the robot moved between the capture and now");
    {   // Row T and a constant world point: W = (5, 0) seen 0.4 s ago from the pose then, ten consecutive frames from different poses.
        CoreBed b;
        b.goTo({100.0, 0.0});
        b.step();
        b.step();   // two full-speed ticks: the robot is at x = 0.4 at the start of tick 3 and was at x = 0 at tick 1
        const Point w{5.0, 0.0};
        double maxWorldError = 0.0, maxRangeError = 0.0;
        double firstX = -1.0, lastX = -1.0;
        bool placed = true, rowT = false, historyOk = true;
        std::string positions;
        for (int k = 3; k <= 12; ++k) {
            b.advance();
            SteadyTime t = plusSeconds(b.now(), -0.4);
            if (k <= 8) {   // still cruising at 1.0 m/s: the pose history must agree with the analytic trajectory x(T) = 0.2*(k-1) - 0.4
                PoseLookup at = b.core.poseAt(t);
                historyOk = historyOk && at.status == PoseLookupStatus::OK_EXACT && nearly(at.pose.position.x, 0.2 * (k - 1) - 0.4, 1e-12);
            }
            b.offer(b.frame(t, 0.0, {b.seen(w, t)}));
            Point before = b.pos();   // the pose navigation uses this tick
            b.tick();
            PlacementDiagnostics d = b.adapter.lastPlacement();
            if (d.mode != PlacementMode::PLACED || d.obstacles.size() != 1) {
                placed = false;
                continue;
            }
            maxWorldError = std::max(maxWorldError, std::hypot(d.obstacles[0].world.x - w.x, d.obstacles[0].world.y - w.y));
            maxRangeError = std::max(maxRangeError, std::fabs(d.obstacles[0].range_m - std::hypot(w.x - before.x, w.y - before.y)));
            if (k == 3) {
                firstX = before.x;
                // Appendix A row T: W = (5, 0) seen from P_T = (0, 0) (r 5, theta 0), the robot now at (0.4, 0), H 0 -> range 4.6, bearing 0, AHEAD
                rowT = nearly(before.x, 0.4, 1e-12) && nearly(d.obstacles[0].range_m, 4.6, 1e-9) && nearly(d.obstacles[0].bearing_rad, 0.0, 1e-9)
                       && d.obstacles[0].sector == Sector::AHEAD;
            }
            lastX = before.x;
            positions += " " + num(before.x, 2);
        }
        check("the pose history agrees with the analytic trajectory x(T) = 0.2*(k - 1) - 0.4 for the six cruising frames (ticks 3..8): the capture pose is where the robot really was", historyOk);
        check("row T at tick 3: the robot at x 0.4 sees W = (5, 0) (r 5 theta 0 from P_T = (0, 0)) at range 4.6, bearing 0, AHEAD: the range shrank by exactly the displacement", rowT);
        check("ten consecutive frames from different poses (robot x:" + positions + "): every one PLACED", placed);
        check("the placed world point is constant: largest distance from W = (5, 0) " + num(maxWorldError, 12) + " (tolerance 1e-9)", maxWorldError < 1e-9 && placed);
        check("the placed range equals |W - P_now| for every frame (largest error " + num(maxRangeError, 12) + ") and the robot did move between the first and the last frame ("
              + num(firstX, 2) + " -> " + num(lastX, 2) + ")", maxRangeError < 1e-9 && lastX > firstX + 1.0);
    }
    {   // Row B (the robot has driven past): W = (5, 1) beside the path. Per tick (python oracle, u_s 0, delta 0, age 0.4):
        //   ticks 3..25 placed LEFT, tick 26 exactly abeam (bearing +pi/2: placed or retained), tick 27 RETAINED, ticks 28..40 skipped as behind.
        CoreBed b;
        b.goTo({100.0, 0.0});
        b.step();
        b.step();
        const Point w{5.0, 1.0};
        const std::string expected = "PPPPPPPPPPPPPPPPPPPPPPP?RSSSSSSSSSSSSS";   // ticks 3..40
        std::string got;
        bool sectorsOk = true, cruising = true;
        double xAt27 = 0.0, rangeAt27 = 0.0, boundAt27 = 0.0, bearingAt27 = 0.0;
        double rangeAt31 = 0.0, bearingAt31 = 0.0;
        bool skippedAt31 = false;
        for (int k = 3; k <= 40; ++k) {
            b.advance();
            SteadyTime t = plusSeconds(b.now(), -0.4);
            // The sender knows where it was: x(T) = 0.2*(k-1) - 0.4 at constant speed along +x (analytic: independent of the pose history), body yaw 0.
            Point pT{0.2 * (k - 1) - 0.4, 0.0};
            b.offer(b.frame(t, 0.0, {ob(std::atan2(w.y - pT.y, w.x - pT.x), std::hypot(w.x - pT.x, w.y - pT.y), 0.0, 0.8)}));
            Point before = b.pos();
            b.tick();
            PlacementDiagnostics d = b.adapter.lastPlacement();
            char c = '!';
            if (d.mode == PlacementMode::PLACED && d.obstacles.size() == 1) {
                const ObstaclePlacement& o = d.obstacles[0];
                c = o.skipped_behind ? 'S' : (o.retained_behind ? 'R' : 'P');
                if (!o.skipped_behind && o.sector != Sector::LEFT) {
                    sectorsOk = false;
                }
                if (k == 27) {
                    xAt27 = before.x;
                    rangeAt27 = o.range_m;
                    boundAt27 = o.spatial_bound_m;
                    bearingAt27 = o.bearing_rad;
                }
                if (k == 31) {
                    rangeAt31 = o.range_m;
                    bearingAt31 = o.bearing_rad;
                    skippedAt31 = o.skipped_behind;
                }
            }
            cruising = cruising && b.core.lastNav().state == NavState::TRACKING_WAYPOINT && nearly(b.core.lastSafety().speed_mps, 1.0, 1e-12);
            got += c;
        }
        bool match = got.size() == expected.size();
        for (size_t i = 0; match && i < expected.size(); ++i) {
            match = expected[i] == '?' ? (got[i] == 'P' || got[i] == 'R') : expected[i] == got[i];
        }
        check("an obstacle beside the path (W = (5, 1)) over ticks 3..40, P placed / R retained / S skipped: expected " + expected + " got " + got, match);
        check("every non-skipped frame classifies the obstacle LEFT (lateral 1.0 - bound 0.28 > 0.45), and a LEFT hazard never slows the robot: TRACKING_WAYPOINT at 1.0 m/s throughout",
              sectorsOk && cruising);
        check("tick 27 (x_now " + num(xAt27, 1) + "): RETAINED - range 1.019803902719, bearing 1.768191886645 (> pi/2), bound 0.280594117082 (python), forward -0.2",
              nearly(xAt27, 5.2, 1e-9) && nearly(rangeAt27, 1.019803902719, 1e-9) && nearly(bearingAt27, 1.768191886645, 1e-9) && nearly(boundAt27, 0.280594117082, 1e-9));
        check("tick 31 (the robot 1.0 m past): SKIPPED as behind - range 1.414213562373, bearing 2.356194490192, forward -1.0 + bound 0.285 < 0 (the bound is below 1.0)",
              skippedAt31 && nearly(rangeAt31, 1.414213562373, 1e-9) && nearly(bearingAt31, 2.356194490192, 1e-9));
        AdapterStats st = b.adapter.stats();
        check("counters: behind_skipped 13 (ticks 28..40), behind_retained 1 or 2 (tick 27, maybe the abeam tick 26), the rest placed",
              st.behind_skipped == 13 && (st.behind_retained == 1 || st.behind_retained == 2) && st.placed_snapshots == 38);
    }
    {   // Companion row B2: an obstacle ON the axis, just behind the robot, whose bound reaches the forward half-plane: RETAINED and it vetoes.
        // The robot cruises; at tick 5 (x_now 0.8) a frame captured 0.4 s ago (P_T = (0.4, 0)) reports an obstacle 0.3 m ahead of P_T: W = (0.7, 0),
        // range_now 0.1, bearing pi, forward -0.1; bound = 0 + 0.05 + 0.3*0.03 + 0 + 0.5*0.4 = 0.259 >= 0.1 -> retained, AHEAD, hazard_m max(0, 0.1 - 0.259) = 0.
        CoreBed b;
        b.goTo({100.0, 0.0});
        for (int k = 1; k <= 4; ++k) {
            b.step();
        }
        b.advance();
        SteadyTime t = plusSeconds(b.now(), -0.4);
        b.offer(b.frame(t, 0.0, {ob(0.0, 0.3, 0.0)}));
        b.tick();
        PlacementDiagnostics d = b.adapter.lastPlacement();
        bool ok = d.mode == PlacementMode::PLACED && d.obstacles.size() == 1;
        check("B2 through the core: W = (0.7, 0), range 0.1, bearing pi, bound 0.259 -> RETAINED and AHEAD (got "
              + (ok ? num(d.obstacles[0].range_m, 9) + " " + (d.obstacles[0].retained_behind ? "RETAINED" : "not retained") : std::string("-")) + ")",
              ok && nearly(d.obstacles[0].world.x, 0.7, 1e-9) && nearly(d.obstacles[0].world.y, 0.0, 1e-9) && nearly(d.obstacles[0].range_m, 0.1, 1e-9)
              && nearly(std::fabs(d.obstacles[0].bearing_rad), kPi, 1e-9) && d.obstacles[0].retained_behind && d.obstacles[0].sector == Sector::AHEAD
              && nearly(d.obstacles[0].spatial_bound_m, 0.259, 1e-9));
        check("... it vetoes: the AHEAD hazard is 0 (immediate), the safety latches LOCAL_STOP with PATH_BLOCKED and the robot stops",
              b.core.lastPerception().sectors[index(Sector::AHEAD)].state == SectorState::OCCUPIED && b.core.lastPerception().sectors[index(Sector::AHEAD)].hazard_m
              && nearly(*b.core.lastPerception().sectors[index(Sector::AHEAD)].hazard_m, 0.0, 1e-9) && b.core.lastSafety().status == SafetyStatus::LOCAL_STOP_LATCHED
              && b.core.lastSafety().stop_cause == LocalStopCause::PATH_BLOCKED && b.core.lastSafety().speed_mps == 0.0 && b.adapter.stats().behind_retained == 1);

        // The same frame with every uncertainty 0 (legacy rule): skipped as behind, the robot carries on.
        RobotConfig legacy = coreConfig();
        legacy.python.placement_position_uncertainty_m = 0.0;
        legacy.python.placement_yaw_uncertainty_rad = 0.0;
        legacy.python.obstacle_speed_bound_mps = 0.0;
        CoreBed l(legacy);
        l.goTo({100.0, 0.0});
        for (int k = 1; k <= 4; ++k) {
            l.step();
        }
        l.advance();
        SteadyTime tl = plusSeconds(l.now(), -0.4);
        l.offer(l.frame(tl, 0.0, {ob(0.0, 0.3, 0.0)}));
        l.tick();
        PlacementDiagnostics dl = l.adapter.lastPlacement();
        check("the same frame with u_pos, u_yaw and v_o all 0 (bound exactly 0) is skipped as behind (legacy) and the robot carries on at 1.0 m/s",
              dl.obstacles.size() == 1 && dl.obstacles[0].skipped_behind && dl.obstacles[0].spatial_bound_m == 0.0 && l.core.lastSafety().status == SafetyStatus::NORMAL
              && nearly(l.core.lastSafety().speed_mps, 1.0, 1e-12) && l.adapter.stats().behind_skipped == 1);
    }
}

struct AvoidResult {
    NavState state;
    double offset;
    Sector sector;
    SafetyStatus safety;
};

// Tick 3: the required sensor starts to see a hazard 1.5 m AHEAD; at the same instant a Python frame (when given) reports obstacles,
// captured at that instant from the same pose. Where does the local avoidance go?
AvoidResult avoidanceWith(RobotConfig cfg, const std::vector<PerceivedObstacle>& obstacles) {
    CoreBed b(std::move(cfg));
    b.goTo({100.0, 0.0});
    b.step();
    b.step();
    b.direct.ahead_hazard_m = 1.5;
    b.advance();
    if (!obstacles.empty()) {
        b.offer(b.frame(b.now(), 0.0, obstacles));
    }
    b.tick();
    return {b.core.lastNav().state, b.core.lastNav().offset_rad, b.core.lastNav().motion_sector, b.core.lastSafety().status};
}

const double kSixDegrees = 0.104719755120;   // python: math.radians(6): the smallest avoidance offset (NavConfig::candidate_offsets_deg)

void m17_bodyYawNotReference() {
    header("m17: body yaw != reference heading - the sectors follow the REFERENCE (the bearing to the waypoint); the commanded heading is used nowhere");
    RobotConfig cfg = coreConfig();
    cfg.motion.body_yaw_rad = kPi / 2.0;   // the base points along +y and translates along +x without rotating; the waypoint is along +x
    {
        CoreBed b(cfg);
        b.goTo({100.0, 0.0});
        b.advance();   // tick 1: R1, captured at the tick instant from the pose then: P_T = P_now = (0, 0), H = 0
        b.offer(b.frame(b.now(), 0.0, {ob(-0.1, 2.0, 0.0)}));
        b.tick();
        PlacementDiagnostics d1 = b.adapter.lastPlacement();
        b.advance();   // tick 2: R2, the robot is now at (0.2, 0), still H = 0
        b.offer(b.frame(b.now(), 0.0, {ob(-0.3, 2.0, 0.0)}));
        b.tick();
        PlacementDiagnostics d2 = b.adapter.lastPlacement();
        check("R1 (body yaw pi/2, theta -0.1, waypoint along +x): W = (0.199666833294, 1.990008330556), range 2.0, bearing 1.470796326795 -> LEFT, nearly straight ahead of the BODY (got "
              + (d1.obstacles.empty() ? std::string("-") : num(d1.obstacles[0].bearing_rad, 9) + " " + toString(d1.obstacles[0].sector)) + ")",
              d1.mode == PlacementMode::PLACED && d1.obstacles.size() == 1 && nearly(d1.obstacles[0].world.x, 0.199666833294, 1e-9) && nearly(d1.obstacles[0].world.y, 1.990008330556, 1e-9)
              && nearly(d1.obstacles[0].range_m, 2.0, 1e-9) && nearly(d1.obstacles[0].bearing_rad, 1.470796326795, 1e-9) && d1.obstacles[0].sector == Sector::LEFT);
        check("R2 (theta -0.3, the robot at x 0.2): W = (0.791040413323, 1.910672978251), bearing 1.270796326795 -> LEFT (got "
              + (d2.obstacles.empty() ? std::string("-") : num(d2.obstacles[0].bearing_rad, 9) + " " + toString(d2.obstacles[0].sector)) + ")",
              d2.mode == PlacementMode::PLACED && d2.obstacles.size() == 1 && nearly(d2.obstacles[0].world.x, 0.791040413323, 1e-9) && nearly(d2.obstacles[0].world.y, 1.910672978251, 1e-9)
              && nearly(d2.obstacles[0].bearing_rad, 1.270796326795, 1e-9) && d2.obstacles[0].sector == Sector::LEFT);
        check("the commanded heading (0, along +x) is not the body yaw (pi/2): the telemetry reports the body yaw " + (b.tel().body_yaw_rad ? num(*b.tel().body_yaw_rad, 6) : std::string("-"))
              + " and the robot moved along +x while R1 and R2 landed LEFT of the path",
              b.tel().body_yaw_rad && nearly(*b.tel().body_yaw_rad, kPi / 2.0, 1e-12) && nearly(b.motion.pose().heading_rad, 0.0, 1e-12) && b.pos().x > 0.3);
    }
    {   // the LEFT hazard removes LEFT as an avoidance candidate: without it the preferred side (LEFT, +6 deg), with it RIGHT (-6 deg)
        AvoidResult base = avoidanceWith(cfg, {});
        AvoidResult withLeft = avoidanceWith(cfg, {ob(-0.1, 2.0, 0.0)});
        check("without a Python frame the avoidance goes LEFT (+6 deg, the preferred side) (got " + num(base.offset, 9) + " " + toString(base.sector) + ")",
              base.state == NavState::LOCAL_AVOIDANCE && nearly(base.offset, kSixDegrees, 1e-9) && base.sector == Sector::LEFT);
        check("with the R1 hazard in LEFT the avoidance goes RIGHT (-6 deg): LEFT is no longer a verified-free candidate (got " + num(withLeft.offset, 9) + " " + toString(withLeft.sector) + ")",
              withLeft.state == NavState::LOCAL_AVOIDANCE && nearly(withLeft.offset, -kSixDegrees, 1e-9) && withLeft.sector == Sector::RIGHT);
    }
    {   // The bearing of a frame placed while the robot is in avoidance (commanded heading = reference - 6 deg) still uses the REFERENCE heading.
        CoreBed b(cfg);
        b.goTo({100.0, 0.0});
        b.step();
        b.step();
        b.direct.ahead_hazard_m = 1.5;
        b.advance();   // tick 3: the avoidance starts (LEFT blocked by the first frame -> RIGHT, commanded heading -6 deg)
        b.offer(b.frame(b.now(), 0.0, {ob(-0.1, 2.0, 0.0)}));
        b.tick();
        b.advance();   // tick 4: in avoidance; a new frame from the pose now
        Point before = b.pos();
        b.offer(b.frame(b.now(), 0.0, {ob(-0.1, 2.0, 0.0)}));
        b.tick();
        PlacementDiagnostics d = b.adapter.lastPlacement();
        double reference = std::atan2(0.0 - before.y, 100.0 - before.x);   // the bearing to the waypoint (std::atan2, not the code under test)
        double expected = (kPi / 2.0 - 0.1) - reference;                    // the obstacle's world direction relative to it
        check("during avoidance (commanded heading " + num(b.motion.pose().heading_rad, 6) + " = reference - 6 deg) the bearing is relative to the REFERENCE: expected " + num(expected, 9)
              + " (a defect using the commanded heading would be off by 0.1047) (got " + (d.obstacles.empty() ? std::string("-") : num(d.obstacles[0].bearing_rad, 9)) + ")",
              d.mode == PlacementMode::PLACED && d.obstacles.size() == 1 && nearly(d.obstacles[0].bearing_rad, expected, 1e-9) && b.core.lastNav().state == NavState::LOCAL_AVOIDANCE
              && std::fabs(b.motion.pose().heading_rad - reference) > 0.1);
    }
}

void m18_behaviour() {
    header("m18: behaviour - avoidance to the verified free side, a latched local stop visible in telemetry, release only by the existing rule");
    // Frames captured at the tick instant from the current pose (age 0, delta 0): reduction = bound = u_s + 0.05 + r*0.03 (python):
    //   (a) r 1.5, u_s 0.1 -> 0.195 -> hazard_m 1.305      (b) r 1.0, u_s 0 -> 0.080 -> hazard_m 0.920
    // d_stop(1.0) = 0.2 + 0.5 + 0.35 = 1.05; vMax(1.305) = 1.196 >= 1.0 (no speed limit); the required clearance at 1.0 m/s is 1.5 m.
    {
        CoreBed b;
        b.goTo({100.0, 0.0});
        b.step();
        b.step();
        b.advance();
        b.offer(b.frame(b.now(), 0.0, {ob(0.0, 1.5, 0.1)}));
        b.tick();
        const FusedSector& ahead = b.core.lastPerception().sectors[index(Sector::AHEAD)];
        check("(a) a Python hazard AHEAD at fused hazard_m 1.305 (range_now 1.5 - 0.195) while the required source says clear: LOCAL_AVOIDANCE to the verified free side (LEFT, +6 deg), no stop (got hazard "
              + (ahead.hazard_m ? num(*ahead.hazard_m, 6) : std::string("-")) + ", " + toString(b.core.lastNav().state) + ")",
              ahead.state == SectorState::OCCUPIED && ahead.hazard_m && nearly(*ahead.hazard_m, 1.305, 1e-8) && b.core.lastNav().state == NavState::LOCAL_AVOIDANCE
              && nearly(b.core.lastNav().offset_rad, kSixDegrees, 1e-9) && b.core.lastNav().motion_sector == Sector::LEFT);
        check("(a) ... and no stop: safety NORMAL at 1.0 m/s (1.305 > d_stop 1.05), emergency_stop false in the telemetry",
              b.core.lastSafety().status == SafetyStatus::NORMAL && nearly(b.core.lastSafety().speed_mps, 1.0, 1e-12) && !b.core.lastSafety().local_stop_active
              && !b.tel().emergency_stop && b.tel().local_stop_cause == LocalStopCause::NONE);
    }
    {
        CoreBed b;
        b.goTo({100.0, 0.0});   // command id 1
        b.step();
        b.step();
        b.advance();
        b.offer(b.frame(b.now(), 0.0, {ob(0.0, 1.0, 0.0)}));
        b.tick();
        const FusedSector& ahead = b.core.lastPerception().sectors[index(Sector::AHEAD)];
        check("(b) a Python hazard AHEAD at fused hazard_m 0.92 (range_now 1.0 - 0.08) <= d_stop(1.0) = 1.05 while the robot moves at measured speed 1.0: a LATCHED local stop with PATH_BLOCKED (got hazard "
              + (ahead.hazard_m ? num(*ahead.hazard_m, 6) : std::string("-")) + ", d_stop " + num(b.core.lastSafety().d_stop_m, 6) + ")",
              ahead.hazard_m && nearly(*ahead.hazard_m, 0.92, 1e-8) && nearly(b.core.lastSafety().d_stop_m, 1.05, 1e-12) && b.core.lastSafety().status == SafetyStatus::LOCAL_STOP_LATCHED
              && b.core.lastSafety().stop_cause == LocalStopCause::PATH_BLOCKED && b.core.lastSafety().speed_mps == 0.0);
        TelemetrySnapshot t = b.tel();
        check("(b) ... visible in telemetry: emergency_stop true, local_stop_cause PATH_BLOCKED, active_command_id echo 1, nearest_obstacle_m 0.92",
              t.emergency_stop && t.local_stop_cause == LocalStopCause::PATH_BLOCKED && t.active_command_id == 1 && t.nearest_obstacle_m && nearly(*t.nearest_obstacle_m, 0.92, 1e-8)
              && t.safety_status == SafetyStatus::LOCAL_STOP_LATCHED);
        // (c) the hazard is removed: the next frames are empty. Release only by the existing rule (F16): 3 distinct new-evidence observations
        // of AHEAD from the direct sensor spanning release_hold_s 0.3 s - the same tick-by-tick as without any Python source.
        std::vector<SafetyStatus> statuses;
        for (int k = 4; k <= 6; ++k) {
            b.advance();
            b.offer(b.frame(b.now(), 0.0, {}));
            b.tick();
            statuses.push_back(b.core.lastSafety().status);
        }
        check("(c) hazard removed (empty frames): still latched after the 1st and the 2nd clear observation (0.0 s and 0.2 s held), released at the 3rd (0.4 s >= 0.3 s) - not early, not later",
              statuses.size() == 3 && statuses[0] == SafetyStatus::LOCAL_STOP_LATCHED && statuses[1] == SafetyStatus::LOCAL_STOP_LATCHED
              && statuses[2] != SafetyStatus::LOCAL_STOP_LATCHED && !b.core.lastSafety().local_stop_active && !b.tel().emergency_stop);
        check("(c) the release came from the existing rule (the direct sensor's 3 observations): the latch log line says so", [&] {
            for (const std::string& l : b.logs) {
                if (l.find("local stop released: 3 consecutive clear observations") != std::string::npos) {
                    return true;
                }
            }
            return false;
        }());
        check("(c) the Python source supplied no free-space evidence: the adapter never marked a sector free over this whole run (hazard-only), counters: one placed snapshot with its hazard (tick 3), then only empty captures",
              b.adapter.stats().placed_snapshots == 1 && b.adapter.stats().placed_obstacles == 1 && fallbackTotal(b.adapter.stats()) == 0);
    }
}

void m19_lateralHazards() {
    header("m19: a lateral Python hazard removes that side as an avoidance candidate (LEFT, and RIGHT symmetrically)");
    // Lateral 1.0 at r 2.0 (theta +-0.523598775598): bound 0.11, hazard_m 1.89 in LEFT / RIGHT (python).
    const double th = 0.523598775598;
    RobotConfig left = coreConfig();                     // preferred side LEFT
    RobotConfig right = coreConfig();
    right.nav.preferred_side = Sector::RIGHT;
    AvoidResult a = avoidanceWith(left, {});
    AvoidResult b = avoidanceWith(left, {ob(th, 2.0, 0.0)});
    AvoidResult c = avoidanceWith(right, {});
    AvoidResult d = avoidanceWith(right, {ob(-th, 2.0, 0.0)});
    AvoidResult e = avoidanceWith(left, {ob(th, 2.0, 0.0), ob(-th, 2.0, 0.0)});
    check("preferred LEFT, no Python frame: LEFT (+6 deg)", a.state == NavState::LOCAL_AVOIDANCE && nearly(a.offset, kSixDegrees, 1e-9) && a.sector == Sector::LEFT);
    check("preferred LEFT, a Python hazard in LEFT: RIGHT (-6 deg)", b.state == NavState::LOCAL_AVOIDANCE && nearly(b.offset, -kSixDegrees, 1e-9) && b.sector == Sector::RIGHT);
    check("preferred RIGHT, no Python frame: RIGHT (-6 deg)", c.state == NavState::LOCAL_AVOIDANCE && nearly(c.offset, -kSixDegrees, 1e-9) && c.sector == Sector::RIGHT);
    check("preferred RIGHT, a Python hazard in RIGHT: LEFT (+6 deg) - the symmetric case", d.state == NavState::LOCAL_AVOIDANCE && nearly(d.offset, kSixDegrees, 1e-9) && d.sector == Sector::LEFT);
    check("hazards in LEFT and RIGHT: no verified-free side is left, the navigation is BLOCKED and the safety holds the robot (TEMPORARY_BLOCK)",
          e.state == NavState::BLOCKED && e.safety == SafetyStatus::TEMPORARY_BLOCK);
}

void m20_timing() {
    header("m20: a hazard frame goes STALE at 0.5 s (still vetoes) and UNAVAILABLE at 2.0 s (ignored); silence alone never stops the robot");
    {   // an idle robot (no waypoint): the placed hazard AHEAD at r 6.0 is offered once at tick 1, then silence. age = 0.2 * (tick - 1).
        CoreBed b;
        b.advance();
        b.offer(b.frame(b.now(), 0.0, {ob(0.0, 6.0, 0.0)}));
        b.tick();
        std::string validity;
        bool vetoes = true, never = true;
        for (int k = 1; k <= 13; ++k) {
            if (k > 1) {
                b.step();
            }
            Validity v = b.core.lastPerception().sources[1].validity;
            validity += v == Validity::VALID ? 'V' : (v == Validity::STALE ? 'S' : 'U');
            bool occupied = b.core.lastPerception().sectors[index(Sector::AHEAD)].state == SectorState::OCCUPIED;
            vetoes = vetoes && (k <= 11 ? occupied : !occupied);   // veto through age 2.0 (k = 11), ignored from k = 12 (age 2.2)
            never = never && !b.tel().emergency_stop && b.core.lastSafety().status != SafetyStatus::LOCAL_STOP_LATCHED;
        }
        check("validity per tick (age 0, 0.2, 0.4 VALID; 0.6 .. 2.0 STALE; 2.2 and beyond UNAVAILABLE): expected VVVSSSSSSSSUU got " + validity, validity == "VVVSSSSSSSSUU");
        check("the AHEAD veto stands while VALID and while STALE (through age 2.0) and is gone once the message is UNAVAILABLE", vetoes);
        check("... and the hazard never stopped this robot (the idle robot's hazard stays far: 6.0 - 0.05 - 0.18 - 0.5*age)", never);
    }
    // A moving robot whose Python source falls silent after one frame (4 s of silence). Two frames that cannot reach the path within the lifecycle:
    // an EMPTY capture, and an obstacle 4.0 m to the right (r 5.0, theta -0.927295218002): its bound grows by v_o = 0.5 per second to 0.05 + 0.15 + 1.0 = 1.2,
    // so |lateral| - bound >= 2.8 > 0.45 whatever the age: RIGHT, never AHEAD (python).
    for (int variant = 0; variant < 2; ++variant) {
        CoreBed b;
        b.goTo({100.0, 0.0});
        b.advance();
        b.offer(b.frame(b.now(), 0.0, variant == 0 ? std::vector<PerceivedObstacle>{} : std::vector<PerceivedObstacle>{ob(-0.927295218002, 5.0, 0.0)}));
        b.tick();
        bool moving = true;
        std::string validity;
        for (int k = 2; k <= 20; ++k) {
            b.step();
            moving = moving && nearly(b.core.lastSafety().speed_mps, 1.0, 1e-12) && !b.core.lastSafety().local_stop_active && !b.tel().emergency_stop
                     && b.core.lastNav().state == NavState::TRACKING_WAYPOINT;
            Validity v = b.core.lastPerception().sources[1].validity;
            validity += v == Validity::VALID ? 'V' : (v == Validity::STALE ? 'S' : 'U');
        }
        check(std::string("the Python source falls silent after ") + (variant == 0 ? "an empty capture" : "a far obstacle (4.0 m to the side)") + " (VALID -> STALE -> UNAVAILABLE: " + validity
              + ") while the required source is healthy: the robot keeps cruising at 1.0 m/s, never stopped, never held",
              moving && validity.front() == 'V' && validity.find('S') != std::string::npos && validity.back() == 'U' && b.core.lastPerception().required_valid);
    }
    {   // The other side of the same lifecycle, derived from the ledger (python): an obstacle 1.0 m beside the path is not harmless forever. The bound of the
        // placed frame grows by v_o per second of age: bound(tick k) = 0.05 + 2.0*0.03 + 0.5*0.2*(k - 1) = 0.11 + 0.1*(k - 1). The obstacle (lateral 1.0) joins the
        // corridor (|lateral| - bound <= 0.45) at bound >= 0.55, i.e. from tick 6 (bound 0.61; tick 5 has 0.51); there the AHEAD hazard is range_now - bound = 1.239 - 0.61 = 0.629
        // <= d_stop(1.0) = 1.05 and the stop latches. The message is UNAVAILABLE from tick 12 (age 2.2 s); the existing release rule frees the robot at tick 14
        // (the 3rd clear observation). So the veto is bounded by the freshness lifecycle - and the silence itself never stopped anything.
        CoreBed b;
        b.goTo({100.0, 0.0});
        b.advance();
        b.offer(b.frame(b.now(), 0.0, {ob(-0.523598775598, 2.0, 0.0)}));
        b.tick();
        std::vector<Sector> sectorOf;
        std::vector<SafetyStatus> status;
        std::vector<double> bound;
        sectorOf.push_back(b.adapter.lastPlacement().obstacles.empty() ? Sector::AHEAD : b.adapter.lastPlacement().obstacles[0].sector);
        status.push_back(b.core.lastSafety().status);
        bound.push_back(b.adapter.lastPlacement().obstacles.empty() ? -1.0 : b.adapter.lastPlacement().obstacles[0].spatial_bound_m);
        for (int k = 2; k <= 16; ++k) {
            b.step();
            PlacementDiagnostics d = b.adapter.lastPlacement();
            sectorOf.push_back(d.obstacles.empty() ? Sector::AHEAD : d.obstacles[0].sector);
            status.push_back(b.core.lastSafety().status);
            bound.push_back(d.obstacles.empty() ? -1.0 : d.obstacles[0].spatial_bound_m);
        }
        bool bounds = true;
        for (int k = 1; k <= 11; ++k) {   // ticks 1..11 are placed (age <= 2.0 s)
            bounds = bounds && nearly(bound[k - 1], 0.11 + 0.1 * (k - 1), 1e-9);
        }
        check("a frame with an obstacle 1.0 m beside the path ages (python bound 0.11 + 0.1*(k-1) at tick k, up to 1.11 at tick 11): RIGHT through tick 5, AHEAD from tick 6 (bound 0.61 >= 0.55)",
              bounds && sectorOf[0] == Sector::RIGHT && sectorOf[4] == Sector::RIGHT && sectorOf[5] == Sector::AHEAD && sectorOf[10] == Sector::AHEAD);
        bool cruisingBefore = true;
        for (int k = 1; k <= 5; ++k) {
            cruisingBefore = cruisingBefore && status[k - 1] == SafetyStatus::NORMAL;
        }
        check("... the aging hazard stops the robot (LOCAL_STOP_LATCHED from tick 6: hazard 0.629 <= d_stop 1.05) while the message lives, and it cruised normally before",
              cruisingBefore && status[5] == SafetyStatus::LOCAL_STOP_LATCHED && status[6] == SafetyStatus::LOCAL_STOP_LATCHED && status[10] == SafetyStatus::LOCAL_STOP_LATCHED);
        check("... and the stop ends with the lifecycle: UNAVAILABLE from tick 12, still latched on ticks 12 and 13 (1st and 2nd clear observation), released on tick 14 (3rd) - never held longer",
              status[11] == SafetyStatus::LOCAL_STOP_LATCHED && status[12] == SafetyStatus::LOCAL_STOP_LATCHED && status[13] != SafetyStatus::LOCAL_STOP_LATCHED
              && status[14] != SafetyStatus::LOCAL_STOP_LATCHED && status[15] != SafetyStatus::LOCAL_STOP_LATCHED);
    }
    {   // a Python source that never sent anything
        CoreBed b;
        b.goTo({100.0, 0.0});
        bool moving = true;
        for (int k = 1; k <= 20; ++k) {
            b.step();
            moving = moving && nearly(b.core.lastSafety().speed_mps, 1.0, 1e-12) && b.core.lastPerception().sources[1].validity == Validity::UNAVAILABLE;
        }
        check("a Python source that never sent anything (UNAVAILABLE for 20 ticks) never stops the robot either", moving);
    }
}

void m20b_fallbackThroughTheCore() {
    header("m20b: a stalled loop - TOO_NEW on the first tick after the stall, GAP_TOO_LARGE afterwards, the veto never lapses, is bounded by the lifecycle, and the latch it causes is released by the existing rule");
    CoreBed b;
    b.goTo({100.0, 0.0});
    for (int k = 1; k <= 6; ++k) {
        b.step();   // tick 6 runs at 101.2 s; the newest history sample is 101.4 s (one period ahead of the last tick: F4)
    }
    b.clock.advance(0.7);   // the stall: no tick for 0.7 s (longer than max_gap_s 0.5 s); the clock reads 101.9 s
    // A frame captured INSIDE the gap (101.5 s: after the newest sample), received now (age 0.4 s): one obstacle AHEAD at 3.2 m, u_s 0.1.
    bool offered = b.offer(b.frame(tMs(101500), 0.0, {ob(0.0, 3.2, 0.1)}));
    // Tick n >= 7 runs at 100.7 + 0.2*n (tick 7 at 102.1 s); its age is 0.2*n - 0.8 and (python, fallback) hazard_m = 3.2 - (0.1 + 0.5*age) - age*1.0:
    //   tick 7 (age 0.6) 2.2 | 8 (0.8) 1.9 | 9 (1.0) 1.6 | 10 (1.2) 1.3 | 11 (1.4) 1.0 | 12 (1.6) 0.7 | 13 (1.8) 0.4 | 14 (2.0, STALE) 0.1 | 15 (2.2) UNAVAILABLE
    const double expectedHazard[] = {2.2, 1.9, 1.6, 1.3, 1.0, 0.7, 0.4, 0.1};
    std::vector<std::string> reasons;
    std::vector<Validity> validity;
    std::vector<bool> allThreeVetoed;
    std::vector<SafetyStatus> safety;
    std::vector<LocalStopCause> cause;
    std::vector<double> hazards;
    std::vector<LocalPerceptionState> fused;
    for (int n = 7; n <= 19; ++n) {
        b.step();
        PlacementDiagnostics d = b.adapter.lastPlacement();
        reasons.push_back(d.mode == PlacementMode::FALLBACK ? toString(d.reason) : toString(d.mode));
        const LocalPerceptionState& f = b.core.lastPerception();
        validity.push_back(f.sources[1].validity);
        allThreeVetoed.push_back(occupiedIn(f, Sector::AHEAD) && occupiedIn(f, Sector::LEFT) && occupiedIn(f, Sector::RIGHT));
        safety.push_back(b.core.lastSafety().status);
        cause.push_back(b.core.lastSafety().stop_cause);
        hazards.push_back(f.sectors[index(Sector::AHEAD)].hazard_m.value_or(-1.0));
        fused.push_back(f);
    }
    std::string reasonText;
    for (size_t i = 0; i < reasons.size(); ++i) {
        reasonText += " " + std::to_string(7 + i) + ":" + reasons[i];
    }
    std::cout << "  (observed fallback reasons per tick 7..19:" << reasonText << ")" << std::endl;   // reported, as the task asks
    check("the frame, captured inside the gap, was accepted", offered);
    check("the first tick after the stall is TOO_NEW (the newest sample is 101.4 s, one period after the last tick, not after the stall) and the next ones are GAP_TOO_LARGE "
          "(the samples 101.4 s and 102.3 s are 0.9 s apart, more than the 0.5 s the history may interpolate); observed:" + reasonText,
          reasons[0] == "TOO_NEW" && reasons[1] == "GAP_TOO_LARGE" && reasons[2] == "GAP_TOO_LARGE" && reasons[7] == "GAP_TOO_LARGE");
    bool vetoed = true, values = true;
    for (int i = 0; i < 8; ++i) {
        vetoed = vetoed && allThreeVetoed[i] && validity[i] == Validity::STALE;
        values = values && nearly(hazards[i], expectedHazard[i], 1e-8);
    }
    check("the veto never lapses, also at the TOO_NEW -> GAP_TOO_LARGE transition: AHEAD, LEFT and RIGHT vetoed on every tick 7..14 (the message is STALE throughout: age 0.6 .. 2.0)", vetoed);
    check("the veto shrinks with the lifecycle exactly as the ledger says: hazard_m 2.2, 1.9, 1.6, 1.3, 1.0, 0.7, 0.4, 0.1 on ticks 7..14 (robot motion and obstacle motion once each)", values);
    bool gone = true;
    for (int i = 8; i < 13; ++i) {   // ticks 15..19
        const LocalPerceptionState& f = fused[i];
        gone = gone && validity[i] == Validity::UNAVAILABLE && reasons[i] == "NONE" && f.required_valid;
        for (const FusedSector& s : f.sectors) {
            gone = gone && s.state == SectorState::FREE_VERIFIED && s.free_m && nearly(*s.free_m, 8.0, 1e-9) && !s.hazard_m;
        }
    }
    check("once the message passes unavailable_after_s (tick 15, age 2.2) the fused state is what the direct sensor alone says: all three sectors FREE_VERIFIED to 8.0 m, no hazard", gone);
    // The latch the veto caused. Tick 8 (hazard 1.9 <= the 2.0 trigger, every sector vetoed) is BLOCKED with no verified-free side: a temporary block, the robot stops;
    // at measured speed 0 the stopping distance is 0.35 m, so the veto latches when the hazard reaches 0.1 (tick 14); it is released by the existing rule: 3 new-evidence
    // observations of AHEAD from the direct sensor spanning 0.3 s after the hazard is gone: ticks 15, 16 (still latched), 17 (released).
    check("ticks 8..13: the vetoed robot is held by a TEMPORARY_BLOCK (PATH_BLOCKED), not yet latched (hazard 1.9 .. 0.4 > d_stop(0) = 0.35)",
          safety[1] == SafetyStatus::TEMPORARY_BLOCK && safety[2] == SafetyStatus::TEMPORARY_BLOCK && safety[3] == SafetyStatus::TEMPORARY_BLOCK && safety[4] == SafetyStatus::TEMPORARY_BLOCK
          && safety[5] == SafetyStatus::TEMPORARY_BLOCK && safety[6] == SafetyStatus::TEMPORARY_BLOCK && cause[1] == LocalStopCause::PATH_BLOCKED);
    check("tick 14 (hazard 0.1 <= 0.35): the veto latches LOCAL_STOP with PATH_BLOCKED",
          safety[7] == SafetyStatus::LOCAL_STOP_LATCHED && cause[7] == LocalStopCause::PATH_BLOCKED);
    check("the latch is released by the existing rule, not held indefinitely and not released early: still latched on ticks 15 and 16 (1st and 2nd clear observation), released on tick 17 (3rd, 0.4 s >= 0.3 s)",
          safety[8] == SafetyStatus::LOCAL_STOP_LATCHED && safety[9] == SafetyStatus::LOCAL_STOP_LATCHED && safety[10] != SafetyStatus::LOCAL_STOP_LATCHED
          && safety[11] != SafetyStatus::LOCAL_STOP_LATCHED && safety[12] != SafetyStatus::LOCAL_STOP_LATCHED);
    AdapterStats st = b.adapter.stats();
    check("counters: fallback_snapshots[TOO_NEW] 1 and [GAP_TOO_LARGE] 7 (ticks 7..14), 8 vetoed captures in all; nothing placed; nothing counted after the message became UNAVAILABLE",
          fallbackCount(st, PlacementFallback::TOO_NEW) == 1 && fallbackCount(st, PlacementFallback::GAP_TOO_LARGE) == 7 && fallbackTotal(st) == 8 && st.fallback_obstacles == 8
          && st.placed_snapshots == 0);
}

// ===============================================================================================================
// P5 - the startup check (errors only when BODY is enabled)
// ===============================================================================================================

bool exactlyOneError(const std::vector<ConfigFinding>& f, const std::string& needle) {
    return f.size() == 1 && f[0].error && f[0].message.find(needle) != std::string::npos;
}

std::string findingsText(const std::vector<ConfigFinding>& f) {
    std::string t;
    for (const ConfigFinding& x : f) {
        t += std::string(" [") + (x.error ? "ERROR: " : "WARNING: ") + x.message + "]";
    }
    return f.empty() ? " none" : t;
}

void m21_startupCheck() {
    header("m21: checkBodyFramePrerequisites - errors only when BODY is enabled; BODY disabled reports nothing, whatever the configuration");
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();

    RobotConfig defaults;
    check("the defaults have BODY switched off and pass checkRobotConfig (the new check changes nothing for today's configuration)",
          !defaults.python.body_frame_enabled && checkRobotConfig(defaults).empty());
    check("defaults (BODY disabled), a backend WITH a body yaw: no finding", checkBodyFramePrerequisites(true, defaults).empty());
    check("defaults (BODY disabled), a backend WITHOUT a body yaw: no finding - a backend without a body yaw does not prevent startup while BODY is off",
          checkBodyFramePrerequisites(false, defaults).empty());

    RobotConfig on;
    on.python.body_frame_enabled = true;
    check("BODY enabled with a yaw-aware backend and the default settings: no finding (" + findingsText(checkBodyFramePrerequisites(true, on)) + ")",
          checkBodyFramePrerequisites(true, on).empty());

    struct Violation {
        const char* name;
        const char* needle;
        bool backendHasYaw;
        std::function<void(RobotConfig&)> apply;
    };
    const std::vector<Violation> violations = {
        {"the backend reports no body yaw", "body yaw", false, [](RobotConfig&) {}},
        {"the pose history is too short (capacity 10 * 0.2 s = 2.0 s < unavailable_after_s 2.0 + 2 * 0.2 s)", "pose_history.capacity", true,
         [](RobotConfig& c) { c.pose_history.capacity = 10; }},
        {"placement_position_uncertainty_m is NaN", "placement_position_uncertainty_m", true, [nan](RobotConfig& c) { c.python.placement_position_uncertainty_m = nan; }},
        {"placement_position_uncertainty_m is negative", "placement_position_uncertainty_m", true, [](RobotConfig& c) { c.python.placement_position_uncertainty_m = -0.01; }},
        {"placement_yaw_uncertainty_rad is infinite", "placement_yaw_uncertainty_rad", true, [inf](RobotConfig& c) { c.python.placement_yaw_uncertainty_rad = inf; }},
        {"placement_yaw_uncertainty_rad is negative", "placement_yaw_uncertainty_rad", true, [](RobotConfig& c) { c.python.placement_yaw_uncertainty_rad = -0.5; }},
        {"obstacle_speed_bound_mps is NaN", "obstacle_speed_bound_mps", true, [nan](RobotConfig& c) { c.python.obstacle_speed_bound_mps = nan; }},
        {"obstacle_speed_bound_mps is negative", "obstacle_speed_bound_mps", true, [](RobotConfig& c) { c.python.obstacle_speed_bound_mps = -1.0; }},
        {"max_obstacles_per_message is 0", "max_obstacles_per_message", true, [](RobotConfig& c) { c.python.max_obstacles_per_message = 0; }},
    };
    for (const Violation& v : violations) {
        RobotConfig enabled = on;
        v.apply(enabled);
        std::vector<ConfigFinding> f = checkBodyFramePrerequisites(v.backendHasYaw, enabled);
        check(std::string("BODY enabled and ") + v.name + ": exactly its ERROR (" + findingsText(f) + ")", exactlyOneError(f, v.needle));
        RobotConfig disabled = enabled;
        disabled.python.body_frame_enabled = false;
        check(std::string("BODY disabled and ") + v.name + ": no finding at all", checkBodyFramePrerequisites(v.backendHasYaw, disabled).empty());
    }

    {   // the history requirement follows the message lifetime: capacity * control_period_s >= unavailable_after_s + 2 * control_period_s
        RobotConfig a = on;
        a.pose_history.capacity = 11;   // 2.2 s < 2.4 s
        RobotConfig b = on;
        b.pose_history.capacity = 14;   // 2.8 s >= 2.4 s
        RobotConfig c = on;
        c.python.unavailable_after_s = 10.0;   // a longer lifetime needs a longer history: 128 * 0.2 = 25.6 s still covers it ...
        RobotConfig d = c;
        d.pose_history.capacity = 40;           // ... 40 * 0.2 = 8.0 s < 10.4 s does not
        check("capacity 11 (2.2 s < 2.4 s) is an ERROR, capacity 14 (2.8 s) is fine; with unavailable_after_s 10 s the default capacity 128 still covers it and capacity 40 (8.0 s < 10.4 s) does not",
              exactlyOneError(checkBodyFramePrerequisites(true, a), "pose_history.capacity") && checkBodyFramePrerequisites(true, b).empty()
              && checkBodyFramePrerequisites(true, c).empty() && exactlyOneError(checkBodyFramePrerequisites(true, d), "pose_history.capacity"));
    }
    {   // several violations at once: one ERROR for each, none hidden by another
        RobotConfig many = on;
        many.python.placement_position_uncertainty_m = nan;
        many.python.max_obstacles_per_message = 0;
        std::vector<ConfigFinding> f = checkBodyFramePrerequisites(false, many);
        bool allErrors = true;
        for (const ConfigFinding& x : f) {
            allErrors = allErrors && x.error;
        }
        check("BODY enabled with three violations at once (no yaw, NaN u_pos, zero obstacles): three findings, all ERRORs (" + findingsText(f) + ")", f.size() == 3 && allErrors);
        RobotConfig disabled = many;
        disabled.python.body_frame_enabled = false;
        disabled.pose_history.capacity = 1;
        disabled.python.obstacle_speed_bound_mps = -3.0;
        check("BODY disabled with every violation at once, including a missing body yaw: no finding, so no ERROR and startup is not prevented",
              checkBodyFramePrerequisites(false, disabled).empty());
    }
    {   // checkRobotConfig is untouched: it neither knows nor reports any BODY prerequisite
        RobotConfig c = on;
        c.python.placement_position_uncertainty_m = nan;
        check("checkRobotConfig is unchanged: it reports nothing for a BODY-only violation (the BODY check is separate)", checkRobotConfig(c).empty());
    }
}

}  // namespace

int main() {
    m01_vectors();
    m02_worldToReference();
    m03_boundaries();
    m04_invariance();
    m05_monotonicity();
    m12a_ledgerValues();
    m06_robotContext();
    m07_validation();
    m08_modeIndependence();
    m09_fallbackMatrix();
    m10_retryExpiryNoResidue();
    m11_equivalence();
    m12b_ledgerThroughPerception();
    m12c_egoMotionIndependence();
    m12d_deltaAndAge();
    m12e_flag();
    m12f_behindRetention();
    m12g_referenceHeading();
    m13_hazardOnly();
    m14_diagnosticsContents();
    m14_logging();
    m15_concurrency();
    m16_translation();
    m17_bodyYawNotReference();
    m18_behaviour();
    m19_lateralHazards();
    m20_timing();
    m20b_fallbackThroughTheCore();
    m21_startupCheck();

    std::cout << std::endl << "=== FINAL SUMMARY ===" << std::endl;
    std::cout << g_pass << " passed, " << g_fail << " failed" << std::endl;
    return g_fail == 0 ? 0 : 1;
}
