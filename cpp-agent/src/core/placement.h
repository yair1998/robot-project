#pragma once

// Pure placement math for BODY-frame perception observations (task M1; contract: docs/perception/body-frame-contract.md,
// sections "Placement" and "Uncertainty ledger"). Header-only, no state, no clock, no locks, no logging: every function is a
// pure function of its arguments, so any thread gets the same answer and the tests can pin it with literal numbers.
//
// Frames. World W: metres, x east, y north; yaw and bearings in radians, counter-clockwise from +x (bearings: from the
// reference axis), positive to the LEFT. BODY frame at the capture instant: origin at the robot position at that instant,
// +x along the body yaw at that instant, +y to the left (the body yaw is where the body physically points, never the
// commanded heading).
//
// What is NOT here: where the capture-time pose comes from (PoseHistory), which time it refers to (the clock mapper), the
// current pose and reference heading (the robot context). The adapter assembles those; this file only does the arithmetic.

#include <algorithm>
#include <cmath>
#include <limits>

#include "geometry.h"
#include "perception_types.h"

namespace robot {

// W = P + r * (cos(psi + theta), sin(psi + theta)): the world point of an obstacle seen at range r_m and bearing theta from
// a body at `origin` with yaw psi. r_m is the sender's ORIGINAL measured range (planar).
inline Point bodyToWorld(Point origin, double body_yaw_rad, double range_m, double bearing_rad) {
    double a = body_yaw_rad + bearing_rad;
    return {origin.x + range_m * std::cos(a), origin.y + range_m * std::sin(a)};
}

struct RangeBearing {
    double range_m = 0.0;
    double bearing_rad = 0.0;
};

// The world point as seen from the CURRENT robot position, relative to the reference heading H (the bearing to the active
// waypoint, or the body yaw when there is no target): range = |W - P_now|, bearing = normalizeAngle(atan2(W - P_now) - H) in
// (-pi, pi], 0 when the point coincides with the robot (range < 1e-9: no direction exists).
inline RangeBearing worldToReference(Point world, Point robot, double reference_heading_rad) {
    double dx = world.x - robot.x;
    double dy = world.y - robot.y;
    double range = std::hypot(dx, dy);
    double bearing = range < 1e-9 ? 0.0 : normalizeAngle(std::atan2(dy, dx) - reference_heading_rad);
    return {range, bearing};
}

// ---- The uncertainty ledger (contract 4.6) ------------------------------------------------------------------------
//
// The time elapsed since the capture is not one quantity. Each effect is accounted for by exactly one mechanism:
//   1. known ego-motion of the robot between T and now ......... the transform (pose at T, pose now): NO term here;
//   2. the sender's range uncertainty u_s ....................... u_s;
//   3. residual spatial uncertainty (pose history, body-yaw model, the sender's calibration):
//        position  u_pos .......................................... u_pos;
//        yaw       u_yaw .......................................... r_meas * u_yaw, with r_meas the sender's ORIGINAL
//                                                                    measured range (a yaw error rotates the capture-time
//                                                                    sight line about P_T; it does not scale with the
//                                                                    current range);
//   4. acquisition-time uncertainty delta (half-width of T): the robot may have been up to v_r * delta away from the pose
//      that was looked up, with v_r the ASSUMED robot speed bound (assumption A1: the configured compensation speed, NOT an
//      enforced maximum) ........................................... delta * v_r;
//   5. potential obstacle motion v_o (the obstacle itself may have moved since the capture) ... v_o * max(0, age_s),
//      age_s = (now - T) + delta (it can be slightly negative if offer() raced the tick).
//
// DECISION (the person's override of the open question D17): for a PLACED observation the capture-time yaw term
// r_meas * u_yaw is part of range_reduction as well as of the spatial bound, and range_reduction = spatial_bound, the
// conservative spatial error bound of the placed point. It is residual measurement uncertainty, not a second count of the
// known ego-motion (item 1 is geometry and appears in neither number).
//
//   range_reduction = spatial_bound = u_s + u_pos + r_meas*u_yaw + delta*v_r + v_o*max(0, age_s)
//
// range_reduction is what LocalPerception subtracts from the placed range (the fused hazard is range_now - range_reduction);
// spatial_bound is the radius used for the sector choice and the behind-test (classifySector). Every number that feeds the
// ledger is an UNCALIBRATED placeholder.
struct PlacementLedgerInputs {
    double u_s = 0.0;       // the sender's range_uncertainty_m
    double u_pos = 0.0;     // PythonAdapterConfig::placement_position_uncertainty_m
    double u_yaw = 0.0;     // PythonAdapterConfig::placement_yaw_uncertainty_rad
    double r_meas = 0.0;    // the sender's ORIGINAL measured range (not the current range)
    double delta_s = 0.0;   // the half-width of the acquisition time
    double v_r = 0.0;       // the ASSUMED robot speed bound (A1)
    double v_o = 0.0;       // PythonAdapterConfig::obstacle_speed_bound_mps
    double age_s = 0.0;     // (now - T) + delta_s
};

struct PlacementLedger {
    double range_reduction_m = 0.0;   // subtracted from the placed range by LocalPerception (stored as range_uncertainty_m)
    double spatial_bound_m = 0.0;     // the radius around the placed point used to classify it
};

namespace detail {
// A negative term never lowers the bound; an unknown (NaN) term makes it infinite: unknown is the strictest.
inline double strictTerm(double x) {
    return std::isnan(x) ? std::numeric_limits<double>::infinity() : std::max(0.0, x);
}
}  // namespace detail

inline PlacementLedger placementLedger(const PlacementLedgerInputs& in) {
    double bound = detail::strictTerm(in.u_s) + detail::strictTerm(in.u_pos)
                   + detail::strictTerm(in.r_meas) * detail::strictTerm(in.u_yaw)
                   + detail::strictTerm(in.delta_s) * detail::strictTerm(in.v_r)
                   + detail::strictTerm(in.v_o) * detail::strictTerm(in.age_s);   // age_s < 0 (offer() raced the tick) counts as 0
    if (std::isnan(bound)) {
        bound = std::numeric_limits<double>::infinity();   // e.g. 0 * infinity
    }
    return {bound, bound};
}

// ---- Sector classification (contract 4.5) -------------------------------------------------------------------------
struct SectorDecision {
    bool skipped = false;           // behind the robot and its uncertainty region cannot reach the forward half-plane
    bool retained_behind = false;   // nominally behind (|bearing| > pi/2) but its uncertainty region reaches forward: kept
    Sector sector = Sector::AHEAD;  // meaningful unless skipped
    double lateral_m = 0.0;         // range * sin(bearing)
    double forward_m = 0.0;         // range * cos(bearing)
};

// Which sector a hazard at (range, bearing) belongs to, given the conservative spatial bound rho around it.
//   nominally behind: |bearing| > pi/2.
//   skipped        : nominally behind AND (rho == 0 OR forward + rho < 0). rho == 0 is the legacy ROBOT rule, bit for bit:
//                    the retention clause is never evaluated then, so a ROBOT obstacle with range 0 and |bearing| > pi/2
//                    stays skipped as before.
//   retained       : nominally behind but forward + rho >= 0 (rho > 0): the uncertainty region reaches the forward half-plane.
//   sector         : AHEAD if |lateral| - rho <= corridor_half_width (exactly at the boundary: AHEAD); else LEFT when the
//                    bearing is positive, RIGHT otherwise.
// Increasing rho never moves a hazard out of AHEAD and never turns a retained hazard into a skipped one.
inline SectorDecision classifySector(double range_m, double bearing_rad, double spatial_bound_m, double corridor_half_width_m) {
    SectorDecision d;
    d.lateral_m = range_m * std::sin(bearing_rad);
    d.forward_m = range_m * std::cos(bearing_rad);
    bool nominally_behind = std::fabs(bearing_rad) > kPi / 2.0;
    if (nominally_behind) {
        if (spatial_bound_m == 0.0 || d.forward_m + spatial_bound_m < 0.0) {
            d.skipped = true;
            return d;
        }
        d.retained_behind = true;
    }
    d.sector = std::fabs(d.lateral_m) - spatial_bound_m <= corridor_half_width_m
                       ? Sector::AHEAD
                       : (bearing_rad > 0.0 ? Sector::LEFT : Sector::RIGHT);
    return d;
}

}  // namespace robot
