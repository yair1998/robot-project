#pragma once

#include <optional>

#include "geometry.h"
#include "robot_config.h"

namespace robot {

struct Pose {
    Point position;
    double heading_rad = 0.0;   // the COMMANDED movement direction (the last apply()), not the body orientation: see bodyYaw()
};

// The last stage of the pipeline: Java waypoint -> LocalNavigationController -> LocalSafetyController -> backend.
// A hardware drive would implement the same interface (send the speed/heading setpoint, integrate odometry).
// Pose time: ControlCore treats pose() after step(dt) as the state at (tick time + dt) and stamps snapshot and pose history
// with that instant; ControlCore is the single place that decides the sample time. A real backend will report the acquisition
// time of its pose (<= now), converted to the robot clock, and that time then replaces this assumption.
class IMotionBackend {
public:
    virtual ~IMotionBackend() = default;
    virtual void apply(double speed_mps, double heading_rad) = 0;   // the setpoint for the next step
    virtual void step(double dt_s) = 0;
    virtual Pose pose() const = 0;
    virtual double measuredSpeed() const = 0;   // actual displacement of the last step / dt, not the setpoint
    // Where the body physically points in the world frame (radians, counter-clockwise from +x, in (-pi, pi]), taken at the
    // same instant as pose(). nullopt = not known (the default): a backend that does not know its orientation says so, and a
    // localisation that has not converged returns nullopt rather than the last known value. Never derived from the commanded
    // heading or the waypoint bearing.
    virtual std::optional<double> bodyYaw() const { return std::nullopt; }
};

// A holonomic point robot. With the default (unlimited) limits the speed changes instantly, exactly like the
// old loop (it moved target_speed * dt per tick and stopped dead on STOP). Finite limits are used by the tests that
// prove the stopping-distance model is conservative. It translates without rotating: its body yaw is the constant
// MotionConfig::body_yaw_rad, whatever direction it is commanded to move in (that is the simulation's defined truth).
class SimulatedMotionBackend final : public IMotionBackend {
public:
    explicit SimulatedMotionBackend(MotionConfig config, Point start = {}) : config_(config) { pose_.position = start; }

    void apply(double speed_mps, double heading_rad) override;
    void step(double dt_s) override;
    Pose pose() const override { return pose_; }
    double measuredSpeed() const override { return measured_speed_; }
    std::optional<double> bodyYaw() const override;
    double currentSpeed() const { return speed_; }

private:
    MotionConfig config_;
    Pose pose_;
    double speed_ = 0.0;
    double measured_speed_ = 0.0;
    double command_speed_ = 0.0;
    double command_heading_ = 0.0;
};

}  // namespace robot
