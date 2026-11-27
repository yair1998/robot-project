// Hermetic wire-format tests of the generated message code (generated/robot_channel.pb.cc): protobuf only - no gRPC
// channel, no server, no network. Exit code 1 on any failure.
//   - Round trips (SerializeToString / ParseFromString) of every Telemetry field whose presence or value range matters.
//   - GOLDEN byte strings: a canonical Telemetry (and one with three present zeros, package F) serialised here must equal
//     kGoldenTelemetryHex / kGoldenZerosHex byte for byte, and java-backend's PoseHistoryDemo (sections B1, B2) parses the
//     SAME literals and compares the fields and its own bytes - the only check that the C++ and Java generated code agree
//     on the wire without a running server.
// The golden literal was computed by an independent encoder written from the protobuf wire-format specification, not
// by this code. If the proto changes, change both literals together.

#include <cstdint>
#include <iostream>
#include <string>

#include "robot_channel.pb.h"

using robotagent::LocalStopCause;
using robotagent::Telemetry;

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

// Fields 1-11 in field order: robot_id "robot-1", position_x 1.5, position_y -2.25, speed 0.5, battery 87.5,
// timestamp 123456789, nearest_obstacle_distance 2.75, emergency_stop true, local_stop_cause PATH_BLOCKED,
// active_command_id 42, body_yaw_rad -0.5. Keep identical to GOLDEN_TELEMETRY_HEX in PoseHistoryDemo.java.
const char* const kGoldenTelemetryHex =
        "0a07726f626f742d3111000000000000f83f1900000000000002c021000000000000e03f290000000000e0554030959aef3a39"
        "000000000000064040014801502a59000000000000e0bf";

// Three PRESENT zeros (package F): robot_id "robot-1", timestamp 0, nearest_obstacle_distance 0.0, body_yaw_rad 0.0. Each
// zero is written because its field has explicit presence. Keep identical to GOLDEN_ZEROS_HEX in PoseHistoryDemo.java.
const char* const kGoldenZerosHex = "0a07726f626f742d313000390000000000000000590000000000000000";

std::string toHex(const std::string& bytes) {
    static const char* digits = "0123456789abcdef";
    std::string out;
    for (unsigned char c : bytes) {
        out += digits[c >> 4];
        out += digits[c & 0x0f];
    }
    return out;
}

std::string fromHex(const std::string& hex) {
    std::string out;
    for (size_t i = 0; i + 1 < hex.size(); i += 2) {
        out += static_cast<char>(std::stoi(hex.substr(i, 2), nullptr, 16));
    }
    return out;
}

// Serialises and parses back; *ok is false when either step fails.
Telemetry roundTrip(const Telemetry& in, bool* ok) {
    std::string bytes;
    Telemetry out;
    *ok = in.SerializeToString(&bytes) && out.ParseFromString(bytes);
    return out;
}

Telemetry base() {
    Telemetry t;
    t.set_robot_id("robot-1");
    t.set_position_x(1.0);
    t.set_position_y(2.0);
    return t;
}

Telemetry canonical() {
    Telemetry t;
    t.set_robot_id("robot-1");
    t.set_position_x(1.5);
    t.set_position_y(-2.25);
    t.set_speed(0.5);
    t.set_battery(87.5);
    t.set_timestamp(123456789);
    t.set_nearest_obstacle_distance(2.75);
    t.set_emergency_stop(true);
    t.set_local_stop_cause(robotagent::LOCAL_STOP_CAUSE_PATH_BLOCKED);
    t.set_active_command_id(42);
    t.set_body_yaw_rad(-0.5);
    return t;
}

void w01_bodyYawPresence() {
    header("W1: body_yaw_rad (optional, field 11) keeps its presence through a round trip");
    bool ok = false;
    Telemetry absent = roundTrip(base(), &ok);
    check("absent stays absent (has_body_yaw_rad false)", ok && !absent.has_body_yaw_rad());
    Telemetry t = base();
    t.set_body_yaw_rad(0.25);
    Telemetry present = roundTrip(t, &ok);
    check("present 0.25 stays present with 0.25", ok && present.has_body_yaw_rad() && present.body_yaw_rad() == 0.25);
    t.set_body_yaw_rad(0.0);
    Telemetry zero = roundTrip(t, &ok);
    check("present 0.0 stays PRESENT (an explicit zero is not 'unknown')", ok && zero.has_body_yaw_rad() && zero.body_yaw_rad() == 0.0);
    t.set_body_yaw_rad(-3.0);
    Telemetry negative = roundTrip(t, &ok);
    check("present -3.0 stays present with -3.0", ok && negative.has_body_yaw_rad() && negative.body_yaw_rad() == -3.0);
    t.clear_body_yaw_rad();
    check("cleared again: absent after the round trip", !roundTrip(t, &ok).has_body_yaw_rad() && ok);
}

void w02_stopCause() {
    header("W2: local_stop_cause (field 9): every value survives a round trip");
    const LocalStopCause causes[] = {robotagent::LOCAL_STOP_CAUSE_UNSPECIFIED, robotagent::LOCAL_STOP_CAUSE_PATH_BLOCKED,
                                     robotagent::LOCAL_STOP_CAUSE_SYSTEM_FAULT};
    for (LocalStopCause cause : causes) {
        Telemetry t = base();
        t.set_emergency_stop(cause != robotagent::LOCAL_STOP_CAUSE_UNSPECIFIED);
        t.set_local_stop_cause(cause);
        bool ok = false;
        Telemetry back = roundTrip(t, &ok);
        check(robotagent::LocalStopCause_Name(cause) + " (" + std::to_string(static_cast<int>(cause)) + ") round trips",
              ok && back.local_stop_cause() == cause && back.emergency_stop() == t.emergency_stop());
    }
    std::string bytes;
    Telemetry unset = base();
    unset.SerializeToString(&bytes);
    Telemetry back;
    back.ParseFromString(bytes);
    check("unset (an older agent) parses as UNSPECIFIED, the value readers treat like SYSTEM_FAULT",
          back.local_stop_cause() == robotagent::LOCAL_STOP_CAUSE_UNSPECIFIED);
}

void w03_activeCommandId() {
    header("W3: active_command_id (field 10, int64) round trips");
    const int64_t ids[] = {0, 42, (int64_t{1} << 40) + 5};
    for (int64_t id : ids) {
        Telemetry t = base();
        t.set_active_command_id(id);
        bool ok = false;
        check("active_command_id " + std::to_string(id), roundTrip(t, &ok).active_command_id() == id && ok);
    }
}

void w04_nearestObstaclePresence() {
    header("W4: nearest_obstacle_distance (optional, field 7): absent versus present");
    bool ok = false;
    check("absent stays absent", !roundTrip(base(), &ok).has_nearest_obstacle_distance() && ok);
    Telemetry t = base();
    t.set_nearest_obstacle_distance(2.5);
    Telemetry present = roundTrip(t, &ok);
    check("present 2.5 stays present with 2.5", ok && present.has_nearest_obstacle_distance() && present.nearest_obstacle_distance() == 2.5);
    t.set_nearest_obstacle_distance(0.0);
    Telemetry zero = roundTrip(t, &ok);
    check("present 0.0 stays PRESENT (contact distance, not 'no reading')", ok && zero.has_nearest_obstacle_distance()
          && zero.nearest_obstacle_distance() == 0.0);
}

void w05_goldenBytes() {
    header("W5: the golden Telemetry bytes (shared with java-backend PoseHistoryDemo B1)");
    std::string bytes;
    bool serialised = canonical().SerializeToString(&bytes);
    check("the canonical Telemetry serialises to the golden bytes (" + std::to_string(bytes.size()) + " bytes)",
          serialised && toHex(bytes) == kGoldenTelemetryHex);
    if (toHex(bytes) != kGoldenTelemetryHex) {
        std::cout << "    got      " << toHex(bytes) << std::endl << "    expected " << kGoldenTelemetryHex << std::endl;
    }
    Telemetry parsed;
    bool parsedOk = parsed.ParseFromString(fromHex(kGoldenTelemetryHex));
    check("the golden bytes parse: robot_id, position, speed, battery, timestamp",
          parsedOk && parsed.robot_id() == "robot-1" && parsed.position_x() == 1.5 && parsed.position_y() == -2.25
          && parsed.speed() == 0.5 && parsed.battery() == 87.5 && parsed.timestamp() == 123456789);
    check("... optional fields present with their values (nearest 2.75, body yaw -0.5)",
          parsed.has_nearest_obstacle_distance() && parsed.nearest_obstacle_distance() == 2.75 && parsed.has_body_yaw_rad()
          && parsed.body_yaw_rad() == -0.5);
    check("... emergency_stop true, local_stop_cause PATH_BLOCKED, active_command_id 42",
          parsed.emergency_stop() && parsed.local_stop_cause() == robotagent::LOCAL_STOP_CAUSE_PATH_BLOCKED
          && parsed.active_command_id() == 42);
}

void w06_timestampPresence() {
    header("W6: timestamp (optional int64, field 6): zero is a valid instant, absent is unknown");
    bool ok = false;
    check("never set: absent after the round trip (has_timestamp false)", !roundTrip(base(), &ok).has_timestamp() && ok);
    const int64_t stamps[] = {0, 1234, -200};
    for (int64_t ts : stamps) {
        Telemetry t = base();
        t.set_timestamp(ts);
        Telemetry back = roundTrip(t, &ok);
        check("present " + std::to_string(ts) + " stays PRESENT with " + std::to_string(ts),
              ok && back.has_timestamp() && back.timestamp() == ts);
    }
    Telemetry zeros = base();
    zeros.clear_position_x();
    zeros.clear_position_y();
    zeros.set_timestamp(0);
    zeros.set_nearest_obstacle_distance(0.0);
    zeros.set_body_yaw_rad(0.0);
    std::string bytes;
    bool serialised = zeros.SerializeToString(&bytes);
    check("three present zeros serialise to the golden bytes (" + std::to_string(bytes.size()) + " bytes, field 6 written as 30 00)",
          serialised && toHex(bytes) == kGoldenZerosHex);
    if (toHex(bytes) != kGoldenZerosHex) {
        std::cout << "    got      " << toHex(bytes) << std::endl << "    expected " << kGoldenZerosHex << std::endl;
    }
    Telemetry parsed;
    bool parsedOk = parsed.ParseFromString(fromHex(kGoldenZerosHex));
    check("... and parse back as PRESENT zeros (timestamp, nearest, body yaw)",
          parsedOk && parsed.has_timestamp() && parsed.timestamp() == 0 && parsed.has_nearest_obstacle_distance()
          && parsed.nearest_obstacle_distance() == 0.0 && parsed.has_body_yaw_rad() && parsed.body_yaw_rad() == 0.0);
    Telemetry oldSender;
    bool oldOk = oldSender.ParseFromString(fromHex("0a07726f626f742d31"));   // robot_id only: how a pre-F sender wrote timestamp 0
    check("bytes without field 6 (a pre-F sender's timestamp 0) parse as ABSENT, never as a 0 instant",
          oldOk && oldSender.robot_id() == "robot-1" && !oldSender.has_timestamp());
}

}  // namespace

int main() {
    GOOGLE_PROTOBUF_VERIFY_VERSION;
    w01_bodyYawPresence();
    w02_stopCause();
    w03_activeCommandId();
    w04_nearestObstaclePresence();
    w05_goldenBytes();
    w06_timestampPresence();

    std::cout << std::endl << "=== FINAL SUMMARY ===" << std::endl;
    std::cout << g_pass << " passed, " << g_fail << " failed" << std::endl;
    return g_fail == 0 ? 0 : 1;
}
