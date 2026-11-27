package com.robotproject.server.routing;

import com.robotproject.robotagent.Command;
import com.robotproject.robotagent.LocalStopCause;
import com.robotproject.robotagent.Telemetry;
import com.robotproject.server.RobotChannelService;

import io.grpc.stub.StreamObserver;

import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.PrintStream;
import java.nio.charset.StandardCharsets;
import java.time.Duration;
import java.time.Instant;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicBoolean;

/**
 * Package D: the per-robot pose history on the ROBOT's clock (PoseHistory, MissionManager.recordPose / poseAt /
 * resetPoseHistory, and the wiring in RobotChannelService.onNext). The history is advisory: nothing in Java reads it to
 * decide anything, so section W2 checks that dispatch behaviour is unchanged. Robot timestamps are milliseconds.
 * Section B (packages E, F): the golden Telemetry bytes shared with cpp-agent/tests/wire_test.cpp. Sections T and S
 * (package F): timestamp presence (0 is a valid instant, absent is unknown) and the per-stream epoch of the history.
 */
public class PoseHistoryDemo {

    private static int passCount = 0;
    private static int failCount = 0;
    private static final Instant T0 = Instant.parse("2026-01-01T00:00:00Z");

    public static void main(String[] args) throws Exception {
        u1_lookups();
        u2_recordRules();
        u3_yaw();
        u4_clearCoalescedAndStalled();
        m1_perRobotIsolationAndReset();
        w1_wiringThroughRobotChannelService();
        w2_dispatchUnchanged();
        c1_concurrentWriterAndReader();
        b1_goldenWireBytes();
        b2_goldenPresentZeros();
        t1_timestampPresence();
        s1_streamEpochs();
        s2_concurrentRecordersFromTwoEpochs();
        System.out.println();
        System.out.println("=== FINAL SUMMARY ===");
        System.out.println(passCount + " passed, " + failCount + " failed");
        if (failCount > 0) {
            System.exit(1);
        }
    }

    // ------------------------------------------------------------------
    // U - the PoseHistory contract (same rules as cpp-agent/src/core/pose_history.h, in milliseconds)
    // ------------------------------------------------------------------
    private static void u1_lookups() {
        header("U1: lookups - exact, interpolated, never extrapolated, gap limit (Java default 1000 ms), empty, one sample");
        PoseHistory h = new PoseHistory();
        PoseHistory.Lookup e = h.poseAt(1000);
        check("empty: EMPTY, size 0, no oldest or newest (got " + e.status + ")",
                e.status == PoseHistory.Status.EMPTY && h.size() == 0 && h.oldestMs() == null && h.newestMs() == null);
        check("first sample accepted", h.record(1000, 1.0, 2.0, 0.1) == PoseHistory.RecordResult.ACCEPTED);
        PoseHistory.Lookup one = h.poseAt(1000);
        check("one sample: exact hit OK_EXACT with its pose (got " + one.status + ")",
                one.status == PoseHistory.Status.OK_EXACT && one.pose.x == 1.0 && one.pose.y == 2.0 && Double.valueOf(0.1).equals(one.pose.yawRad));
        check("one sample: 1 ms before TOO_OLD, 1 ms after TOO_NEW",
                h.poseAt(999).status == PoseHistory.Status.TOO_OLD && h.poseAt(1001).status == PoseHistory.Status.TOO_NEW);
        h.record(1200, 1.2, 2.0, 0.1);
        PoseHistory.Lookup mid = h.poseAt(1100);
        check("between two samples: OK_INTERPOLATED, x 1.100 (got " + mid.status + ", " + fmt(mid.pose == null ? Double.NaN : mid.pose.x) + ")",
                mid.status == PoseHistory.Status.OK_INTERPOLATED && near(mid.pose.x, 1.1) && near(mid.pose.y, 2.0)
                        && mid.pose.yawRad != null && near(mid.pose.yawRad, 0.1) && mid.pose.timestampMs == 1100);
        check("the lookup reports the window: oldest 1000, newest 1200 (got " + mid.oldestMs + ", " + mid.newestMs + ")",
                Long.valueOf(1000).equals(mid.oldestMs) && Long.valueOf(1200).equals(mid.newestMs));
        check("exactly at the oldest and at the newest: OK_EXACT",
                h.poseAt(1000).status == PoseHistory.Status.OK_EXACT && h.poseAt(1200).status == PoseHistory.Status.OK_EXACT);
        check("never extrapolated: 1201 TOO_NEW, 999 TOO_OLD",
                h.poseAt(1201).status == PoseHistory.Status.TOO_NEW && h.poseAt(999).status == PoseHistory.Status.TOO_OLD);
        h.record(2300, 2.3, 2.0, 0.1);   // 1100 ms after the previous sample: wider than the 1000 ms limit
        check("a bracket wider than 1000 ms: GAP_TOO_LARGE (got " + h.poseAt(1750).status + "), its ends still exact",
                h.poseAt(1750).status == PoseHistory.Status.GAP_TOO_LARGE && h.poseAt(2300).status == PoseHistory.Status.OK_EXACT);
        h.record(3300, 3.3, 2.0, 0.1);   // exactly 1000 ms
        PoseHistory.Lookup edge = h.poseAt(2800);
        check("a bracket of exactly 1000 ms is interpolated (x " + fmt(edge.pose == null ? Double.NaN : edge.pose.x) + ")",
                edge.status == PoseHistory.Status.OK_INTERPOLATED && near(edge.pose.x, 2.8));
    }

    private static void u2_recordRules() {
        header("U2: record rules - bounded ring with eviction, duplicate, conflicting duplicate, out of order, invalid");
        PoseHistory h = new PoseHistory(4, 1000, Math.PI / 2);
        int maxSize = 0;
        boolean allAccepted = true;
        for (int i = 0; i < 10; i++) {
            allAccepted &= h.record(200L * i, 0.2 * i, 0.0, null) == PoseHistory.RecordResult.ACCEPTED;
            maxSize = Math.max(maxSize, h.size());
        }
        check("10 samples into a ring of 4: all accepted, size never above 4 (max " + maxSize + ")", allAccepted && maxSize == 4 && h.size() == 4);
        check("the 6 oldest evicted: oldest 1200, newest 1800 (got " + h.oldestMs() + ", " + h.newestMs() + ")",
                Long.valueOf(1200).equals(h.oldestMs()) && Long.valueOf(1800).equals(h.newestMs()));
        check("an evicted time answers TOO_OLD", h.poseAt(1000).status == PoseHistory.Status.TOO_OLD);
        PoseHistory.Lookup in = h.poseAt(1300);
        check("the retained range still interpolates after the wrap-around (x " + fmt(in.pose == null ? Double.NaN : in.pose.x) + ")",
                in.status == PoseHistory.Status.OK_INTERPOLATED && near(in.pose.x, 1.3));
        check("identical duplicate: DUPLICATE_IGNORED", h.record(1800, 0.2 * 9, 0.0, null) == PoseHistory.RecordResult.DUPLICATE_IGNORED);
        check("conflicting duplicate: REJECTED_CONFLICTING_DUPLICATE, the stored sample stays",
                h.record(1800, 5.0, 0.0, null) == PoseHistory.RecordResult.REJECTED_CONFLICTING_DUPLICATE && h.poseAt(1800).ok()
                        && near(h.poseAt(1800).pose.x, 1.8));
        check("an older sample: REJECTED_OUT_OF_ORDER", h.record(1700, 1.7, 0.0, null) == PoseHistory.RecordResult.REJECTED_OUT_OF_ORDER);
        check("non-finite x, y or yaw: REJECTED_INVALID (3 cases)",
                h.record(2000, Double.NaN, 0.0, null) == PoseHistory.RecordResult.REJECTED_INVALID
                        && h.record(2000, 0.0, Double.POSITIVE_INFINITY, null) == PoseHistory.RecordResult.REJECTED_INVALID
                        && h.record(2000, 0.0, 0.0, Double.NaN) == PoseHistory.RecordResult.REJECTED_INVALID);
        PoseHistory.Stats st = h.stats();
        check("rejections counted, never thrown: accepted 10, duplicate 1, conflicting 1, out of order 1, invalid 3 (got "
                        + st.accepted + ", " + st.duplicates + ", " + st.conflicting + ", " + st.outOfOrder + ", " + st.invalid + ")",
                st.accepted == 10 && st.duplicates == 1 && st.conflicting == 1 && st.outOfOrder == 1 && st.invalid == 3 && h.size() == 4);
    }

    private static void u3_yaw() {
        header("U3: yaw - normalised to (-pi, pi], shortest arc across +-pi, ambiguous rotations refused, missing yaw stays missing");
        check("normalizeAngle: -pi -> pi, 3 pi - 0.5 -> pi - 0.5, 2 pi + 0.25 -> 0.25, -0.5 unchanged",
                PoseHistory.normalizeAngle(-Math.PI) == Math.PI && near(PoseHistory.normalizeAngle(3 * Math.PI - 0.5), Math.PI - 0.5)
                        && near(PoseHistory.normalizeAngle(2 * Math.PI + 0.25), 0.25) && PoseHistory.normalizeAngle(-0.5) == -0.5);
        PoseHistory cross = new PoseHistory();
        cross.record(0, 0.0, 0.0, Math.toRadians(179));
        cross.record(200, 0.2, 0.0, Math.toRadians(-179));
        PoseHistory.Lookup c50 = cross.poseAt(100);
        check("179 -> -179 deg at 50 %: 180 deg along the 2 deg arc, never 0 (got " + yawText(c50) + ")",
                c50.status == PoseHistory.Status.OK_INTERPOLATED && c50.pose.yawRad != null && near(Math.abs(c50.pose.yawRad), Math.PI));
        PoseHistory.Lookup c25 = cross.poseAt(50);
        check("... and 179.5 deg at 25 % (got " + yawText(c25) + ")", c25.pose != null && c25.pose.yawRad != null && near(c25.pose.yawRad, Math.toRadians(179.5)));
        PoseHistory flip = new PoseHistory();
        flip.record(0, 0.0, 0.0, 0.0);
        flip.record(200, 0.2, 0.0, Math.PI);
        PoseHistory.Lookup f = flip.poseAt(100);
        check("a 180 deg step is ambiguous: no yaw, position kept (got " + yawText(f) + ")",
                f.status == PoseHistory.Status.OK_INTERPOLATED && f.pose.yawRad == null && near(f.pose.x, 0.1));
        PoseHistory quarter = new PoseHistory();
        quarter.record(0, 0.0, 0.0, 0.0);
        quarter.record(200, 0.2, 0.0, Math.PI / 2);
        check("a step of exactly max_yaw_step (90 deg) is refused too", quarter.poseAt(100).pose != null && quarter.poseAt(100).pose.yawRad == null);
        PoseHistory half = new PoseHistory();
        half.record(0, 0.0, 0.0, null);
        half.record(200, 0.2, 0.0, 0.5);
        PoseHistory.Lookup hl = half.poseAt(100);
        check("one side without yaw: no yaw, position kept", hl.status == PoseHistory.Status.OK_INTERPOLATED && hl.pose.yawRad == null && near(hl.pose.x, 0.1));
        PoseHistory norm = new PoseHistory();
        norm.record(0, 0.0, 0.0, 2 * Math.PI + 0.25);
        check("record() stores the yaw normalised: 2 pi + 0.25 -> 0.25 rad",
                norm.poseAt(0).pose != null && norm.poseAt(0).pose.yawRad != null && near(norm.poseAt(0).pose.yawRad, 0.25));
    }

    private static void u4_clearCoalescedAndStalled() {
        header("U4: clear() starts a new clock epoch; coalesced (sparser) series; a stalled sender");
        PoseHistory h = new PoseHistory();
        h.record(1000, 1.0, 0.0, null);
        h.record(1200, 1.2, 0.0, null);
        h.clear();
        check("after clear(): EMPTY", h.poseAt(1000).status == PoseHistory.Status.EMPTY && h.size() == 0);
        check("... and an OLDER timestamp is accepted again (a restarted robot's clock)",
                h.record(500, 9.0, 0.0, null) == PoseHistory.RecordResult.ACCEPTED && h.poseAt(500).ok() && near(h.poseAt(500).pose.x, 9.0));
        PoseHistory sparse = new PoseHistory();
        sparse.record(0, 0.0, 0.0, null);
        sparse.record(600, 0.6, 0.0, null);    // coalesced: the writer skipped two snapshots
        sparse.record(1800, 1.8, 0.0, null);   // a longer silence
        check("a coalesced bracket of 600 ms is interpolated (x " + fmt(sparse.poseAt(300).pose == null ? Double.NaN : sparse.poseAt(300).pose.x) + ")",
                sparse.poseAt(300).status == PoseHistory.Status.OK_INTERPOLATED && near(sparse.poseAt(300).pose.x, 0.3));
        check("a bracket of 1200 ms is refused: GAP_TOO_LARGE", sparse.poseAt(1200).status == PoseHistory.Status.GAP_TOO_LARGE);
        check("a stalled sender: the history stops growing and any later time is TOO_NEW (no extrapolation)",
                sparse.poseAt(1801).status == PoseHistory.Status.TOO_NEW && sparse.poseAt(60_000).status == PoseHistory.Status.TOO_NEW
                        && sparse.size() == 3);
    }

    // ------------------------------------------------------------------
    // M - MissionManager: one history per robot
    // ------------------------------------------------------------------
    private static void m1_perRobotIsolationAndReset() throws IOException {
        header("M1: MissionManager keeps one history per robot; resetPoseHistory clears only that robot's");
        MissionManager mm = new MissionManager(MapLoader.loadFromClasspath("maps/mission_map.json"), new AStarRouter());
        mm.recordPose("robot-1", 1000, 1.0, 0.0, null);
        mm.recordPose("robot-2", 1000, 7.0, 0.0, 0.5);
        PoseHistory.Lookup r1 = mm.poseAt("robot-1", 1000);
        PoseHistory.Lookup r2 = mm.poseAt("robot-2", 1000);
        check("two robots at the same robot time keep their own poses (x 1.0 / 7.0, yaw absent / 0.5)",
                r1.ok() && near(r1.pose.x, 1.0) && r1.pose.yawRad == null && r2.ok() && near(r2.pose.x, 7.0) && r2.pose.yawRad != null);
        mm.resetPoseHistory("robot-1");
        check("reset robot-1: EMPTY for robot-1, robot-2 untouched",
                mm.poseAt("robot-1", 1000).status == PoseHistory.Status.EMPTY && mm.poseAt("robot-2", 1000).ok());
        check("an unknown robot answers EMPTY", mm.poseAt("robot-9", 1000).status == PoseHistory.Status.EMPTY);
    }

    // ------------------------------------------------------------------
    // W - the wiring in RobotChannelService.onNext, fed the way DispatchDemo feeds telemetry
    // ------------------------------------------------------------------
    private static void w1_wiringThroughRobotChannelService() {
        header("W1: RobotChannelService records every telemetry's pose on the robot's clock; a new stream starts a new history");
        RobotChannelService svc = new RobotChannelService();
        MissionManager mm = svc.getMissionManager();
        MutableClock clock = new MutableClock(T0);
        mm.graph().setClock(clock);
        Capture cap = Capture.start();
        StreamObserver<Telemetry> stream = svc.connect(new Commands());
        stream.onNext(tel(0.0, 0.0, 5000, 0.25));
        stream.onNext(tel(0.2, 0.0, 5200, null));
        clock.advance(Duration.ofHours(1));                     // Java's own clock jumps: nothing stored may change
        stream.onNext(tel(0.4, 0.0, 5400, 2 * Math.PI + 0.25));
        PoseHistory.Lookup at5200 = mm.poseAt("robot-1", 5200);
        PoseHistory.Lookup at5100 = mm.poseAt("robot-1", 5100);
        PoseHistory.Lookup at5400 = mm.poseAt("robot-1", 5400);
        stream.onNext(telWithoutTimestamp(0.6, 0.0));           // no robot timestamp (the field is absent)
        stream.onNext(telWithoutTimestamp(0.8, 0.0));
        String log = cap.stop();
        check("stored times are the ROBOT's: window 5000..5400 ms after a 1 h jump of Java's clock (got "
                        + at5200.oldestMs + ".." + at5200.newestMs + ")",
                Long.valueOf(5000).equals(at5400.oldestMs) && Long.valueOf(5400).equals(at5400.newestMs) && at5200.status == PoseHistory.Status.OK_EXACT
                        && near(at5200.pose.x, 0.2));
        check("between two telemetry messages the pose is interpolated on the robot clock (5100 ms -> x 0.100)",
                at5100.status == PoseHistory.Status.OK_INTERPOLATED && near(at5100.pose.x, 0.1));
        check("a message without body_yaw_rad gives a sample without yaw; one with yaw keeps it, normalised (0.25 rad)",
                at5200.ok() && at5400.ok() && at5200.pose.yawRad == null && at5400.pose.yawRad != null && near(at5400.pose.yawRad, 0.25)
                        && mm.poseAt("robot-1", 5000).pose != null && Double.valueOf(0.25).equals(mm.poseAt("robot-1", 5000).pose.yawRad));
        check("messages without a robot timestamp are not recorded: still 3 samples, newest 5400",
                Long.valueOf(5400).equals(mm.poseAt("robot-1", 5400).newestMs) && mm.poseAt("robot-1", 5401).status == PoseHistory.Status.TOO_NEW);
        check("... they are counted (2) and logged once per stream (" + count(log, "carries no robot timestamp") + " line)",
                svc.debugTelemetryWithoutTimestamp() == 2 && count(log, "carries no robot timestamp") == 1);
        Capture cap2 = Capture.start();
        StreamObserver<Telemetry> restarted = svc.connect(new Commands());
        restarted.onNext(tel(3.0, 0.0, 100, null));              // a restarted robot: its clock starts again, much lower
        restarted.onNext(tel(3.2, 0.0, 300, null));
        cap2.stop();
        PoseHistory.Lookup after = mm.poseAt("robot-1", 200);
        check("a new stream clears the history: the restarted robot's older timestamps are accepted (window "
                        + after.oldestMs + ".." + after.newestMs + ", x at 200 ms " + fmt(after.pose == null ? Double.NaN : after.pose.x) + ")",
                after.status == PoseHistory.Status.OK_INTERPOLATED && near(after.pose.x, 3.1)
                        && Long.valueOf(100).equals(after.oldestMs) && mm.poseAt("robot-1", 5200).status == PoseHistory.Status.TOO_NEW);
    }

    private static void w2_dispatchUnchanged() {
        header("W2: the history is advisory - the same telemetry with and without robot timestamps / yaw gets the same commands");
        List<String> withPoses = runScript(true);
        List<String> withoutPoses = runScript(false);
        check("the script produced commands (" + withPoses.size() + ": " + String.join(" | ", withPoses.subList(0, Math.min(3, withPoses.size()))) + " ...)",
                withPoses.size() == 7 && withPoses.get(0).startsWith("COMMAND_TYPE_REROUTE (10.0, 0.0)"));
        check("identical command sequences (type, target, speed, id) with and without pose data", withPoses.equals(withoutPoses));
    }

    private static List<String> runScript(boolean withPoses) {
        RobotChannelService svc = new RobotChannelService();
        svc.getMissionManager().graph().setClock(new MutableClock(T0));
        Commands commands = new Commands();
        Capture cap = Capture.start();
        StreamObserver<Telemetry> s = svc.connect(commands);
        double[][] script = {{0, 0, -1}, {10, 0, -1}, {10, 2, -1}, {10, 3, 2.0}, {10, 4, 0.5}, {10, 4, -1}, {10, 5, -1}};
        long t = 1000;
        for (double[] row : script) {
            Telemetry.Builder b = Telemetry.newBuilder().setRobotId("robot-1").setPositionX(row[0]).setPositionY(row[1])
                    .setSpeed(1.0).setBattery(90.0).setEmergencyStop(false);
            if (row[2] >= 0) { b.setNearestObstacleDistance(row[2]); }
            if (withPoses) { b.setTimestamp(t).setBodyYawRad(0.0); }
            t += 200;
            s.onNext(b.build());
        }
        cap.stop();
        return commands.list();
    }

    // ------------------------------------------------------------------
    // C - a concurrent writer and reader
    // ------------------------------------------------------------------
    private static void c1_concurrentWriterAndReader() throws Exception {
        header("C1: one thread records a straight trajectory x(t) = 1 m/s * t while another reads it");
        PoseHistory h = new PoseHistory();
        final int samples = 20_000;
        AtomicBoolean done = new AtomicBoolean(false);
        ExecutorService pool = Executors.newFixedThreadPool(2);
        Future<?> writer = pool.submit(() -> {
            for (int i = 0; i < samples; i++) {
                h.record(200L * i, 0.2 * i, 0.0, 0.0);
            }
            done.set(true);
        });
        Future<long[]> reader = pool.submit(() -> {
            long ok = 0;
            long refused = 0;
            long off = 0;
            int k = 0;
            while (!done.get()) {
                Long o = h.oldestMs();
                Long n = h.newestMs();
                if (o == null || n == null) { Thread.yield(); continue; }
                long q = o + (n - o) * (k % 11) / 10 + (k % 7);
                k++;
                PoseHistory.Lookup l = h.poseAt(q);
                if (l.ok()) {
                    ok++;
                    if (Math.abs(l.pose.x - q / 1000.0) > 1e-6 || l.pose.y != 0.0) { off++; }
                } else {
                    refused++;   // the window moved between oldestMs()/newestMs() and poseAt(): an explicit refusal is fine
                }
            }
            return new long[] {ok, refused, off};
        });
        boolean finished;
        long[] r = {0, 0, 0};
        try {
            writer.get(60, TimeUnit.SECONDS);
            r = reader.get(60, TimeUnit.SECONDS);
            finished = true;
        } catch (Exception e) {
            finished = false;
        } finally {
            pool.shutdownNow();
        }
        check("writer and reader finished within 60 s", finished);
        check("the reader got OK lookups (" + r[0] + " OK, " + r[1] + " explicit refusals)", r[0] > 0);
        check("every OK lookup lies on the trajectory (" + r[2] + " off by more than 1e-6 m), and the ring stayed bounded (size " + h.size() + ")",
                r[0] > 0 && r[2] == 0 && h.size() == 128);
    }

    // ------------------------------------------------------------------
    // B - the golden wire bytes shared with cpp-agent/tests/wire_test.cpp (kGoldenTelemetryHex): the only check that the
    // C++ and the Java generated code agree on the bytes without a running server
    // ------------------------------------------------------------------
    /** Fields 1-11 in field order: robot_id "robot-1", position 1.5 / -2.25, speed 0.5, battery 87.5, timestamp 123456789,
     *  nearest_obstacle_distance 2.75, emergency_stop true, PATH_BLOCKED, active_command_id 42, body_yaw_rad -0.5.
     *  Keep identical to kGoldenTelemetryHex in cpp-agent/tests/wire_test.cpp. */
    static final String GOLDEN_TELEMETRY_HEX =
            "0a07726f626f742d3111000000000000f83f1900000000000002c021000000000000e03f290000000000e0554030959aef3a39"
            + "000000000000064040014801502a59000000000000e0bf";

    private static void b1_goldenWireBytes() throws Exception {
        header("B1: the golden Telemetry bytes of cpp-agent/tests/wire_test.cpp parse to the same fields in Java");
        byte[] golden = fromHex(GOLDEN_TELEMETRY_HEX);
        Telemetry t = Telemetry.parseFrom(golden);
        check("robot_id, position, speed, battery and timestamp as written by C++",
                t.getRobotId().equals("robot-1") && t.getPositionX() == 1.5 && t.getPositionY() == -2.25 && t.getSpeed() == 0.5
                        && t.getBattery() == 87.5 && t.getTimestamp() == 123456789L);
        check("optional fields present with their values (nearest 2.75, body yaw -0.5)",
                t.hasNearestObstacleDistance() && t.getNearestObstacleDistance() == 2.75 && t.hasBodyYawRad() && t.getBodyYawRad() == -0.5);
        check("emergency_stop true, local_stop_cause PATH_BLOCKED, active_command_id 42",
                t.getEmergencyStop() && t.getLocalStopCause() == LocalStopCause.LOCAL_STOP_CAUSE_PATH_BLOCKED && t.getActiveCommandId() == 42L);
        check("Java serialises the parsed message to the same bytes (" + golden.length + ")", Arrays.equals(t.toByteArray(), golden));
    }

    /** Package F: three PRESENT zeros - robot_id "robot-1", timestamp 0, nearest_obstacle_distance 0.0, body_yaw_rad 0.0.
     *  Keep identical to kGoldenZerosHex in cpp-agent/tests/wire_test.cpp. */
    static final String GOLDEN_ZEROS_HEX = "0a07726f626f742d313000390000000000000000590000000000000000";

    private static void b2_goldenPresentZeros() throws Exception {
        header("B2 (package F): the golden bytes with a present timestamp 0 (and present 0.0 optionals) agree with C++");
        byte[] golden = fromHex(GOLDEN_ZEROS_HEX);
        Telemetry t = Telemetry.parseFrom(golden);
        check("timestamp 0 is PRESENT (hasTimestamp), not 'unset'", t.hasTimestamp() && t.getTimestamp() == 0L && t.getRobotId().equals("robot-1"));
        check("nearest_obstacle_distance 0.0 and body_yaw_rad 0.0 are PRESENT",
                t.hasNearestObstacleDistance() && t.getNearestObstacleDistance() == 0.0 && t.hasBodyYawRad() && t.getBodyYawRad() == 0.0);
        Telemetry built = Telemetry.newBuilder().setRobotId("robot-1").setTimestamp(0).setNearestObstacleDistance(0.0).setBodyYawRad(0.0).build();
        check("Java writes the same " + golden.length + " bytes for the same three present zeros", Arrays.equals(built.toByteArray(), golden));
        check("a message that never set the timestamp has none (hasTimestamp false), even though getTimestamp() reads 0",
                !Telemetry.newBuilder().setRobotId("robot-1").build().hasTimestamp());
    }

    // ------------------------------------------------------------------
    // T, S - package F: timestamp presence and the per-stream epoch of the pose history
    // ------------------------------------------------------------------
    private static void t1_timestampPresence() {
        header("T1 (package F): a present timestamp is recorded whatever its value (0, negative); an absent one is not");
        RobotChannelService svc = new RobotChannelService();
        MissionManager mm = svc.getMissionManager();
        mm.graph().setClock(new MutableClock(T0));
        Capture cap = Capture.start();
        StreamObserver<Telemetry> s = svc.connect(new Commands());
        s.onNext(tel(0.0, 0.0, 0, null));                        // a robot clock that starts at 0 (ManualClock, the co-simulation)
        s.onNext(tel(0.2, 0.0, 200, null));
        StreamObserver<Telemetry> other = svc.connect(new Commands());
        other.onNext(tel("robot-7", 1.0, 0.0, -400, null));     // negative instants of an arbitrary epoch
        other.onNext(tel("robot-7", 1.2, 0.0, -200, null));
        s.onNext(telWithoutTimestamp(0.4, 0.0));
        String log = cap.stop();
        PoseHistory.Lookup at0 = mm.poseAt("robot-1", 0);
        PoseHistory.Lookup at100 = mm.poseAt("robot-1", 100);
        check("timestamp 0 is recorded: an exact lookup at 0 returns it (got " + at0.status + ", oldest " + at0.oldestMs + ")",
                at0.status == PoseHistory.Status.OK_EXACT && near(at0.pose.x, 0.0) && Long.valueOf(0).equals(at0.oldestMs));
        check("... and 100 ms lies between the samples at 0 and 200 (x " + fmt(at100.pose == null ? Double.NaN : at100.pose.x) + ")",
                at100.status == PoseHistory.Status.OK_INTERPOLATED && near(at100.pose.x, 0.1));
        PoseHistory.Lookup atMinus300 = mm.poseAt("robot-7", -300);
        check("negative timestamps are recorded: -400 exact, -300 interpolated (x " + fmt(atMinus300.pose == null ? Double.NaN : atMinus300.pose.x) + ")",
                mm.poseAt("robot-7", -400).status == PoseHistory.Status.OK_EXACT && atMinus300.status == PoseHistory.Status.OK_INTERPOLATED
                        && near(atMinus300.pose.x, 1.1));
        check("an ABSENT timestamp is not recorded (newest still 200), counted (" + svc.debugTelemetryWithoutTimestamp()
                        + ") and logged once (" + count(log, "carries no robot timestamp") + " line)",
                Long.valueOf(200).equals(mm.poseAt("robot-1", 200).newestMs) && mm.poseHistorySnapshot("robot-1").samples.size() == 2
                        && svc.debugTelemetryWithoutTimestamp() == 1 && count(log, "carries no robot timestamp") == 1);
    }

    private static void s1_streamEpochs() {
        header("S1 (package F): each stream is an epoch - the newest stream of a robot wins; a late message of an older one changes nothing");
        RobotChannelService svc = new RobotChannelService();
        MissionManager mm = svc.getMissionManager();
        mm.graph().setClock(new MutableClock(T0));
        Capture cap = Capture.start();
        StreamObserver<Telemetry> old = svc.connect(new Commands());
        old.onNext(tel(0.0, 0.0, 5000, null));
        old.onNext(tel(0.2, 0.0, 5200, null));
        PoseHistory.Snapshot first = mm.poseHistorySnapshot("robot-1");
        StreamObserver<Telemetry> fresh = svc.connect(new Commands());   // the robot restarted: its new clock starts much lower
        fresh.onNext(tel(3.0, 0.0, 100, null));
        PoseHistory.Snapshot afterBump = mm.poseHistorySnapshot("robot-1");
        old.onNext(tel(0.4, 0.0, 5400, null));                            // late, in-flight messages of the old stream
        old.onNext(tel(0.6, 0.0, 5600, null));
        PoseHistory.Snapshot afterLate = mm.poseHistorySnapshot("robot-1");
        fresh.onNext(tel(3.2, 0.0, 300, null));
        PoseHistory.Snapshot end = mm.poseHistorySnapshot("robot-1");
        String log = cap.stop();
        check("the new stream's first sample (100 ms, far below 5200) is accepted and replaces the old epoch's samples (epoch "
                        + first.epoch + " -> " + afterBump.epoch + ", samples " + times(afterBump) + ")",
                afterBump.epoch > first.epoch && times(afterBump).equals(List.of(100L)) && near(afterBump.samples.get(0).x, 3.0));
        check("late messages of the old stream after that are rejected (REJECTED_OLDER_EPOCH " + afterLate.stats.olderEpoch
                        + ") and leave the history unchanged (" + times(afterLate) + ")",
                afterLate.stats.olderEpoch == 2 && times(afterLate).equals(times(afterBump)) && afterLate.epoch == afterBump.epoch);
        check("the new stream keeps recording (" + times(end) + ") and the old one is logged once ("
                        + count(log, "is older than the robot's newest stream") + " line)",
                times(end).equals(List.of(100L, 300L)) && count(log, "is older than the robot's newest stream") == 1);

        RobotChannelService svc2 = new RobotChannelService();
        MissionManager mm2 = svc2.getMissionManager();
        mm2.graph().setClock(new MutableClock(T0));
        Capture cap2 = Capture.start();
        StreamObserver<Telemetry> r2 = svc2.connect(new Commands());
        r2.onNext(tel("robot-2", 7.0, 0.0, 9000, null));
        StreamObserver<Telemetry> a = svc2.connect(new Commands());
        StreamObserver<Telemetry> b = svc2.connect(new Commands());       // created after a: the newer stream of robot-1
        for (int i = 0; i < 3; i++) {
            a.onNext(tel(1.0, 0.0, 1000 + 200L * i, null));
            b.onNext(tel(2.0, 0.0, 50 + 200L * i, null));
        }
        r2.onNext(tel("robot-2", 7.2, 0.0, 9200, null));
        cap2.stop();
        PoseHistory.Snapshot overlapped = mm2.poseHistorySnapshot("robot-1");
        boolean allFromB = overlapped.samples.stream().allMatch(p -> p.x == 2.0);
        check("two overlapping streams of one robot: the newer wins - stored " + times(overlapped) + ", all from it ("
                        + allFromB + "), the older's " + overlapped.stats.olderEpoch + " later messages rejected",
                times(overlapped).equals(List.of(50L, 250L, 450L)) && allFromB && overlapped.stats.olderEpoch == 2);
        PoseHistory.Snapshot robot2 = mm2.poseHistorySnapshot("robot-2");
        check("two robots stay independent: robot-2 keeps its own epoch and samples " + times(robot2) + " while robot-1's streams change",
                times(robot2).equals(List.of(9000L, 9200L)) && robot2.epoch != overlapped.epoch && robot2.stats.olderEpoch == 0);
    }

    private static void s2_concurrentRecordersFromTwoEpochs() throws Exception {
        header("S2 (package F): concurrent recorders from two epochs (2 threads each) - afterwards ONE epoch, strictly increasing");
        MissionManager mm = new MissionManager(MapLoader.loadFromClasspath("maps/mission_map.json"), new AStarRouter());
        final int perThread = 20_000;
        java.util.concurrent.CountDownLatch go = new java.util.concurrent.CountDownLatch(1);
        java.util.concurrent.atomic.AtomicLong clock1 = new java.util.concurrent.atomic.AtomicLong();
        java.util.concurrent.atomic.AtomicLong clock2 = new java.util.concurrent.atomic.AtomicLong();
        ExecutorService pool = Executors.newFixedThreadPool(4);
        List<Future<?>> recorders = new ArrayList<>();
        for (int k = 0; k < 4; k++) {
            final long epoch = k < 2 ? 1 : 2;                                     // epoch 2 samples carry x = 2.0
            final java.util.concurrent.atomic.AtomicLong clock = k < 2 ? clock1 : clock2;
            recorders.add(pool.submit(() -> {
                go.await();
                for (int i = 0; i < perThread; i++) {
                    mm.recordPose("robot-1", epoch, clock.addAndGet(10), (double) epoch, 0.0, null);
                }
                return null;
            }));
        }
        go.countDown();
        boolean finished = true;
        try {
            for (Future<?> f : recorders) { f.get(60, TimeUnit.SECONDS); }
        } catch (Exception e) {
            finished = false;
        } finally {
            pool.shutdownNow();
        }
        PoseHistory.Snapshot s = mm.poseHistorySnapshot("robot-1");
        boolean oneEpoch = s.epoch == 2 && s.samples.stream().allMatch(p -> p.x == 2.0);
        boolean increasing = true;
        for (int i = 1; i < s.samples.size(); i++) { increasing &= s.samples.get(i).timestampMs > s.samples.get(i - 1).timestampMs; }
        check("4 recorders finished within 60 s, every record() call accounted for (" + s.stats.total() + " of " + 4 * perThread + ")",
                finished && s.stats.total() == 4L * perThread);
        check("every stored sample belongs to ONE epoch (epoch " + s.epoch + ", all x = 2.0: " + oneEpoch + "; older-epoch rejections "
                        + s.stats.olderEpoch + ", out of order " + s.stats.outOfOrder + ")", oneEpoch);
        check("the stored series is strictly increasing and bounded (" + s.samples.size() + " samples)",
                increasing && !s.samples.isEmpty() && s.samples.size() <= PoseHistory.DEFAULT_CAPACITY);
    }

    private static List<Long> times(PoseHistory.Snapshot s) {
        List<Long> out = new ArrayList<>();
        for (PoseHistory.Pose p : s.samples) { out.add(p.timestampMs); }
        return out;
    }

    private static byte[] fromHex(String hex) {
        byte[] out = new byte[hex.length() / 2];
        for (int i = 0; i < out.length; i++) {
            out[i] = (byte) Integer.parseInt(hex.substring(2 * i, 2 * i + 2), 16);
        }
        return out;
    }

    // ------------------------------------------------------------------
    // helpers
    // ------------------------------------------------------------------
    private static Telemetry tel(double x, double y, long robotTimestampMs, Double yaw) {
        return tel("robot-1", x, y, robotTimestampMs, yaw);
    }

    private static Telemetry tel(String robotId, double x, double y, long robotTimestampMs, Double yaw) {
        Telemetry.Builder b = Telemetry.newBuilder().setRobotId(robotId).setPositionX(x).setPositionY(y)
                .setSpeed(1.0).setBattery(90.0).setTimestamp(robotTimestampMs).setEmergencyStop(false);
        if (yaw != null) { b.setBodyYawRad(yaw); }
        return b.build();
    }

    /** A message whose timestamp field is ABSENT (explicit presence since package F; 0 is a valid instant). */
    private static Telemetry telWithoutTimestamp(double x, double y) {
        return Telemetry.newBuilder().setRobotId("robot-1").setPositionX(x).setPositionY(y)
                .setSpeed(1.0).setBattery(90.0).setEmergencyStop(false).build();
    }

    /** Records the commands a stream receives, as "TYPE (x, y) speed id". */
    private static final class Commands implements StreamObserver<Command> {
        private final List<String> received = Collections.synchronizedList(new ArrayList<>());
        @Override public void onNext(Command c) {
            received.add(c.getType() + (c.hasTarget() ? " (" + c.getTarget().getX() + ", " + c.getTarget().getY() + ")" : "")
                    + " " + c.getTargetSpeed() + " id=" + c.getCommandId());
        }
        @Override public void onError(Throwable t) { }
        @Override public void onCompleted() { }
        List<String> list() { synchronized (received) { return new ArrayList<>(received); } }
    }

    /** Captures System.out while the service under test prints its usual per-telemetry lines. */
    private static final class Capture {
        private final PrintStream original = System.out;
        private final ByteArrayOutputStream buffer = new ByteArrayOutputStream();

        static Capture start() {
            Capture c = new Capture();
            System.setOut(new PrintStream(c.buffer, true, StandardCharsets.UTF_8));
            return c;
        }

        String stop() {
            System.out.flush();
            System.setOut(original);
            return buffer.toString(StandardCharsets.UTF_8);
        }
    }

    private static int count(String text, String needle) {
        int n = 0;
        for (int i = text.indexOf(needle); i >= 0; i = text.indexOf(needle, i + 1)) { n++; }
        return n;
    }

    private static String yawText(PoseHistory.Lookup l) {
        return l.pose == null || l.pose.yawRad == null ? "absent" : String.format(java.util.Locale.ROOT, "%.3f deg", Math.toDegrees(l.pose.yawRad));
    }

    private static boolean near(double a, double b) { return Math.abs(a - b) < 1e-9; }

    private static String fmt(double v) { return String.format(java.util.Locale.ROOT, "%.3f", v); }

    private static void check(String description, boolean condition) {
        if (condition) {
            passCount++;
            System.out.println("  PASS: " + description);
        } else {
            failCount++;
            System.out.println("  FAIL: " + description);
        }
    }

    private static void header(String title) {
        System.out.println();
        System.out.println("=== " + title + " ===");
    }
}
