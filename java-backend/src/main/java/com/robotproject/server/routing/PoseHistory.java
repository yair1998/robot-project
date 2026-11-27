package com.robotproject.server.routing;

/**
 * Bounded pose history of ONE robot, on that robot's clock: Telemetry.timestamp, milliseconds, arbitrary epoch (0 and
 * negative values are valid instants), valid within one robot process. Robot timestamps are never compared with Java's
 * own clock; Java's receipt time stays the liveness signal elsewhere. Stream epochs: a restarted or reconnected robot
 * arrives on a new gRPC stream whose clock may start lower; {@link #record(long, long, double, double, Double)} tags each
 * sample with the epoch of the stream it came on, and the newest stream wins (an older stream's late message is rejected
 * and changes nothing). Same contract as
 * cpp-agent/src/core/pose_history.h: exact or interpolated lookups between adjacent samples at most maxGapMs apart, never
 * extrapolated, explicit refusals; yaw along the shortest arc in (-pi, pi], absent when unknown or ambiguous.
 *
 * Pure: no gRPC types and no MissionManager calls. Its monitor is held only inside these methods and never while calling
 * out, so it adds no edge to the lock order (L1-L3). Advisory: nothing in Java reads it to decide anything yet.
 * Defaults are UNCALIBRATED: capacity 128; max gap 1000 ms (looser than the robot's 500 ms, because the robot's writer may
 * skip snapshots and the network jitters); max yaw step pi/2.
 */
public final class PoseHistory {

    public enum RecordResult {
        ACCEPTED, DUPLICATE_IGNORED, REJECTED_OUT_OF_ORDER, REJECTED_CONFLICTING_DUPLICATE, REJECTED_INVALID,
        REJECTED_OLDER_EPOCH   // from a stream older than the newest one this robot recorded from
    }

    public enum Status { OK_EXACT, OK_INTERPOLATED, EMPTY, TOO_OLD, TOO_NEW, GAP_TOO_LARGE }

    /** A pose in the world frame at a robot-clock time; yawRad null = unknown. */
    public static final class Pose {
        public final long timestampMs;
        public final double x;
        public final double y;
        public final Double yawRad;

        Pose(long timestampMs, double x, double y, Double yawRad) {
            this.timestampMs = timestampMs;
            this.x = x;
            this.y = y;
            this.yawRad = yawRad;
        }
    }

    /** pose is set only for OK_*; oldestMs / newestMs describe the window at lookup time (null when empty). */
    public static final class Lookup {
        public final Status status;
        public final Pose pose;
        public final Long oldestMs;
        public final Long newestMs;

        Lookup(Status status, Pose pose, Long oldestMs, Long newestMs) {
            this.status = status;
            this.pose = pose;
            this.oldestMs = oldestMs;
            this.newestMs = newestMs;
        }

        public boolean ok() { return status == Status.OK_EXACT || status == Status.OK_INTERPOLATED; }
    }

    /** Rejections are counted for diagnostics, never thrown. */
    public static final class Stats {
        public final long accepted;
        public final long duplicates;
        public final long conflicting;
        public final long outOfOrder;
        public final long invalid;
        public final long olderEpoch;

        Stats(long accepted, long duplicates, long conflicting, long outOfOrder, long invalid, long olderEpoch) {
            this.accepted = accepted;
            this.duplicates = duplicates;
            this.conflicting = conflicting;
            this.outOfOrder = outOfOrder;
            this.invalid = invalid;
            this.olderEpoch = olderEpoch;
        }

        /** Every record() call ends in exactly one of these. */
        public long total() { return accepted + duplicates + conflicting + outOfOrder + invalid + olderEpoch; }
    }

    /** A consistent copy taken under the monitor: the stream epoch (NO_EPOCH before any), the samples oldest first, the counters. */
    public static final class Snapshot {
        public final long epoch;
        public final java.util.List<Pose> samples;
        public final Stats stats;

        Snapshot(long epoch, java.util.List<Pose> samples, Stats stats) {
            this.epoch = epoch;
            this.samples = samples;
            this.stats = stats;
        }
    }

    /** The epoch of a history that has not recorded from any stream yet; stream epochs are greater. */
    public static final long NO_EPOCH = Long.MIN_VALUE;

    public static final int DEFAULT_CAPACITY = 128;
    public static final long DEFAULT_MAX_GAP_MS = 1000;
    public static final double DEFAULT_MAX_YAW_STEP_RAD = Math.PI / 2;

    private final long maxGapMs;
    private final double maxYawStepRad;
    private final long[] times;        // a fixed ring: record() never allocates
    private final double[] xs;
    private final double[] ys;
    private final Double[] yaws;
    private int head;                  // index of the oldest sample
    private int count;
    private long epoch = NO_EPOCH;     // the stream every stored sample came on
    private long accepted;
    private long duplicates;
    private long conflicting;
    private long outOfOrder;
    private long invalid;
    private long olderEpoch;

    public PoseHistory() {
        this(DEFAULT_CAPACITY, DEFAULT_MAX_GAP_MS, DEFAULT_MAX_YAW_STEP_RAD);
    }

    public PoseHistory(int capacity, long maxGapMs, double maxYawStepRad) {
        int slots = Math.max(capacity, 1);
        this.maxGapMs = maxGapMs;
        this.maxYawStepRad = maxYawStepRad;
        this.times = new long[slots];
        this.xs = new double[slots];
        this.ys = new double[slots];
        this.yaws = new Double[slots];
    }

    /**
     * Records a sample that arrived on stream {@code streamEpoch}, atomically under this history's monitor: a GREATER epoch
     * first clears every sample (a new stream is a new epoch of the robot's clock, whose timestamps may start lower), an
     * EQUAL epoch records as {@link #record(long, double, double, Double)}, a SMALLER epoch is REJECTED_OLDER_EPOCH and
     * changes nothing. The newest stream wins, as in RobotChannelService's connection map.
     */
    public synchronized RecordResult record(long streamEpoch, long robotTimestampMs, double x, double y, Double yawRad) {
        if (streamEpoch < epoch) {
            olderEpoch++;
            return RecordResult.REJECTED_OLDER_EPOCH;
        }
        if (streamEpoch > epoch) {
            clearSamples();
            epoch = streamEpoch;
        }
        return record(robotTimestampMs, x, y, yawRad);
    }

    /** Records a sample in the current epoch. */
    public synchronized RecordResult record(long robotTimestampMs, double x, double y, Double yawRad) {
        if (!Double.isFinite(x) || !Double.isFinite(y) || (yawRad != null && !Double.isFinite(yawRad))) {
            invalid++;
            return RecordResult.REJECTED_INVALID;
        }
        Double yaw = yawRad == null ? null : normalizeAngle(yawRad);
        if (count > 0) {
            int newest = slot(count - 1);
            if (robotTimestampMs < times[newest]) {
                outOfOrder++;
                return RecordResult.REJECTED_OUT_OF_ORDER;
            }
            if (robotTimestampMs == times[newest]) {
                if (x == xs[newest] && y == ys[newest] && sameYaw(yaw, yaws[newest])) {
                    duplicates++;
                    return RecordResult.DUPLICATE_IGNORED;
                }
                conflicting++;
                return RecordResult.REJECTED_CONFLICTING_DUPLICATE;
            }
        }
        int target;
        if (count < times.length) {
            target = slot(count);
            count++;
        } else {
            target = head;                         // the ring is full: the oldest sample is evicted
            head = (head + 1) % times.length;
        }
        times[target] = robotTimestampMs;
        xs[target] = x;
        ys[target] = y;
        yaws[target] = yaw;
        accepted++;
        return RecordResult.ACCEPTED;
    }

    public synchronized Lookup poseAt(long robotTimestampMs) {
        if (count == 0) {
            return new Lookup(Status.EMPTY, null, null, null);
        }
        Long oldest = times[slot(0)];
        Long newest = times[slot(count - 1)];
        if (robotTimestampMs < oldest) {
            return new Lookup(Status.TOO_OLD, null, oldest, newest);
        }
        if (robotTimestampMs > newest) {
            return new Lookup(Status.TOO_NEW, null, oldest, newest);   // never extrapolated
        }
        int lo = 0;                                // the first sample at or after the query time
        int hi = count - 1;
        while (lo < hi) {
            int mid = (lo + hi) >>> 1;
            if (times[slot(mid)] < robotTimestampMs) {
                lo = mid + 1;
            } else {
                hi = mid;
            }
        }
        int b = slot(lo);
        if (times[b] == robotTimestampMs) {
            return new Lookup(Status.OK_EXACT, new Pose(robotTimestampMs, xs[b], ys[b], yaws[b]), oldest, newest);
        }
        int a = slot(lo - 1);                      // lo >= 1: the query is after the oldest sample
        long gap = times[b] - times[a];
        if (gap > maxGapMs) {
            return new Lookup(Status.GAP_TOO_LARGE, null, oldest, newest);
        }
        double f = (double) (robotTimestampMs - times[a]) / gap;
        Double yaw = null;
        if (yaws[a] != null && yaws[b] != null) {
            double step = normalizeAngle(yaws[b] - yaws[a]);                    // the shortest arc
            if (Math.abs(step) < Math.min(maxYawStepRad, Math.PI)) {           // exactly 180 deg is always ambiguous
                yaw = normalizeAngle(yaws[a] + f * step);
            }
        }
        Pose pose = new Pose(robotTimestampMs, xs[a] + f * (xs[b] - xs[a]), ys[a] + f * (ys[b] - ys[a]), yaw);
        return new Lookup(Status.OK_INTERPOLATED, pose, oldest, newest);
    }

    /** Every sample goes; the epoch and the counters stay (a stream change clears by itself: see the epoch-tagged record). */
    public synchronized void clear() {
        clearSamples();
    }

    public synchronized int size() { return count; }

    public synchronized Long oldestMs() { return count == 0 ? null : times[slot(0)]; }

    public synchronized Long newestMs() { return count == 0 ? null : times[slot(count - 1)]; }

    public synchronized long epoch() { return epoch; }

    public synchronized Stats stats() { return new Stats(accepted, duplicates, conflicting, outOfOrder, invalid, olderEpoch); }

    public synchronized Snapshot snapshot() {
        java.util.List<Pose> samples = new java.util.ArrayList<>(count);
        for (int i = 0; i < count; i++) {
            int s = slot(i);
            samples.add(new Pose(times[s], xs[s], ys[s], yaws[s]));
        }
        return new Snapshot(epoch, java.util.Collections.unmodifiableList(samples), stats());
    }

    /** An angle mapped to (-pi, pi]; radians, counter-clockwise from +x (the robot's convention). */
    public static double normalizeAngle(double radians) {
        double r = Math.IEEEremainder(radians, 2 * Math.PI);   // [-pi, pi]
        return r <= -Math.PI ? r + 2 * Math.PI : r;
    }

    private int slot(int i) { return (head + i) % times.length; }   // the i-th oldest sample; monitor held

    private void clearSamples() {                                    // monitor held
        head = 0;
        count = 0;
        java.util.Arrays.fill(yaws, null);
    }

    private static boolean sameYaw(Double a, Double b) {
        return a == null ? b == null : b != null && a.doubleValue() == b.doubleValue();
    }
}
