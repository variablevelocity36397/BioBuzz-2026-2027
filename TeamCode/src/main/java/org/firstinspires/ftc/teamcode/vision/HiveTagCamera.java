package org.firstinspires.ftc.teamcode.vision;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Position;

/** Limelight hive-tag finder. Picks our alliance's cell and reports the average tx/ty of its visible tags. */
public class HiveTagCamera {
    public static final int PIPELINE = 6;
    // BIOBUZZ hive tags: red cells 30-33, 34-37; blue cells 38-41, 42-45
    public static final int FIRST_TAG = 30;
    public static final int TAGS_PER_CELL = 4;
    // Tags tracked for tag-space aiming (team's pick 2026-12-04), on different hive cells (red: 35 nectar side, 32 the other side); each has its own table columns, whichever is seen is used.
    // Same index = mirror pair (field rotated 180 deg), so rows recorded on red also work on blue.
    public static final int[] TRACKED_TAGS_RED = {32, 35};
    public static final int[] TRACKED_TAGS_BLUE = {40, 43};
    // GUESS: smoothing time constant (s) of the 3D camera pose = how far it lags while driving. Time-based, so the lag
    // stays this long whatever the Limelight's frame rate; kept under 0.2 s (camera is for slow/still shooting, odo covers
    // fast driving). Too high = hood/speed lag behind; too low = hood/speed jitter from 3D noise.
    // tx is not smoothed (the turret loop needs it fresh).
    public static final double CAM_FILTER_TAU_S = 0.15;
    // GUESS: frames older than this (ms) don't count as seeing the tag. Too low = camera never used; too high = aims at old frames
    public static final double MAX_FRAME_AGE_MS = 100;

    private final Limelight3A limelight;
    private double tx, ty, targetArea, latencyMs;
    private String tagIds = "";
    private long frameAgeMs;
    private int tagCount;
    private double lastFrameTime = Double.NaN;
    /** One tracked tag: last seen tx, area and (low-passed) camera position in its tag space. */
    private static class Tracked {
        boolean seen;
        double tx, area, x, y, z;
        final ElapsedTime since = new ElapsedTime(); // time between readings, for the filter
    }

    private final Tracked[] tracked = {new Tracked(), new Tracked()};

    public HiveTagCamera(HardwareMap hw) {
        limelight = hw.get(Limelight3A.class, "limelight");
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(PIPELINE);
        limelight.start();
    }

    /**
     * Reads the latest frame. Returns true only for a new frame, so the caller never applies one frame twice.
     * Only the given cell is averaged (averaging both would aim at the wall between them). The caller picks it, so the
     * far cell's tags seen through the hive are never used. cell 0 = first 4 tags (red 30-33, blue 38-41), 1 = next 4.
     */
    public boolean update(boolean red, int cell) {
        LLResult result = limelight.getLatestResult();
        if (result == null) return false;
        frameAgeMs = result.getStaleness();
        if (result.getTimestamp() == lastFrameTime) return false;
        lastFrameTime = result.getTimestamp();
        // How long ago the picture was taken: exposure + processing + time since it reached the hub
        latencyMs = frameAgeMs + result.getCaptureLatency() + result.getTargetingLatency();

        int first = red ? FIRST_TAG : FIRST_TAG + 2 * TAGS_PER_CELL; // each alliance has 2 cells
        int[] count = new int[2];
        double[] sumTx = new double[2], sumTy = new double[2], area = new double[2];
        String[] ids = {"", ""};
        int[] trackedIds = red ? TRACKED_TAGS_RED : TRACKED_TAGS_BLUE;
        boolean[] wasSeen = new boolean[tracked.length];
        for (int i = 0; i < tracked.length; i++) {
            wasSeen[i] = tracked[i].seen;
            tracked[i].seen = false;
        }
        if (result.isValid()) {
            for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
                int id = tag.getFiducialId();
                for (int i = 0; i < tracked.length; i++) if (id == trackedIds[i]) readTracked(tracked[i], tag, wasSeen[i]);
                if (id < first || id >= first + 2 * TAGS_PER_CELL) continue;
                int c = (id - first) / TAGS_PER_CELL;
                count[c]++;
                sumTx[c] += tag.getTargetXDegrees();
                sumTy[c] += tag.getTargetYDegrees();
                ids[c] += id + " ";
                area[c] += tag.getTargetArea();
            }
        }
        tagCount = count[cell];
        tagIds = ids[cell];
        targetArea = area[cell];
        if (!hasTarget()) {
            tx = ty = 0; // don't show a stale tx
        } else {
            tx = sumTx[cell] / count[cell];
            ty = sumTy[cell] / count[cell];
        }
        return true;
    }

    /**
     * Camera position relative to a tracked tag (Limelight target space, inches). Relative to the tag itself, so it
     * doesn't care how high the hive is. Needs Full 3D on in the pipeline; without it the pose is all zeros -> not seen.
     */
    private static void readTracked(Tracked t, LLResultTypes.FiducialResult tag, boolean wasSeen) {
        Position p = tag.getCameraPoseTargetSpace().getPosition().toUnit(DistanceUnit.INCH);
        if (p.x == 0 && p.y == 0 && p.z == 0) return;
        t.seen = true;
        t.tx = tag.getTargetXDegrees();
        t.area = tag.getTargetArea();
        // freshly reacquired: start from this frame, not old values
        double a = wasSeen ? 1 - Math.exp(-t.since.seconds() / CAM_FILTER_TAU_S) : 1;
        t.since.reset();
        t.x += a * (p.x - t.x);
        t.y += a * (p.y - t.y);
        t.z += a * (p.z - t.z);
    }

    /** Tracked tag i (index into TRACKED_TAGS_*) seen in a frame that isn't stale (catches an unplugged/frozen Limelight). */
    public boolean trackedFresh(int i) { return tracked[i].seen && frameAgeMs < MAX_FRAME_AGE_MS; }
    /** Getters below hold the last seen values of tracked tag i. */
    public double getTrackedTx(int i) { return tracked[i].tx; }
    /** Tag size in the image (% of frame): bigger = closer / more head-on = less 3D noise. */
    public double getTrackedArea(int i) { return tracked[i].area; }
    /** Camera in tag space (inches, low-passed): x and z are horizontal (used as table keys), y is height (telemetry only). */
    public double getCamX(int i) { return tracked[i].x; }
    public double getCamY(int i) { return tracked[i].y; }
    public double getCamZ(int i) { return tracked[i].z; }

    public boolean hasTarget() { return tagCount > 0; }
    public double getTx() { return tx; }
    public double getTy() { return ty; }
    public int getTagCount() { return tagCount; }
    /** IDs of the tags seen in the cell being aimed at. */
    public String getTagIds() { return tagIds; }
    public double getTargetArea() { return targetArea; }
    /** How old the latest Limelight frame is when it reached the hub. */
    public long getFrameAgeMs() { return frameAgeMs; }
    /** How long ago the latest frame's picture was taken (ms). */
    public double getLatencyMs() { return latencyMs; }
}
