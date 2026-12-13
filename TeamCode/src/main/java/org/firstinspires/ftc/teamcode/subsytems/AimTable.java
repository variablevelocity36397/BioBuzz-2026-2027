package org.firstinspires.ftc.teamcode.subsytems;

import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.IOException;
import java.io.InputStream;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;
import java.util.Scanner;
import java.util.function.ToDoubleFunction;

/**
 * Odometry aim lookup table: recorded shots (pose, turret, hood, velocity) saved as CSV on the Control Hub.
 * Rows are kept in the red frame; blue is the field rotated 180 deg about (72, 72) (BIOBUZZ is point-symmetric).
 * Heading is converted, not matched: each row stores field aim = heading + turret, so it works at any heading.
 * Field frame = Pedro (inches, heading CCW, radians in Pose). Turret 0 = front, + = left.
 * Rows may also hold the camera's view of each tracked hive tag (HiveTagCamera.TRACKED_TAGS_*): camX, camZ in that
 * tag's space and tagTx at the right aim; NaN = tag not seen when recorded. CSV: 6 odo columns, then camX,camZ,tagTx
 * for tag 0, then for tag 1. Tag space has no alliance or field pose, so those columns are used as-is.
 */
public class AimTable {
    public enum Alliance {
        // Garden start poses. Red faces +y (90, "forward" in the visualizer). Was 180 until 2026-12-05, which turned the
        // whole odo frame 90 deg (rows recorded then were converted). Blue = red rotated 180 deg about (72, 72).
        RED(new Pose(10.1, 13.6, Math.toRadians(90))), // measured 2026-12-12, was (14, 10.9) then (10.1, 13.7); table rows shifted to match
        BLUE(new Pose(133.9, 130.4, Math.toRadians(-90)));

        public final Pose start;

        Alliance(Pose start) { this.start = start; }
    }

    // Rows load ONLY from the backup in the app (TeamCode/src/main/assets/aimtable-backup.csv, ships with each build;
    // user 2026-12-05). Recorded shots are saved to FILE on the Control Hub; copy them into the backup to use them.
    public static final String BACKUP_ASSET = "aimtable-backup.csv";
    public static final File FILE = new File(AppUtil.ROOT_FOLDER, "aimtable.csv");
    public static final double PIVOT_FORWARD = -1; // turret pivot is 1 in behind the robot center
    public static final int NEAREST = 3;           // rows blended when outside the recorded area
    public static final int CANDIDATES = 8;        // nearest rows searched for a surrounding triangle
    public static final double MIN_AREA = 1;       // in^2; thinner triangles are skipped as collinear
    public static final double EXACT = 0.5;        // closer than this (in) uses that row as-is
    public static final int TAGS = 2;              // tracked tags per alliance (HiveTagCamera.TRACKED_TAGS_*)

    // Hood: start pos 0.45 = 30 deg, each 0.11 = 6 deg, top 1.0 = 60 deg (same as Teleop)
    public static final double HOOD_MIN_DEG = 30, HOOD_MAX_DEG = 60, HOOD_STEP_DEG = 6;
    public static final double[] HOOD_STEPS_DEG = {1, 5, 10}; // tuner hood step choices
    public static final double HOOD_MIN_POS = 0.45, HOOD_MAX_POS = 1.0, HOOD_STEP_POS = 0.11;

    public static double hoodServo(double deg) {
        return Range.clip(HOOD_MIN_POS + (deg - HOOD_MIN_DEG) / HOOD_STEP_DEG * HOOD_STEP_POS, HOOD_MIN_POS, HOOD_MAX_POS);
    }

    /** One recorded shot, red frame. */
    public static class Row {
        public final double x, y, headingDeg, turretDeg, hoodDeg, velocity;
        public final double[] camX, camZ, tagTx; // per tracked tag; NaN = that tag not seen at record time
        final double pivotX, pivotY, fieldDeg;

        public Row(double x, double y, double headingDeg, double turretDeg, double hoodDeg, double velocity,
                   double[] camX, double[] camZ, double[] tagTx) {
            this.x = x; this.y = y; this.headingDeg = headingDeg;
            this.turretDeg = turretDeg; this.hoodDeg = hoodDeg; this.velocity = velocity;
            this.camX = camX.clone(); this.camZ = camZ.clone(); this.tagTx = tagTx.clone();
            Pose pivot = pivot(new Pose(x, y, Math.toRadians(headingDeg)));
            pivotX = pivot.x();
            pivotY = pivot.y();
            fieldDeg = headingDeg + turretDeg;
        }

        @Override
        public String toString() {
            StringBuilder sb = new StringBuilder(String.format(Locale.US, "%.2f,%.2f,%.2f,%.2f,%.2f,%.1f",
                    x, y, headingDeg, turretDeg, hoodDeg, velocity));
            for (int i = 0; i < TAGS; i++) sb.append(String.format(Locale.US, ",%.2f,%.2f,%.2f", camX[i], camZ[i], tagTx[i]));
            return sb.toString();
        }

        boolean hasTag(int i) { return !Double.isNaN(camX[i]) && !Double.isNaN(camZ[i]) && !Double.isNaN(tagTx[i]); }
    }

    /** Tag lookup result: hood, velocity, and the tx the tracked tag should read when the turret is aimed right. */
    public static class TagAim {
        public final double tagTx, hoodDeg, velocity;

        public TagAim(double tagTx, double hoodDeg, double velocity) {
            this.tagTx = tagTx; this.hoodDeg = hoodDeg; this.velocity = velocity;
        }
    }

    /** Lookup result: turret is robot-relative and NOT clipped (Turret clips to its soft limits). */
    public static class Aim {
        public final double turretDeg, hoodDeg, velocity;

        Aim(double turretDeg, double hoodDeg, double velocity) {
            this.turretDeg = turretDeg; this.hoodDeg = hoodDeg; this.velocity = velocity;
        }
    }

    private final List<Row> rows = new ArrayList<>();
    private final List<Row> recorded = new ArrayList<>(); // shots saved this session; only these can be deleted
    private final String fileBefore; // FILE's contents at start, kept so earlier sessions' shots are never overwritten

    public AimTable() {
        load();
        String old = FILE.exists() ? ReadWriteFile.readFile(FILE) : "";
        fileBefore = old.isEmpty() || old.endsWith("\n") ? old : old + "\n";
    }

    public List<Row> rows() { return rows; }

    /** Reloads from the backup asset; a missing asset is an empty table. Bad lines are skipped. 6-column rows = no tag data. */
    public void load() {
        rows.clear();
        String text;
        try (InputStream in = AppUtil.getDefContext().getAssets().open(BACKUP_ASSET);
             Scanner scanner = new Scanner(in, "UTF-8").useDelimiter("\\A")) {
            text = scanner.hasNext() ? scanner.next() : "";
        } catch (IOException e) {
            return;
        }
        for (String line : text.split("\n")) {
            String[] v = line.trim().split(",");
            // 9 columns = an earlier build's single placeholder tag (not one of ours): keep its odo part, drop the camera part
            if (v.length != 6 && v.length != 9 && v.length != 6 + 3 * TAGS) continue;
            try {
                double[] d = new double[6 + 3 * TAGS];
                Arrays.fill(d, Double.NaN);
                int cols = v.length == 9 ? 6 : v.length;
                for (int i = 0; i < cols; i++) d[i] = Double.parseDouble(v[i].trim()); // "NaN" parses back to NaN
                double[] camX = new double[TAGS], camZ = new double[TAGS], tagTx = new double[TAGS];
                for (int i = 0; i < TAGS; i++) {
                    camX[i] = d[6 + 3 * i];
                    camZ[i] = d[7 + 3 * i];
                    tagTx[i] = d[8 + 3 * i];
                }
                rows.add(new Row(d[0], d[1], d[2], d[3], d[4], d[5], camX, camZ, tagTx));
            } catch (NumberFormatException ignored) { }
        }
    }

    /**
     * Saves a shot taken at pose (any alliance; stored in the red frame) plus the camera's tag-space view of each
     * tracked tag (arrays indexed by tag; NaN where a tag isn't seen), appended to FILE and used for aiming until the
     * OpMode ends. Throws if the file can't be written.
     */
    public Row record(Pose pose, Alliance alliance, double turretDeg, double hoodDeg, double velocity,
                      double[] camX, double[] camZ, double[] tagTx) throws IOException {
        Pose red = toRed(pose, alliance);
        Row row = new Row(red.x(), red.y(), Math.toDegrees(red.heading()), turretDeg, hoodDeg, velocity, camX, camZ, tagTx);
        rows.add(row);
        recorded.add(row);
        try {
            save();
        } catch (IOException e) {
            rows.remove(rows.size() - 1); // keep memory matching the file
            recorded.remove(recorded.size() - 1);
            throw e;
        }
        return row;
    }

    /** Deletes the last shot saved this session (never a backup row). Throws if the file can't be written. */
    public void removeLast() throws IOException {
        if (recorded.isEmpty()) return;
        Row removed = recorded.remove(recorded.size() - 1);
        rows.remove(removed);
        try {
            save();
        } catch (IOException e) {
            recorded.add(removed);
            rows.add(removed);
            throw e;
        }
    }

    private void save() throws IOException {
        StringBuilder sb = new StringBuilder(fileBefore);
        for (Row r : recorded) sb.append(r).append('\n');
        ReadWriteFile.writeFileOrThrow(FILE, sb.toString());
    }

    /**
     * Linear interpolation between recorded rows: blends the smallest triangle of rows around the robot by
     * barycentric weights. Outside the recorded area (no surrounding triangle) it falls back to the nearest
     * rows by inverse distance, never extrapolating. Returns null if the table is empty.
     */
    public Aim lookup(Pose pose, Alliance alliance) {
        if (rows.isEmpty()) return null;
        Pose red = toRed(pose, alliance);
        Pose pivot = pivot(red);
        Weights w = interpolate(rows, r -> r.pivotX, r -> r.pivotY, pivot.x(), pivot.y());
        return blend(w.rows, w.w, Math.toDegrees(red.heading()));
    }

    /**
     * Same interpolation in tracked tag i's space, over rows that saw that tag: camera (camX, camZ) relative to the tag
     * -> hood, velocity, and the tx the tag should read at the right aim. Returns null if no row has data for tag i.
     */
    public TagAim lookupTag(int tag, double camX, double camZ) {
        List<Row> tagged = new ArrayList<>();
        for (Row r : rows) if (r.hasTag(tag)) tagged.add(r);
        if (tagged.isEmpty()) return null;
        Weights w = interpolate(tagged, r -> r.camX[tag], r -> r.camZ[tag], camX, camZ);
        double wSum = 0, tx = 0, hood = 0, velocity = 0;
        for (int i = 0; i < w.rows.size(); i++) {
            Row r = w.rows.get(i);
            wSum += w.w[i];
            tx += w.w[i] * r.tagTx[tag];
            hood += w.w[i] * r.hoodDeg;
            velocity += w.w[i] * r.velocity;
        }
        return new TagAim(tx / wSum, hood / wSum, velocity / wSum);
    }

    private static class Weights {
        final List<Row> rows;
        final double[] w;

        Weights(List<Row> rows, double[] w) { this.rows = rows; this.w = w; }
    }

    /** Rows + weights around point (px, py), with each row's coordinates given by fx, fy. rows must not be empty. */
    private static Weights interpolate(List<Row> rows, ToDoubleFunction<Row> fx, ToDoubleFunction<Row> fy,
                                       double px, double py) {
        List<Row> near = new ArrayList<>(rows);
        near.sort((a, b) -> Double.compare(dist(a, fx, fy, px, py), dist(b, fx, fy, px, py)));
        // An exact hit uses that row alone (also avoids dividing by 0)
        if (dist(near.get(0), fx, fy, px, py) < EXACT) return new Weights(near.subList(0, 1), new double[]{1});

        // Smallest triangle (by perimeter) among the nearest rows that contains the point
        int n = Math.min(CANDIDATES, near.size());
        double best = Double.MAX_VALUE;
        Weights tri = null;
        for (int i = 0; i < n; i++)
            for (int j = i + 1; j < n; j++)
                for (int k = j + 1; k < n; k++) {
                    Row a = near.get(i), b = near.get(j), c = near.get(k);
                    double[] w = barycentric(fx.applyAsDouble(a), fy.applyAsDouble(a), fx.applyAsDouble(b),
                            fy.applyAsDouble(b), fx.applyAsDouble(c), fy.applyAsDouble(c), px, py);
                    if (w == null || w[0] < -1e-9 || w[1] < -1e-9 || w[2] < -1e-9) continue;
                    double perimeter = dist(a, fx, fy, fx.applyAsDouble(b), fy.applyAsDouble(b))
                            + dist(b, fx, fy, fx.applyAsDouble(c), fy.applyAsDouble(c))
                            + dist(c, fx, fy, fx.applyAsDouble(a), fy.applyAsDouble(a));
                    if (perimeter < best) { best = perimeter; tri = new Weights(Arrays.asList(a, b, c), w); }
                }
        if (tri != null) return tri;

        List<Row> nearest = near.subList(0, Math.min(NEAREST, near.size()));
        double[] w = new double[nearest.size()];
        for (int i = 0; i < w.length; i++) w[i] = 1 / dist(nearest.get(i), fx, fy, px, py);
        return new Weights(nearest, w);
    }

    /** Barycentric weights of (x, y) in triangle abc, or null if the triangle is near-collinear. */
    static double[] barycentric(double ax, double ay, double bx, double by, double cx, double cy, double x, double y) {
        double det = (by - cy) * (ax - cx) + (cx - bx) * (ay - cy);
        if (Math.abs(det) / 2 < MIN_AREA) return null;
        double wa = ((by - cy) * (x - cx) + (cx - bx) * (y - cy)) / det;
        double wb = ((cy - ay) * (x - cx) + (ax - cx) * (y - cy)) / det;
        return new double[]{wa, wb, 1 - wa - wb};
    }

    /** Weighted blend of rows; turret comes back robot-relative for the given heading (deg). */
    private static Aim blend(List<Row> near, double[] w, double headingDeg) {
        double wSum = 0, sin = 0, cos = 0, hood = 0, velocity = 0;
        for (int i = 0; i < near.size(); i++) {
            Row r = near.get(i);
            wSum += w[i];
            sin += w[i] * Math.sin(Math.toRadians(r.fieldDeg)); // angles averaged as vectors so 179/-179 don't give 0
            cos += w[i] * Math.cos(Math.toRadians(r.fieldDeg));
            hood += w[i] * r.hoodDeg;
            velocity += w[i] * r.velocity;
        }
        double fieldDeg = Math.toDegrees(Math.atan2(sin, cos));
        return new Aim(normalize(fieldDeg - headingDeg), hood / wSum, velocity / wSum);
    }


    public static Pose toRed(Pose pose, Alliance alliance) {
        return alliance == Alliance.RED ? pose
                : new Pose(144 - pose.x(), 144 - pose.y(), pose.heading() + Math.PI);
    }

    /**
     * Aim at our other goal. Each alliance has two goals of its colour on opposite faces of the hive: the other one is
     * the first REFLECTED across y = 72 (user 2026-12-10; was a 180 deg rotation). Rows are recorded at the first one
     * (robot on the y < 72 half, red frame). The other goal's aim at a pose = the reflected pose's aim with the turret
     * negated (a reflection swaps left and right). Same formula in red and blue field coords.
     */
    public Aim lookupOther(Pose pose, Alliance alliance) {
        Aim a = lookup(new Pose(pose.x(), 144 - pose.y(), -pose.heading()), alliance);
        return a == null ? null : new Aim(-a.turretDeg, a.hoodDeg, a.velocity);
    }

    static Pose pivot(Pose p) {
        return new Pose(p.x() + PIVOT_FORWARD * Math.cos(p.heading()), p.y() + PIVOT_FORWARD * Math.sin(p.heading()), p.heading());
    }

    private static double dist(Row r, ToDoubleFunction<Row> fx, ToDoubleFunction<Row> fy, double x, double y) {
        return Math.hypot(fx.applyAsDouble(r) - x, fy.applyAsDouble(r) - y);
    }

    /** To (-180, 180]. */
    public static double normalize(double deg) {
        deg %= 360;
        if (deg > 180) deg -= 360;
        if (deg <= -180) deg += 360;
        return deg;
    }
}
