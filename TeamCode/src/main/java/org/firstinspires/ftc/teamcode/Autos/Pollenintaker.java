package org.firstinspires.ftc.teamcode.Autos;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.config.ConfigVar;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Angle;
import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.skeletonarmy.marrow.BulkCaching;
import com.skeletonarmy.marrow.weaver.PathResult;
import com.skeletonarmy.marrow.weaver.Weaver;
import com.skeletonarmy.marrow.zones.CircleZone;
import com.skeletonarmy.marrow.zones.Point;
import com.skeletonarmy.marrow.zones.Zone;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.api.Paths.path;

@BulkCaching
@Autonomous(name = "Pollen Intaker (Weaver + Pedro)", group = "Pollen")
public class Pollenintaker extends LinearOpMode {
    private static final double START_X = 72, START_Y = 9, START_HEADING_DEG = 90;
    private Servo adjustableIntake;
    private static final double LOOK_TURN     = 0.3;
    private static final double TURN_DONE_DEG = 5;
    private static final double LEG_TIMEOUT   = 3.0;
    private static final double MAX_SPEED_IN_PER_S = 25;
    private static final double GO_TIME_LIMIT = 3.0;

    private static final double LEG_MIN_IN    = 8;
    private static final int    SAMPLES_PER_CURVE = 20;
    private static final double OVERSHOOT_IN  = 12;
    private static final double INTAKE_ON_IN  = 18;
    private static final double SETTLE_TIME   = 0.5;
    private static final double ADJUSTABLE_INTAKE_POS = 0.275;

    private static final double REPLAN_MOVE_IN = 2.5;
    private static final int    MAX_REPLANS = 3;
    private static final double CAMERA_CHECK_EVERY = 0.1;

    private static final double MAX_LOOK_SPIN_DEG = 540;
    private static final int    MAX_TRIES = 2;
    private static final double SAME_BALL_IN = 8;
    private final Point[] SEARCH_SPOTS = {
            new Point(48, 48), new Point(96, 48), new Point(96, 96), new Point(48, 96),
    };

    private final List<Zone> OBSTACLES = Arrays.<Zone>asList(
            new CircleZone(new Point(72, 72), 12)
    );

    private static final double ROBOT_HALF_IN = PollenShared.ROBOT_LENGTH_IN / 2;
    private static final double SLOW_GAP_IN = 12;
    private static final double SLOW_SPEED_IN_PER_S = 15;
    private static final double STOP_GAP_IN = 3;
    private static final double BACK_AWAY_IN = 8;

    private static final int    CONFIRM_FRAMES = 2;
    private static final double MAX_BALL_DIST_IN = 48;

    private static class Tried {
        final Point spot;
        int count = 1;
        Tried(Point spot) { this.spot = spot; }
    }

    private Follower follower;
    private RobotNames.Intake intake;
    private HuskyLens husky;
    private ConfigVar<Double> speedLimit;
    private double normalSpeedLimit;
    private final ElapsedTime goTimer = new ElapsedTime();
    private boolean goingForBalls = false;

    private double x, y, heading;
    private List<Point> balls = new ArrayList<>();
    private boolean intakeOn = false;
    private int seen = 0, collected = 0, lastSide = 1;
    private String status = "Ready";
    private double spun = 0, lastHeading = 0;
    private int nextSpot = 0;
    private final List<Tried> tried = new ArrayList<>();
    private double gap = 99;
    private boolean tooClose = false, drivingPath = false;
    private int replans = 0;

    @Override
    public void runOpMode() {
        adjustableIntake = hardwareMap.get(Servo.class, "adjustableintake");
        adjustableIntake.setPosition(ADJUSTABLE_INTAKE_POS);

        follower = Constants.create(hardwareMap);
        Pose startPose = PoseFactory.degrees().of(START_X, START_Y, START_HEADING_DEG);
        speedLimit = Constants.foresightConfig.maxVelocityConstraint;
        normalSpeedLimit = speedLimit.get();
        speedLimit.set(MAX_SPEED_IN_PER_S);
        intake = new RobotNames.Intake(hardwareMap);

        husky = RobotNames.need(hardwareMap, HuskyLens.class, RobotNames.HUSKY, "HuskyLens");
        boolean cameraOk = husky.knock();
        husky.selectAlgorithm(HuskyLens.Algorithm.COLOR_RECOGNITION);

        PollenShared.configureWeaver();

        while (opModeInInit()) {
            follower.setPose(startPose);
            follower.update();
            Pose p = follower.pose();
            telemetry.addData("HuskyLens", cameraOk ? "ready" : "NOT FOUND - check wiring / name 'husky lens'");
            telemetry.addData("Intake", intake.describe());
            telemetry.addData("Robot at", "x %.1f  y %.1f  heading %.0f deg  (should be %.0f, %.0f, %.0f)",
                    p.x(), p.y(), Math.toDegrees(p.heading()), START_X, START_Y, START_HEADING_DEG);
            telemetry.update();
        }
        try {
            update();
            lastHeading = heading;
            while (opModeIsActive()) {
                update();
                spun += Math.abs(Angle.normalizeSigned(heading - lastHeading));
                lastHeading = heading;

                List<Point> seenBalls = lookForBalls();
                boolean gaveUp = dropBallsTriedTooOften(seenBalls);

                if (gaveUp || spun > Math.toRadians(MAX_LOOK_SPIN_DEG)) {
                    moveToNextSearchSpot(gaveUp ? "Missed that ball " + MAX_TRIES + " times" : "Spun too long, nothing here");
                    continue;
                }
                if (seenBalls.isEmpty()) {
                    status = "Looking - turning in place (" + Math.round(Math.toDegrees(spun)) + " deg)";
                    follower.manual(0, 0, LOOK_TURN * lastSide);
                    show();
                    continue;
                }
                follower.manual(0, 0, 0);
                go(seenBalls);
                spun = 0;
                lastHeading = heading;
            }
        } finally {
            speedLimit.set(normalSpeedLimit);
            follower.stop();
            intake.setPower(0);
        }
    }

    private boolean dropBallsTriedTooOften(List<Point> seenBalls) {
        boolean dropped = false;
        for (int i = seenBalls.size() - 1; i >= 0; i--) {
            Tried t = findTried(seenBalls.get(i));
            if (t != null && t.count >= MAX_TRIES) { seenBalls.remove(i); dropped = true; }
        }
        return dropped && seenBalls.isEmpty();
    }

    private Tried findTried(Point ball) {
        for (Tried t : tried) if (t.spot.distanceTo(ball) < SAME_BALL_IN) return t;
        return null;
    }

    private void countTry(Point ball) {
        Tried t = findTried(ball);
        if (t == null) tried.add(new Tried(ball));
        else t.count++;
    }

    private void moveToNextSearchSpot(String why) {
        Point spot = SEARCH_SPOTS[nextSpot];
        nextSpot = (nextSpot + 1) % SEARCH_SPOTS.length;
        status = why + " - moving to (" + Math.round(spot.getX()) + ", " + Math.round(spot.getY()) + ")";
        follower.manual(0, 0, 0);
        List<Point> route;
        try {
            route = Weaver.builder().start(new Point(x, y, heading)).end(spot).obstacles(OBSTACLES).build()
                    .getPath().sample(SAMPLES_PER_CURVE);
        } catch (RuntimeException e) {
            route = new ArrayList<>();
            route.add(spot);
        }
        driveLegs(thinOut(route), false);
        spun = 0;
        seen = 0;
        lastHeading = heading;
    }

    private void go(List<Point> targets) {
        intakeOn = false;
        goTimer.reset();
        goingForBalls = true;
        replans = 0;

        List<Point> moved;
        do {
            moved = driveLegs(plan(targets), replans < MAX_REPLANS);
            if (moved != null) {
                replans++;
                status = "Ball moved - new path " + replans + " / " + MAX_REPLANS;
                targets = moved;
            }
        } while (moved != null && opModeIsActive() && !outOfTime());
        for (Point b : balls) countTry(b);

        boolean ranOutOfTime = outOfTime();
        goingForBalls = false;

        status = ranOutOfTime ? "Out of time (" + GO_TIME_LIMIT + " s) - finishing anyway" : "Finishing pickup";
        follower.manual(0, 0, 0);
        intakeOn = true;
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < SETTLE_TIME) { update(); show(); }
        intakeOn = false;
        if (!ranOutOfTime) collected += balls.size();
        balls = new ArrayList<>();
        seen = 0;
    }

    private List<Point> plan(List<Point> targets) {
        try {
            PathResult result = Weaver.builder().start(new Point(x, y, heading)).targets(targets).obstacles(OBSTACLES).build();
            balls = new ArrayList<>(result.getVisitedTargets());
            if (balls.isEmpty()) throw new IllegalStateException("every ball is blocked");
            return toStraightLegs(result.getPath().sample(SAMPLES_PER_CURVE));
        } catch (RuntimeException e) {
            balls = new ArrayList<>();
            balls.add(PollenShared.closest(targets, x, y));
            return toStraightLegs(balls);
        }
    }

    private boolean targetMoved(List<Point> now) {
        for (Point planned : balls) {
            double nearest = SAME_BALL_IN;
            for (Point p : now) nearest = Math.min(nearest, p.distanceTo(planned));
            if (nearest > REPLAN_MOVE_IN && nearest < SAME_BALL_IN) return true;
        }
        return false;
    }

    private List<Point> driveLegs(List<Point> legs, boolean watchBalls) {
        for (int i = 0; i < legs.size() && opModeIsActive() && !tooClose && !outOfTime(); i++) {
            if (distTo(legs.get(i)) < 1) continue;
            if (legs.size() > 1) status = "Leg " + (i + 1) + " of " + legs.size();
            turnToFace(legs.get(i));
            List<Point> moved = driveStraightTo(legs.get(i), watchBalls);
            if (moved != null) return moved;
        }
        if (tooClose) backAway();
        return null;
    }

    private List<Point> toStraightLegs(List<Point> curve) {
        List<Point> legs = thinOut(curve);
        Point before = legs.size() > 1 ? legs.get(legs.size() - 2) : new Point(x, y);
        legs.set(legs.size() - 1, PollenShared.extend(before, legs.get(legs.size() - 1), OVERSHOOT_IN));
        return legs;
    }

    private List<Point> thinOut(List<Point> curve) {
        List<Point> legs = new ArrayList<>();
        Point prev = new Point(x, y);
        for (int i = 0; i < curve.size(); i++) {
            Point p = curve.get(i);
            if (p.distanceTo(prev) >= LEG_MIN_IN || i == curve.size() - 1) { legs.add(p); prev = p; }
        }
        return legs;
    }

    private void turnToFace(Point p) {
        double target = Math.atan2(p.getY() - y, p.getX() - x);
        follower.hold(new Pose(x, y, target));
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < LEG_TIMEOUT && !outOfTime()) {
            update();
            if (Math.abs(Angle.normalizeSigned(target - heading)) < Math.toRadians(TURN_DONE_DEG)) break;
            show();
        }
    }

    private List<Point> driveStraightTo(Point p, boolean watchBalls) {
        Pose start = new Pose(x, y, heading), end = new Pose(p.getX(), p.getY());
        Point slowFrom = null;
        double length = distTo(p);
        double prevGap = gapAt(x, y);
        for (double d = 2; d <= length; d += 2) {
            double f = d / length;
            double px = x + f * (p.getX() - x), py = y + f * (p.getY() - y);
            double g = gapAt(px, py);
            if (g < SLOW_GAP_IN && g < prevGap) { slowFrom = new Point(px, py); break; }
            prevGap = g;
        }
        if (slowFrom == null) {
            return followAndWait(line(start, end).tangent(), watchBalls);
        }
        Pose mid = new Pose(slowFrom.getX(), slowFrom.getY());
        return followAndWait(path(line(start, mid).tangent(),
                                  line(mid, end).tangent().with(speedLimit.at(SLOW_SPEED_IN_PER_S))), watchBalls);
    }

    private List<Point> followAndWait(Path path, boolean watchBalls) {
        if (tooClose || outOfTime()) return null;
        follower.follow(path);
        drivingPath = true;
        List<Point> moved = null;
        int movedFrames = 0;
        ElapsedTime t = new ElapsedTime(), camTimer = new ElapsedTime();
        while (opModeIsActive() && follower.isBusy() && !tooClose && !outOfTime() && moved == null && t.seconds() < LEG_TIMEOUT * 2) {
            update();
            if (watchBalls && !intakeOn && camTimer.seconds() > CAMERA_CHECK_EVERY) {
                camTimer.reset();
                List<Point> now = ballsInView();
                movedFrames = targetMoved(now) ? movedFrames + 1 : 0;
                if (movedFrames >= CONFIRM_FRAMES) moved = now;
            }
            show();
        }
        drivingPath = false;
        if (follower.isBusy()) {
            follower.hold(follower.pose());
            speedLimit.set(MAX_SPEED_IN_PER_S);
        }
        return moved;
    }

    private boolean outOfTime() {
        return goingForBalls && goTimer.seconds() > GO_TIME_LIMIT;
    }

    private double gapAt(double px, double py) {
        double g = Math.min(Math.min(px, 144 - px), Math.min(py, 144 - py)) - ROBOT_HALF_IN;
        Point here = new Point(px, py);
        for (Zone z : OBSTACLES) g = Math.min(g, z.distanceTo(here) - ROBOT_HALF_IN);
        return g;
    }

    private void checkSafety() {
        gap = gapAt(x, y);
        double gapAhead = gapAt(x + 3 * Math.cos(heading), y + 3 * Math.sin(heading));
        if (drivingPath && gap < STOP_GAP_IN && gapAhead < gap) tooClose = true;
    }

    private void backAway() {
        tooClose = false;
        goingForBalls = false;
        status = "TOO CLOSE - turning away";
        double awayX = gapAt(x + 1, y) - gapAt(x - 1, y);
        double awayY = gapAt(x, y + 1) - gapAt(x, y - 1);
        double away = Math.atan2(awayY, awayX);
        Point target = new Point(x + BACK_AWAY_IN * Math.cos(away), y + BACK_AWAY_IN * Math.sin(away));
        turnToFace(target);
        driveStraightTo(target, false);
        tooClose = false;
    }

    private void update() {
        follower.update();
        Pose p = follower.pose();
        x = p.x(); y = p.y(); heading = p.heading();
        checkSafety();
        if (!intakeOn) for (Point b : balls) if (distTo(b) < INTAKE_ON_IN) intakeOn = true;
        intake.setPower(intakeOn ? 1 : 0);
    }

    private List<Point> lookForBalls() {
        List<Point> out = ballsInView();
        seen = out.isEmpty() ? 0 : seen + 1;
        if (seen < CONFIRM_FRAMES) out.clear();
        return out;
    }

    private List<Point> ballsInView() {
        List<Point> out = new ArrayList<>();
        HuskyLens.Block biggest = null;
        HuskyLens.Block[] blocks = husky.blocks();
        if (blocks != null) {
            for (HuskyLens.Block b : blocks) {
                if (!PollenShared.looksLikePollen(b)) continue;
                Point spot = PollenShared.toField(b.x, b.y, x, y, heading);
                if (spot == null || distTo(spot) > MAX_BALL_DIST_IN + PollenShared.CAMERA_FORWARD_IN) continue;
                if (!PollenShared.FIELD.contains(spot) || insideObstacle(spot)) continue;
                out.add(spot);
                if (biggest == null || b.width > biggest.width) biggest = b;
            }
        }
        if (biggest != null) lastSide = biggest.x <= PollenShared.SCREEN_W / 2 ? 1 : -1;
        return out;
    }

    private double distTo(Point p) { return Math.hypot(p.getX() - x, p.getY() - y); }

    private boolean insideObstacle(Point p) {
        for (Zone z : OBSTACLES) if (z.contains(p)) return true;
        return false;
    }

    private void show() {
        telemetry.addData("Status", status);
        telemetry.addData("Collected", collected);
        telemetry.addData("Intake", intakeOn ? "ON" : "off");
        telemetry.addData("Robot at", "x %.1f  y %.1f  heading %.0f deg", x, y, Math.toDegrees(heading));
        telemetry.addData("Safety", "%.1f in to wall/obstacle%s", gap, tooClose ? "  TOO CLOSE" : gap < SLOW_GAP_IN ? "  (near)" : "");
        if (goingForBalls) telemetry.addData("Trip time", "%.1f / %.1f s", goTimer.seconds(), GO_TIME_LIMIT);
        telemetry.addData("Re-plans", "%d / %d", replans, MAX_REPLANS);
        telemetry.addData("Pedro busy", follower.isBusy());
        telemetry.update();
    }
}
