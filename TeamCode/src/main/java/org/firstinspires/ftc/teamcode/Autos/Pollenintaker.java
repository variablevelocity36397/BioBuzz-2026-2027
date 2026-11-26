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
import com.skeletonarmy.marrow.weaver.PedroPathingConverter;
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

/*
  POLLEN INTAKER - HuskyLens + Marrow WEAVER + PEDRO PATHING
  ----------------------------------------------------------
  PEDRO does all the driving, using the team's TUNED setup in pedro/Constants.java
  (Pinpoint pod offsets, wheel names/directions, Foresight numbers).

    1. LOOK:  no pollen in view -> turn in place until the HuskyLens sees some.
    2. PLAN:  each pollen box -> a spot on the field. Weaver plans a path through them.
    3. GO:    SMOOTH_CURVE = false (default): Weaver's path is cut into a few straight legs.
              For each leg Pedro TURNS IN PLACE to face it, then drives a STRAIGHT LINE to it. No diagonals.
              SMOOTH_CURVE = true: Pedro follows Weaver's whole smooth curve in one go.
              The intake turns on when a ball is close. The path ends OVERSHOOT_IN past the last ball.
    4. DONE:  keep the intake on a moment, then go back to LOOK. Runs until STOP.

  Extra rules:
    - SPUN TOO LONG: looked MAX_LOOK_SPIN_DEG without finding pollen -> drive to the next SEARCH_SPOTS spot, look again.
    - OBSTACLES: Weaver plans every path AROUND the OBSTACLES zones, and balls inside them are ignored.
    - 2 MISSES: every ball spot gets MAX_TRIES tries. Still there after that -> ignore it and move to another spot.
    - SAFETY: the part of a leg that drives TOWARD a wall/obstacle (closer than SLOW_GAP_IN) goes slow.
              About to hit one (closer than STOP_GAP_IN) -> stop, turn away, back off.

  Camera mount numbers, pollen filters and robot size are in PollenShared.java.
*/
@BulkCaching
@Autonomous(name = "Pollen Intaker (Weaver + Pedro)", group = "Pollen")
public class Pollenintaker extends LinearOpMode {

    // ---------- Start spot (field inches, like the team's autos) ----------
    private static final double START_X = 72, START_Y = 9, START_HEADING_DEG = 90;
    private Servo adjustableIntake;
    // ---------- How it drives ----------
    private static final boolean SMOOTH_CURVE = false;   // false = turn in place + straight lines, true = Weaver curve
    private static final double LOOK_TURN     = 0.3;     // turning power while looking for pollen
    private static final double TURN_DONE_DEG = 5;       // turned "enough" when this close
    private static final double LEG_TIMEOUT   = 3.0;     // seconds - safety for one turn or one leg
    private static final double MAX_SPEED_IN_PER_S = 25;  // never drive faster than this (inches per second)
    private static final double GO_TIME_LIMIT = 3.0;     // seconds to get the ball(s) - then give up (counts as a try)

    // ---------- Path ----------
    private static final double LEG_MIN_IN    = 8;       // straight legs at least this long
    private static final int    SAMPLES_PER_CURVE = 20;  // points taken from each Weaver curve
    private static final double OVERSHOOT_IN  = 12;      // end this far PAST the last ball so it's surely in
    private static final double INTAKE_ON_IN  = 18;      // intake on when a ball is this close
    private static final double SETTLE_TIME   = 0.5;     // intake keeps running this long at the end
    private static final double ADJUSTABLE_INTAKE_POS = 0.275;   // "adjustableintake" servo position for picking up pollen

    // ---------- Spun too long / missed too often -> go somewhere else ----------
    private static final double MAX_LOOK_SPIN_DEG = 540;   // 1.5 turns without seeing pollen -> move
    private static final int    MAX_TRIES = 2;             // tries per ball before giving up on it
    private static final double SAME_BALL_IN = 8;          // a ball this close to an old spot = the SAME ball
    // Places to go look for pollen (field inches) - PLACEHOLDERS, change to good spots on your field
    private final Point[] SEARCH_SPOTS = {
            new Point(48, 48), new Point(96, 48), new Point(96, 96), new Point(48, 96),
    };

    // ---------- Obstacles: Weaver plans paths AROUND these (field inches) ----------
    // PLACEHOLDER - measure where the HIVE and other field structures really are. Add as many as you need:
    //   new CircleZone(new Point(x, y), radius)    or    new PolygonZone(new Point(x1,y1), new Point(x2,y2), ...)
    private final List<Zone> OBSTACLES = Arrays.<Zone>asList(
            new CircleZone(new Point(72, 72), 12)             // e.g. the HIVE in the middle
    );

    // ---------- Safety: don't hit the HIVE / walls hard ----------
    private static final double ROBOT_HALF_IN = PollenShared.ROBOT_LENGTH_IN / 2;
    private static final double SLOW_GAP_IN = 12;           // closer than this to a wall/obstacle -> go SLOW
    private static final double SLOW_SPEED_IN_PER_S = 15;   // speed limit when slow (inches per second)
    private static final double STOP_GAP_IN = 3;            // closer than this AND driving toward it -> STOP + turn away
    private static final double BACK_AWAY_IN = 8;           // then drive this far away from it

    // ---------- Camera ----------
    private static final int    CONFIRM_FRAMES = 2;         // see pollen this many frames in a row before trusting it
    private static final double MAX_BALL_DIST_IN = 48;      // ignore anything estimated further than this

    /** One ball spot we went for, and how many times. */
    private static class Tried {
        final Point spot;
        int count = 1;
        Tried(Point spot) { this.spot = spot; }
    }

    private Follower follower;
    private RobotNames.Intake intake;
    private HuskyLens husky;
    private ConfigVar<Double> speedLimit;                // Pedro's speed limit (shared with the team's autos)
    private double normalSpeedLimit;                     // ...and what it was before we started (put back at the end)
    private final ElapsedTime goTimer = new ElapsedTime();   // time spent on this trip to the balls
    private boolean goingForBalls = false;

    private double x, y, heading;                 // where the robot is (inches, radians, + = left)
    private List<Point> balls = new ArrayList<>();
    private boolean intakeOn = false;
    private int seen = 0, collected = 0, lastSide = 1;
    private String status = "Ready";
    private double spun = 0, lastHeading = 0;            // how far we've turned while looking (radians)
    private int nextSpot = 0;                            // which SEARCH_SPOTS to go to next
    private final List<Tried> tried = new ArrayList<>();
    private double gap = 99;                             // inches to the nearest wall/obstacle
    private boolean tooClose = false, drivingPath = false;

    // NOTE: this is a LinearOpMode, so there is no init() - all the setup goes at the top of runOpMode(),
    // before waitForStart(). (init()/loop() are only for OpMode, like the team's SimpleBlueAuto.)
    @Override
    public void runOpMode() {
        adjustableIntake = hardwareMap.get(Servo.class, "adjustableintake");   // config name is all lowercase
        adjustableIntake.setPosition(ADJUSTABLE_INTAKE_POS);

        follower = Constants.create(hardwareMap);                 // team's tuned Pedro (Pinpoint + Mecanum + Foresight)
        follower.setPose(PoseFactory.degrees().of(START_X, START_Y, START_HEADING_DEG));
        speedLimit = Constants.foresightConfig.maxVelocityConstraint;
        normalSpeedLimit = speedLimit.get();
        speedLimit.set(MAX_SPEED_IN_PER_S);                       // our top speed
        intake = new RobotNames.Intake(hardwareMap);

        husky = RobotNames.need(hardwareMap, HuskyLens.class, RobotNames.HUSKY, "HuskyLens");
        boolean cameraOk = husky.knock();
        husky.selectAlgorithm(HuskyLens.Algorithm.COLOR_RECOGNITION);

        PollenShared.configureWeaver();

        telemetry.addData("HuskyLens", cameraOk ? "ready" : "NOT FOUND - check wiring / name 'husky lens'");
        telemetry.addData("Intake", intake.describe());
        telemetry.addData("Driving", SMOOTH_CURVE ? "Pedro follows the Weaver curve" : "Pedro: turn in place + straight lines");
        telemetry.update();
        waitForStart();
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
                    follower.manual(0, 0, LOOK_TURN * lastSide);     // forward, left, turn (+ = left)
                    show();
                    continue;
                }
                follower.manual(0, 0, 0);
                go(seenBalls);
                spun = 0;
                lastHeading = heading;
            }
        } finally {
            speedLimit.set(normalSpeedLimit);   // in case we stopped in the middle of a slow part
            follower.stop();
            intake.setPower(0);
        }
    }

    // ======================= GIVE UP / MOVE SOMEWHERE ELSE =======================

    /** Removes balls already tried MAX_TRIES times. True if that left nothing worth trying in view. */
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

    /** Drive (around obstacles) to the next search spot, then start looking again. */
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
        driveLegs(thinOut(route));
        spun = 0;
        seen = 0;
        lastHeading = heading;
    }

    // ======================= PLAN + GO =======================

    private void go(List<Point> targets) {
        intakeOn = false;
        goTimer.reset();
        goingForBalls = true;
        PathResult result = null;
        try {
            result = Weaver.builder().start(new Point(x, y, heading)).targets(targets).obstacles(OBSTACLES).build();
            balls = new ArrayList<>(result.getVisitedTargets());
            if (balls.isEmpty()) throw new IllegalStateException("every ball is blocked");
        } catch (RuntimeException e) {          // Weaver couldn't -> straight at the closest ball
            Point closest = targets.get(0);
            for (Point p : targets) if (distTo(p) < distTo(closest)) closest = p;
            balls = new ArrayList<>();
            balls.add(closest);
            result = null;
        }
        for (Point b : balls) countTry(b);   // if it's still there next time we look, that was a miss

        if (SMOOTH_CURVE && result != null) {
            status = "Pedro following the Weaver curve";
            followAndWait(PedroPathingConverter.toPath(result));
            Point end = balls.get(balls.size() - 1);              // then a short straight push past the last ball
            if (!tooClose) driveStraightTo(PollenShared.extend(new Point(x, y), end, OVERSHOOT_IN));
            if (tooClose) backAway();
        } else {
            driveLegs(toStraightLegs(result != null ? result.getPath().sample(SAMPLES_PER_CURVE) : balls));
        }
        boolean ranOutOfTime = outOfTime();
        goingForBalls = false;

        status = ranOutOfTime ? "Out of time (" + GO_TIME_LIMIT + " s) - finishing anyway" : "Finishing pickup";
        follower.manual(0, 0, 0);
        intakeOn = true;                       // update() runs the intake
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < SETTLE_TIME) { update(); show(); }
        intakeOn = false;
        if (!ranOutOfTime) collected += balls.size();   // out of time = probably missed (it gets tried again)
        balls = new ArrayList<>();
        seen = 0;
    }

    /** For each leg: turn in place to face it, drive straight to it. Stops (and backs away) if too close to something. */
    private void driveLegs(List<Point> legs) {
        for (int i = 0; i < legs.size() && opModeIsActive() && !tooClose && !outOfTime(); i++) {
            if (legs.size() > 1) status = "Leg " + (i + 1) + " of " + legs.size();
            turnToFace(legs.get(i));
            driveStraightTo(legs.get(i));
        }
        if (tooClose) backAway();
    }

    /** Straight legs to the balls, with the last one pushed OVERSHOOT_IN past the end. */
    private List<Point> toStraightLegs(List<Point> curve) {
        List<Point> legs = thinOut(curve);
        Point before = legs.size() > 1 ? legs.get(legs.size() - 2) : new Point(x, y);
        legs.set(legs.size() - 1, PollenShared.extend(before, legs.get(legs.size() - 1), OVERSHOOT_IN));
        return legs;
    }

    /** Keep only points at least LEG_MIN_IN apart (always the last one) -> a few long straight legs. */
    private List<Point> thinOut(List<Point> curve) {
        List<Point> legs = new ArrayList<>();
        Point prev = new Point(x, y);
        for (int i = 0; i < curve.size(); i++) {
            Point p = curve.get(i);
            if (p.distanceTo(prev) >= LEG_MIN_IN || i == curve.size() - 1) { legs.add(p); prev = p; }
        }
        return legs;
    }

    /** TURN IN PLACE (Pedro holds this spot with the new heading) until facing p. */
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

    /**
     * DRIVE A STRAIGHT LINE to p, facing along the line. If the line runs TOWARD a wall/obstacle,
     * the part from where it gets close (SLOW_GAP_IN) to the end is driven SLOW, using a Pedro
     * modifier: Pedro sets the slow speed limit for that part only and puts it back after.
     */
    private void driveStraightTo(Point p) {
        Pose start = new Pose(x, y, heading), end = new Pose(p.getX(), p.getY());
        Point slowFrom = null;
        double length = distTo(p);
        double prevGap = gapAt(x, y);
        for (double d = 2; d <= length; d += 2) {
            double f = d / length;
            double px = x + f * (p.getX() - x), py = y + f * (p.getY() - y);
            double g = gapAt(px, py);
            if (g < SLOW_GAP_IN && g < prevGap) { slowFrom = new Point(px, py); break; }   // getting close, and closer
            prevGap = g;
        }
        if (slowFrom == null) {
            followAndWait(line(start, end).tangent());
        } else {
            Pose mid = new Pose(slowFrom.getX(), slowFrom.getY());
            followAndWait(path(line(start, mid).tangent(),
                               line(mid, end).tangent().with(speedLimit.at(SLOW_SPEED_IN_PER_S))));
        }
    }

    private void followAndWait(Path path) {
        if (tooClose || outOfTime()) return;
        follower.follow(path);
        drivingPath = true;
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && follower.isBusy() && !tooClose && !outOfTime() && t.seconds() < LEG_TIMEOUT * 2) {
            update();
            show();
        }
        drivingPath = false;
        if (follower.isBusy()) {                 // cut short (too close / out of time)
            follower.hold(follower.pose());      // STOP right here
            speedLimit.set(MAX_SPEED_IN_PER_S);  // make sure the slow limit doesn't stick
        }
    }

    /** True once this trip to the balls has used up GO_TIME_LIMIT seconds. */
    private boolean outOfTime() {
        return goingForBalls && goTimer.seconds() > GO_TIME_LIMIT;
    }

    // ======================= SAFETY: walls + obstacles =======================

    /** Inches between the robot's edge and the nearest wall or obstacle at (px, py). */
    private double gapAt(double px, double py) {
        double g = Math.min(Math.min(px, 144 - px), Math.min(py, 144 - py)) - ROBOT_HALF_IN;
        Point here = new Point(px, py);
        for (Zone z : OBSTACLES) g = Math.min(g, z.distanceTo(here) - ROBOT_HALF_IN);
        return g;
    }

    /** Checked every loop: STOP if about to drive into a wall/obstacle. */
    private void checkSafety() {
        gap = gapAt(x, y);
        double gapAhead = gapAt(x + 3 * Math.cos(heading), y + 3 * Math.sin(heading));
        if (drivingPath && gap < STOP_GAP_IN && gapAhead < gap) tooClose = true;   // driving INTO it -> stop
    }

    /** Too close: turn in place to face AWAY from the wall/obstacle, then drive straight away a bit. */
    private void backAway() {
        tooClose = false;
        goingForBalls = false;                 // always allowed to back away, even out of time
        status = "TOO CLOSE - turning away";
        double awayX = gapAt(x + 1, y) - gapAt(x - 1, y);       // which way gets us more room
        double awayY = gapAt(x, y + 1) - gapAt(x, y - 1);
        double away = Math.atan2(awayY, awayX);
        Point target = new Point(x + BACK_AWAY_IN * Math.cos(away), y + BACK_AWAY_IN * Math.sin(away));
        turnToFace(target);
        driveStraightTo(target);
        tooClose = false;
    }

    // ======================= EVERY LOOP =======================

    /** Pedro update + where we are + safety + intake on once a ball is close (stays on for the rest of the path). */
    private void update() {
        follower.update();
        Pose p = follower.pose();
        x = p.x(); y = p.y(); heading = p.heading();
        checkSafety();
        if (!intakeOn) for (Point b : balls) if (distTo(b) < INTAKE_ON_IN) intakeOn = true;
        intake.setPower(intakeOn ? 1 : 0);
    }

    // ======================= CAMERA =======================

    /** Every pollen box in view, as a spot on the field (empty until it's seen CONFIRM_FRAMES in a row). */
    private List<Point> lookForBalls() {
        List<Point> out = new ArrayList<>();
        HuskyLens.Block biggest = null;
        HuskyLens.Block[] blocks = husky.blocks();
        if (blocks != null) {
            for (HuskyLens.Block b : blocks) {
                if (!PollenShared.looksLikePollen(b)) continue;                     // wrong colour / size / shape
                Point spot = PollenShared.toField(b.x, b.y, x, y, heading);
                if (spot == null || distTo(spot) > MAX_BALL_DIST_IN + PollenShared.CAMERA_FORWARD_IN) continue;   // too far to trust
                if (!PollenShared.FIELD.contains(spot) || insideObstacle(spot)) continue;   // off the field / blocked
                out.add(spot);
                if (biggest == null || b.width > biggest.width) biggest = b;
            }
        }
        if (biggest != null) lastSide = biggest.x <= PollenShared.SCREEN_W / 2 ? 1 : -1;   // look that way next time
        seen = out.isEmpty() ? 0 : seen + 1;
        if (seen < CONFIRM_FRAMES) out.clear();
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
        telemetry.addData("Pedro busy", follower.isBusy());
        telemetry.update();
    }
}
