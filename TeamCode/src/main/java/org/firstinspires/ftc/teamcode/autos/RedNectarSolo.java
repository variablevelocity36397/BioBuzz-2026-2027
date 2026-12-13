package org.firstinspires.ftc.teamcode.autos;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.sensors.four_pollen;
import org.firstinspires.ftc.teamcode.subsytems.AimTable;
import org.firstinspires.ftc.teamcode.subsytems.Intake;
import org.firstinspires.ftc.teamcode.subsytems.MotorToggle;
import org.firstinspires.ftc.teamcode.subsytems.ServoToggle;
import org.firstinspires.ftc.teamcode.subsytems.Shooter;
import org.firstinspires.ftc.teamcode.subsytems.Turret;
import org.firstinspires.ftc.teamcode.teleop.Teleop;

/**
 * At flower 1 and flower 2 it immediately backs out WIGGLE_DISTANCE, drives back in, then backs out again.
 * Flower 1: the shooter turns on ~EARLY_SPIN_UP before the last back-out ends, then the normal shot (spin-up, two-pulse feed).
 * Flower 2: straight to the shoot path after the last back-out.
 * At the other side it waits OTHER_SIDE_DELAY after the shooter is at speed before that feed.
 * Red nectar side solo with mechanisms. Shoots at the start, at the other side (flower intake drops as that feed
 * starts), at flower 1 (after the last back-out, two-pulse feed), and at the shoot pose (flower intake lifts on the way), then parks.
 * Aims every loop from the odo aim table like TeleOp. Adjustable intake lifts on pollen like TeleOp. Init: turret must face front (zeroed there).
 */
@Autonomous(name = "RedNectarSolo", group = "Autonomous")
public class RedNectarSolo extends OpMode {
    private static final double SPIN_UP_TOLERANCE = 20; // ticks/s; spin-up ends inside this...
    private static final double SPIN_UP_TIMEOUT = 3;    // ...or this many s after the shooter turned on
    private static final double AT_SPEED_HOLD = 0.2;    // s the shooter must stay inside SPIN_UP_TOLERANCE before spin-up counts as done
    private static final double PRELOAD_AT_SPEED_HOLD = 0.4; // s, same but for the preload (first) shot
    private static final double EARLY_SPIN_UP = 1.75;   // s before the end of the path into a shot (flower 1: end of the last back-out) the shooter turns on
    private static final double AFTER_FEED_WAIT = 0.5;  // s after the transfer stops before the next path
    private static final double TRANSFER_IDLE = -0.475; // transfer runs backwards whenever the intake is on
    private static final double FLOWER_INTAKE_INIT = 0.9;     // flower intake position during init
    private static final double ADJUSTABLE_INTAKE_INIT = 0.3; // held here during init, lowered at start
    private static final double POLLEN_SEEN_TIME = 0.025;     // s pollen must be seen before the intake lifts (same as TeleOp)
    private static final double INTAKE_FLOWER_TIMEOUT = 3;    // s; an intake flower path not done by then goes to its shot
    private static final double GARDEN_TIMEOUT = 1;           // s; the garden path not done by then holds where it is and moves on
    private static final double WIGGLE_DISTANCE = 3.5;         // in, out-and-back at each flower; must match flowerOut / flower2Out
    private static final int WIGGLE_LEGS = 3;                 // out, in, out; flower 1 shoots after the last out
    private static final double OTHER_SIDE_DELAY = 1.0;       // s extra at the other side, after spin-up, before that shot feeds

    private enum State {
        SPIN_UP, FEED, AFTER_FEED, PREP_GARDEN, GARDEN, GARDEN_WAIT, OTHER_SIDE, OTHER_SIDE_WAIT, PREP_FLOWER, INTAKE_FLOWER, WIGGLE,
        PREP_FLOWER_2, INTAKE_FLOWER_2, SHOOT, PARK, DONE
    }

    private Follower follower;
    private State state;
    private final ElapsedTime timer = new ElapsedTime(); // states run one at a time, so one timer covers them all
    private final ElapsedTime spinUpTimer = new ElapsedTime(); // since the shooter turned on (may be before SPIN_UP)
    private final ElapsedTime atSpeedTimer = new ElapsedTime(); // time the shooter has been on and at speed
    private State afterShot;     // where to go once the current shot's feed ends
    private int shot;
    private int wiggleLeg; // 0-based leg of the WIGGLE out/in moves
    private boolean wiggleFlower2; // which flower WIGGLE is at

    private Shooter shooter;
    private Intake intake;
    private MotorToggle transfer;
    private ServoToggle flowerIntake; // off = up, on = down
    private Servo hood;
    private ServoImplEx adjustableIntake;
    private boolean adjustableIntakeUp, adjustableIntakeLimp;
    private double adjustableIntakeFrom = ADJUSTABLE_INTAKE_INIT; // where the 3-step lowering starts: init pos first, then UP
    private final ElapsedTime adjustableIntakeTimer = new ElapsedTime();
    private four_pollen pollen;
    private boolean pollenHeld;
    private final ElapsedTime pollenTimer = new ElapsedTime();
    private Turret turret;
    private AimTable table;

    /** Overridden by the Blue subclass. Called while fields initialize, so overrides must just return a constant. */
    protected AimTable.Alliance alliance() { return AimTable.Alliance.RED; }

    private final AimTable.Alliance alliance = alliance();
    // Blue = red rotated 180 deg about the field center (same as AimTable.toRed); robot-relative turret angles stay the same
    private final PoseFactory poseFactory = alliance == AimTable.Alliance.RED ? PoseFactory.degrees()
            : PoseFactory.degrees().mirrorAroundPoint(72, 72);

    /** Red path heading in degrees -> this alliance's heading in radians. */
    private double h(double deg) { return Math.toRadians(deg) + (alliance == AimTable.Alliance.RED ? 0 : Math.PI); }

    private final Pose start = poseFactory.of(36.000, 10.300, -180);
    private final Pose prepGarden = poseFactory.of(8.8, 30.713, 0);
    private final Pose garden = poseFactory.of(7.5, 10.00, 0);
    private final Pose otherSideControl = poseFactory.of(32.787, 41.517, 0);
    private final Pose otherSide = poseFactory.of(30.15, 130, 0);
    private final Pose prepFlower = poseFactory.of(49.000, 110, 0);
    private final Pose flower = poseFactory.of(49.000, 127.5, 0);
    private final Pose flowerOut = poseFactory.of(49.000, 124.500, 0); // 3.5 in straight back out along the intake path
    private final Pose prepFlower2Control = poseFactory.of(15.467, 102.370, 0);
    private final Pose prepFlower2 = poseFactory.of(25.587, 48.399, 0);
    private final Pose flower2 = poseFactory.of(11.5, 48.399, 0);
    private final Pose flower2Out = poseFactory.of(15.500, 48.399, 0); // 3.5 in straight back out along the intake path
    private final Pose shoot = poseFactory.of(41.269, 11.000, 0);
    private final Pose park = poseFactory.of(15.702, 93.000, 0);

    /** Spin up, feed, then go to next. */
    private void shoot(State next) {
        afterShot = next;
        shot++;
        setState(State.SPIN_UP);
    }

    /** Shooter on; the spin-up timeout counts from the first call. */
    private void shooterOn() {
        if (!shooter.isOn()) { // atSpeedTimer too: it ran through init, so a stale value would feed instantly
            spinUpTimer.reset();
            atSpeedTimer.reset();
        }
        shooter.set(true);
    }

    // Entering a state starts its path, wait or mechanism once
    private void setState(State next) {
        state = next;
        timer.reset();
        switch (next) {
            case SPIN_UP:         shooterOn();                           break;
            case FEED:
                intake.set(true); // stays on for the rest of the auto
                transfer.set(true);
                if (afterShot == State.PREP_FLOWER) flowerIntake.set(true); // other-side shot: flower intake down
                break;
            case PREP_GARDEN:     follower.follow(prepGardenPath());     break;
            case GARDEN:          follower.follow(gardenPath());         break;
            case OTHER_SIDE:      follower.follow(otherSidePath());      break;
            case PREP_FLOWER:     follower.follow(prepFlowerPath());     break;
            case INTAKE_FLOWER:   follower.follow(intakeFlowerPath());   break;
            case WIGGLE:          follower.follow(wigglePath(wiggleLeg)); break;
            case PREP_FLOWER_2:   follower.follow(prepFlower2Path());    break;
            case INTAKE_FLOWER_2: follower.follow(intakeFlower2Path());  break;
            case SHOOT:
                flowerIntake.set(false); // lift on the way to the shoot pose
                follower.follow(shootPath());
                break;
            case PARK:            follower.follow(parkPath());           break;
            case DONE:            follower.hold(follower.pose()); break; // hold the end pose until the driver stops the OpMode
            default:              break; // wait states only use the timer
        }
    }

    private void updateStateMachine() {
        switch (state) {
            case SPIN_UP:
                if (atSpeedTimer.seconds() > (shot == 1 ? PRELOAD_AT_SPEED_HOLD : AT_SPEED_HOLD) || spinUpTimer.seconds() > SPIN_UP_TIMEOUT) setState(afterShot == State.PREP_FLOWER ? State.OTHER_SIDE_WAIT : State.FEED);
                break;
            case FEED: {
                double t = timer.seconds();
                if (t >= Teleop.FEED_END) {
                    transfer.set(false);
                    shooter.set(false);
                    setState(State.AFTER_FEED);
                } else {
                    transfer.set(t < Teleop.FEED_PULSE_1_END || t > Teleop.FEED_PULSE_2_START); // same pulses as TeleOp X
                }
                break;
            }
            case AFTER_FEED:      if (timer.seconds() > AFTER_FEED_WAIT) setState(afterShot);   break;
            case PREP_GARDEN:     if (!follower.isBusy()) setState(State.GARDEN);               break;
            case GARDEN:
                if (timer.seconds() > GARDEN_TIMEOUT) {
                    follower.hold(follower.pose()); // stuck short of the end: stop pushing, OTHER_SIDE's path replaces this
                    setState(State.GARDEN_WAIT);
                } else if (!follower.isBusy()) setState(State.GARDEN_WAIT);
                break;
            case GARDEN_WAIT:     if (timer.milliseconds() > 750) setState(State.OTHER_SIDE);   break;
            case OTHER_SIDE:      if (!follower.isBusy()) shoot(State.PREP_FLOWER);      break;
            case OTHER_SIDE_WAIT: if (timer.seconds() > OTHER_SIDE_DELAY) setState(State.FEED);     break;
            case PREP_FLOWER:     if (!follower.isBusy()) setState(State.INTAKE_FLOWER);        break;
            case INTAKE_FLOWER:
            case INTAKE_FLOWER_2:
            case WIGGLE: {
                boolean stuck = timer.seconds() > INTAKE_FLOWER_TIMEOUT; // stuck short of the end: next move replaces this one
                if (!stuck && follower.isBusy()) break;
                if (state != State.WIGGLE) { // intake path done: back out immediately, the out leg replaces the intake path
                    wiggleFlower2 = state == State.INTAKE_FLOWER_2;
                    wiggleLeg = 0;
                    setState(State.WIGGLE);
                    break;
                }
                wiggleLeg++;
                if (wiggleLeg < WIGGLE_LEGS) setState(State.WIGGLE);
                else if (wiggleFlower2) setState(State.SHOOT); // flower 2 done; SHOOT's path replaces the last leg
                else {
                    if (stuck) follower.hold(follower.pose()); // stuck short of the end: stop pushing and shoot from here
                    shoot(State.PREP_FLOWER_2);
                }
                break;
            }
            case PREP_FLOWER_2:   if (!follower.isBusy()) setState(State.INTAKE_FLOWER_2);      break;
            case SHOOT:           if (!follower.isBusy()) shoot(State.PARK);             break;
            case PARK:            if (!follower.isBusy()) setState(State.DONE);                 break;
            case DONE:            break;
        }
    }

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();
        shooter = new Shooter(hardwareMap, Teleop.SHOOTER_VELOCITY, 0);
        intake = new Intake(hardwareMap);
        transfer = new MotorToggle(hardwareMap, "transfer", true, Teleop.TRANSFER_POWER);
        Servo flowerIntakeServo = hardwareMap.get(Servo.class, "flowerintake2");
        flowerIntakeServo.setPosition(FLOWER_INTAKE_INIT); // held here during init; Teleop's UP from play on
        flowerIntake = new ServoToggle(flowerIntakeServo, Teleop.FLOWER_INTAKE_UP, Teleop.FLOWER_INTAKE_DOWN,
                Teleop.FLOWER_INTAKE_LIMP_DELAY); // limp once down
        hood = hardwareMap.get(Servo.class, "hood");
        hood.setPosition(AimTable.hoodServo(Teleop.HOOD_START_DEG));
        adjustableIntake = hardwareMap.get(ServoImplEx.class, "adjustableintake");
        adjustableIntake.setPosition(ADJUSTABLE_INTAKE_INIT);
        pollen = new four_pollen(hardwareMap);
        turret = new Turret(hardwareMap); // zeroes here: turret must face front
        table = new AimTable();
    }

    @Override
    public void init_loop() {
        telemetry.addLine("Turret must face FRONT now (zeroed at init).");
        telemetry.addData("Aim table rows", table.rows().size());
        telemetry.update();
    }

    /** Runs when the 30 s auto timer (or the driver) stops the OpMode: the last pose goes to TeleOp. */
    @Override
    public void stop() {
        Teleop.autoEndPose = follower.pose();
        Teleop.autoAlliance = alliance;
    }

    @Override
    public void start() {
        adjustableIntakeTimer.reset(); // lowers from INIT to DOWN in thirds, then limp; pollen sensor from then on
        shoot(State.PREP_GARDEN);
    }

    @Override
    public void loop() {
        follower.update();
        Pose pose = follower.pose();

        // Aim every loop like TeleOp: past midfield aim at our other goal (reflected across y = 72)
        AimTable.Aim aim = AimTable.toRed(pose, alliance).y() > Teleop.MIDFIELD_Y ? table.lookupOther(pose, alliance)
                : table.lookup(pose, alliance);
        double hoodDeg = Range.clip(aim == null ? Teleop.HOOD_START_DEG : aim.hoodDeg, AimTable.HOOD_MIN_DEG, AimTable.HOOD_MAX_DEG);
        hood.setPosition(AimTable.hoodServo(hoodDeg));
        // front once DONE: TeleOp zeroes the turret at init assuming it faces front, so it must be front by the end of auto
        turret.setTargetDegrees(aim == null || state == State.DONE ? 0 : aim.turretDeg); // clipped to the soft limits
        shooter.setVelocity(aim == null ? Teleop.SHOOTER_VELOCITY : aim.velocity);

        // Early spin-up: on the paths that end in a shot, turn the shooter on once the estimated time left
        // (distance left / speed) is under EARLY_SPIN_UP. Errs early: the robot slows down at the end of a path.
        // Flower 1 counts to the end of the last back-out: rest of the current path plus every wiggle leg still to come.
        boolean flower1 = state == State.INTAKE_FLOWER || (state == State.WIGGLE && !wiggleFlower2);
        boolean shotAtEnd = state == State.OTHER_SIDE || flower1 || state == State.SHOOT;
        int legsLeft = state == State.INTAKE_FLOWER ? WIGGLE_LEGS : flower1 ? WIGGLE_LEGS - 1 - wiggleLeg : 0;
        double distLeft = follower.distanceToEndpoint() + legsLeft * WIGGLE_DISTANCE;
        if (shotAtEnd && distLeft < EARLY_SPIN_UP * Math.abs(follower.tangentialVelocity())) shooterOn();

        updateStateMachine();

        transfer.setOffPower(intake.isOn() ? TRANSFER_IDLE : 0);
        shooter.update();
        if (!shooter.isOn() || Math.abs(shooter.getVelocity() - shooter.getActualVelocity()) >= SPIN_UP_TOLERANCE) atSpeedTimer.reset();
        turret.update();
        intake.update();
        transfer.update();
        flowerIntake.update();
        updateAdjustableIntake();

        telemetry.addData("state", state);
        telemetry.addData("shot", shot);
        telemetry.addData("x", pose.x());
        telemetry.addData("y", pose.y());
        telemetry.addData("heading", pose.heading());
        telemetry.addData("Shooter target / actual", "%.0f / %.0f", shooter.getVelocity(), shooter.getActualVelocity());
        telemetry.addData("Turret target / actual", "%.1f / %.1f deg%s", turret.getTargetDegrees(), turret.getDegrees(),
                turret.wasClipped() ? "  AT SOFT LIMIT" : "");
        telemetry.addData("Adjustable intake", (adjustableIntakeUp ? "UP" : adjustableIntakeLimp ? "DOWN (limp)" : "DOWN")
                + (pollenHeld ? " (pollen)" : ""));
        if (turret.isCutOff()) telemetry.addLine("TURRET CUT OFF: passed " + Turret.CUTOFF_DEG + " deg.");

        if (follower.currentPath() != null) {
            telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
            telemetry.addData("Path number", follower.pathIndex());
        }
    }

    /** Same as TeleOp: pollen seen > POLLEN_SEEN_TIME lifts; losing it lowers in thirds, then the servo goes limp. */
    private void updateAdjustableIntake() {
        if (!pollen.isPollenAtSensor()) pollenTimer.reset();
        boolean pollenSeen = pollenTimer.seconds() > POLLEN_SEEN_TIME;
        if (pollenSeen != pollenHeld) {
            pollenHeld = pollenSeen;
            adjustableIntakeUp = pollenSeen;
            adjustableIntakeTimer.reset();
        }
        if (adjustableIntakeUp) {
            adjustableIntakeFrom = Teleop.ADJUSTABLE_INTAKE_UP; // later lowerings start from UP
            adjustableIntake.setPosition(Teleop.ADJUSTABLE_INTAKE_UP);
            if (adjustableIntakeLimp) {
                adjustableIntake.setPwmEnable(); // powered again only to lift
                adjustableIntakeLimp = false;
            }
        } else if (adjustableIntakeTimer.seconds() >= 2 * Teleop.ADJUSTABLE_INTAKE_STEP_DELAY + Teleop.ADJUSTABLE_INTAKE_LIMP_DELAY) {
            if (!adjustableIntakeLimp) { // all the way down: cut power so it goes limp
                adjustableIntake.setPwmDisable();
                adjustableIntakeLimp = true;
            }
        } else {
            int step = Math.min(3, 1 + (int) (adjustableIntakeTimer.seconds() / Teleop.ADJUSTABLE_INTAKE_STEP_DELAY));
            adjustableIntake.setPosition(adjustableIntakeFrom
                    + (Teleop.ADJUSTABLE_INTAKE_DOWN - adjustableIntakeFrom) * step / 3);
        }
    }

    public Path prepGardenPath() {
        return Paths.line(start, prepGarden).linear(h(180), h(-90));
    }

    public Path gardenPath() {
        return Paths.line(prepGarden, garden).linear(h(-90), h(270))
                .with(Constants.foresightConfig.maxVelocityConstraint.at(40.0));
    }

    public Path otherSidePath() {
        return Paths.curve(garden, otherSideControl, otherSide).linear(h(-90), h(-160)) // GUESS: -160 (not 180) so the turret needs ~+104 deg, inside its +110 soft limit; wrong = turret stops at the limit and the shot misses
                .with(Constants.foresightConfig.maxVelocityConstraint.at(50.0));
    }

    public Path prepFlowerPath() {
        return Paths.line(otherSide, prepFlower).linear(h(-160), h(90))
                .with(Constants.foresightConfig.maxVelocityConstraint.at(40.0));
    }

    public Path intakeFlowerPath() {
        return Paths.line(prepFlower, flower).linear(h(90), h(90))
                .with(Constants.foresightConfig.maxVelocityConstraint.at(40.0));
    }

    /** Even legs back out of the current flower, odd legs drive back in; same heading and speed as its intake path. */
    public Path wigglePath(int leg) {
        Pose in = wiggleFlower2 ? flower2 : flower, out = wiggleFlower2 ? flower2Out : flowerOut;
        double heading = h(wiggleFlower2 ? 180 : 90);
        return (leg % 2 == 0 ? Paths.line(in, out) : Paths.line(out, in)).linear(heading, heading)
                .with(Constants.foresightConfig.maxVelocityConstraint.at(40.0));
    }

    public Path prepFlower2Path() {
        return Paths.curve(flower, prepFlower2Control, prepFlower2).linear(h(90), h(180))
                .with(Constants.foresightConfig.maxVelocityConstraint.at(48.0));
    }

    public Path intakeFlower2Path() {
        return Paths.line(prepFlower2, flower2).linear(h(180), h(180))
                .with(Constants.foresightConfig.maxVelocityConstraint.at(40.0));
    }

    public Path shootPath() {
        return Paths.line(flower2, shoot).linear(h(180), h(180))
                .with(Constants.foresightConfig.maxVelocityConstraint.at(50.0));
    }

    public Path parkPath() {
        return Paths.line(shoot, park).linear(h(180), h(180));
    }
}
