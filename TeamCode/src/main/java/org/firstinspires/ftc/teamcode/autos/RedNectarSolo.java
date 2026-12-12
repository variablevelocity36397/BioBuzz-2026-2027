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
 * Red nectar side solo with mechanisms. Shoots at the start, at the other side (flower intake drops as that feed
 * starts), at flower 1 (1 s constant feed), and at the shoot pose (flower intake lifts on the way), then parks.
 * Aims every loop from the odo aim table like TeleOp. Adjustable intake lifts on pollen like TeleOp. Init: turret must face front (zeroed there).
 */
@Autonomous(name = "RedNectarSolo", group = "Autonomous")
public class RedNectarSolo extends OpMode {
    private static final double SPIN_UP_TOLERANCE = 20; // ticks/s; spin-up ends inside this...
    private static final double SPIN_UP_TIMEOUT = 3;    // ...or this many s after the shooter turned on
    private static final double EARLY_SPIN_UP = 1;      // s before the end of the path into a shot the shooter turns on
    private static final double CONSTANT_FEED_TIME = 1; // s, flower 1 shot
    private static final double AFTER_FEED_WAIT = 0.5;  // s after the transfer stops before the next path
    private static final double TRANSFER_IDLE = -0.475; // transfer runs backwards whenever the intake is on
    private static final double ADJUSTABLE_INTAKE_INIT = 0.3; // held here during init, lowered at start
    private static final double POLLEN_SEEN_TIME = 0.025;     // s pollen must be seen before the intake lifts (same as TeleOp)
    private static final double INTAKE_FLOWER_TIMEOUT = 3;    // s; an intake flower path not done by then goes to its shot

    private enum State {
        SPIN_UP, FEED, AFTER_FEED, GARDEN, GARDEN_WAIT, OTHER_SIDE, PREP_FLOWER, INTAKE_FLOWER,
        PREP_FLOWER_2, INTAKE_FLOWER_2, INTAKE_WAIT_2, SHOOT, PARK, DONE
    }

    private Follower follower;
    private State state;
    private final ElapsedTime timer = new ElapsedTime(); // states run one at a time, so one timer covers them all
    private final ElapsedTime spinUpTimer = new ElapsedTime(); // since the shooter turned on (may be before SPIN_UP)
    private State afterShot;     // where to go once the current shot's feed ends
    private boolean constantFeed; // true = transfer on for CONSTANT_FEED_TIME, false = TeleOp's two-pulse feed
    private int shot;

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

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(38.000, 10.300, -180);
    private final Pose garden = poseFactory.of(11.500, 10.300, 0);
    private final Pose otherSideControl = poseFactory.of(32.787, 41.517, 0);
    private final Pose otherSide = poseFactory.of(30.15, 127.34, 0);
    private final Pose prepFlower = poseFactory.of(49.000, 113.092, 0);
    private final Pose flower = poseFactory.of(49.000, 130, 0);
    private final Pose prepFlower2Control = poseFactory.of(15.467, 102.370, 0);
    private final Pose prepFlower2 = poseFactory.of(25.587, 48.399, 0);
    private final Pose flower2 = poseFactory.of(13, 48.399, 0);
    private final Pose shoot = poseFactory.of(41.269, 11.000, 0);
    private final Pose park = poseFactory.of(15.702, 93.000, 0);

    /** Spin up, feed, then go to next. */
    private void shoot(State next, boolean constant) {
        afterShot = next;
        constantFeed = constant;
        shot++;
        setState(State.SPIN_UP);
    }

    /** Shooter on; the spin-up timeout counts from the first call. */
    private void shooterOn() {
        if (!shooter.isOn()) spinUpTimer.reset();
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
            case GARDEN:          follower.follow(gardenPath());         break;
            case OTHER_SIDE:      follower.follow(otherSidePath());      break;
            case PREP_FLOWER:     follower.follow(prepFlowerPath());     break;
            case INTAKE_FLOWER:   follower.follow(intakeFlowerPath());   break;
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
                if (Math.abs(shooter.getVelocity() - shooter.getActualVelocity()) < SPIN_UP_TOLERANCE
                        || spinUpTimer.seconds() > SPIN_UP_TIMEOUT) setState(State.FEED);
                break;
            case FEED: {
                double t = timer.seconds();
                if (t >= (constantFeed ? CONSTANT_FEED_TIME : Teleop.FEED_END)) {
                    transfer.set(false);
                    shooter.set(false);
                    setState(State.AFTER_FEED);
                } else {
                    transfer.set(constantFeed || t < Teleop.FEED_PULSE_1_END || t > Teleop.FEED_PULSE_2_START); // same pulses as TeleOp X
                }
                break;
            }
            case AFTER_FEED:      if (timer.seconds() > AFTER_FEED_WAIT) setState(afterShot);   break;
            case GARDEN:          if (!follower.isBusy()) setState(State.GARDEN_WAIT);          break;
            case GARDEN_WAIT:     if (timer.milliseconds() > 300) setState(State.OTHER_SIDE);   break;
            case OTHER_SIDE:      if (!follower.isBusy()) shoot(State.PREP_FLOWER, false);      break;
            case PREP_FLOWER:     if (!follower.isBusy()) setState(State.INTAKE_FLOWER);        break;
            case INTAKE_FLOWER:
                if (timer.seconds() > INTAKE_FLOWER_TIMEOUT) {
                    follower.hold(follower.pose()); // stuck short of the end: stop pushing and shoot from here
                    shoot(State.PREP_FLOWER_2, true);
                } else if (!follower.isBusy()) shoot(State.PREP_FLOWER_2, true);
                break;
            case PREP_FLOWER_2:   if (!follower.isBusy()) setState(State.INTAKE_FLOWER_2);      break;
            case INTAKE_FLOWER_2:
                if (timer.seconds() > INTAKE_FLOWER_TIMEOUT) setState(State.SHOOT); // stuck: SHOOT's path replaces this one
                else if (!follower.isBusy()) setState(State.INTAKE_WAIT_2);
                break;
            case INTAKE_WAIT_2:   if (timer.milliseconds() > 1000) setState(State.SHOOT);       break;
            case SHOOT:           if (!follower.isBusy()) shoot(State.PARK, false);             break;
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
        transfer = new MotorToggle(hardwareMap, "transfer", true, 0.8);
        flowerIntake = new ServoToggle(hardwareMap.get(Servo.class, "flowerintake2"), Teleop.FLOWER_INTAKE_UP, Teleop.FLOWER_INTAKE_DOWN,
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

    @Override
    public void start() {
        adjustableIntakeTimer.reset(); // lowers from INIT to DOWN in thirds, then limp; pollen sensor from then on
        shoot(State.GARDEN, false);
    }

    @Override
    public void loop() {
        follower.update();
        Pose pose = follower.pose();

        // Aim every loop like TeleOp: past midfield aim at our other goal (reflected across y = 72)
        AimTable.Aim aim = pose.y() > Teleop.MIDFIELD_Y ? table.lookupOther(pose, AimTable.Alliance.RED)
                : table.lookup(pose, AimTable.Alliance.RED);
        double hoodDeg = Range.clip(aim == null ? Teleop.HOOD_START_DEG : aim.hoodDeg, AimTable.HOOD_MIN_DEG, AimTable.HOOD_MAX_DEG);
        hood.setPosition(AimTable.hoodServo(hoodDeg));
        turret.setTargetDegrees(aim == null ? 0 : aim.turretDeg); // clipped to the soft limits
        shooter.setVelocity(aim == null ? Teleop.SHOOTER_VELOCITY : aim.velocity);

        // Early spin-up: on the paths that end in a shot, turn the shooter on once the estimated time left
        // (distance left / speed) is under EARLY_SPIN_UP. Errs early: the robot slows down at the end of a path.
        boolean shotAtEnd = state == State.OTHER_SIDE || state == State.INTAKE_FLOWER || state == State.SHOOT;
        if (shotAtEnd && follower.distanceToEndpoint() < EARLY_SPIN_UP * Math.abs(follower.tangentialVelocity())) shooterOn();

        updateStateMachine();

        transfer.setOffPower(intake.isOn() ? TRANSFER_IDLE : 0);
        shooter.update();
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

    public Path gardenPath() {
        return Paths.line(start, garden).constant(Math.toRadians(180))
                .with(Constants.foresightConfig.maxVelocityConstraint.at(30.0));
    }

    public Path otherSidePath() {
        return Paths.curve(garden, otherSideControl, otherSide).constant(Math.toRadians(180))
                .with(Constants.foresightConfig.maxVelocityConstraint.at(50.0));
    }

    public Path prepFlowerPath() {
        return Paths.line(otherSide, prepFlower).linear(Math.toRadians(180), Math.toRadians(90))
                .with(Constants.foresightConfig.maxVelocityConstraint.at(40.0));
    }

    public Path intakeFlowerPath() {
        return Paths.line(prepFlower, flower).linear(Math.toRadians(90), Math.toRadians(90))
                .with(Constants.foresightConfig.maxVelocityConstraint.at(30.0));
    }

    public Path prepFlower2Path() {
        return Paths.curve(flower, prepFlower2Control, prepFlower2).linear(Math.toRadians(90), Math.toRadians(180))
                .with(Constants.foresightConfig.maxVelocityConstraint.at(48.0));
    }

    public Path intakeFlower2Path() {
        return Paths.line(prepFlower2, flower2).linear(Math.toRadians(180), Math.toRadians(180))
                .with(Constants.foresightConfig.maxVelocityConstraint.at(30.0));
    }

    public Path shootPath() {
        return Paths.line(flower2, shoot).linear(Math.toRadians(180), Math.toRadians(180))
                .with(Constants.foresightConfig.maxVelocityConstraint.at(50.0));
    }

    public Path parkPath() {
        return Paths.line(shoot, park).linear(Math.toRadians(180), Math.toRadians(180));
    }
}
