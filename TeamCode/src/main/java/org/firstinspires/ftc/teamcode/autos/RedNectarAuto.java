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
 * Red nectar side with mechanisms, same format as RedNectarSolo. Shoots the preload at the start, takes the garden
 * (same garden paths as RedNectarSolo), waits SHOOT_WAIT at the shoot pose and shoots (flower intake drops as that feed starts), intakes
 * the flower with the out/in/out wiggle, lifts the flower intake and shoots again at the shoot pose, then parks.
 * Aims every loop from the odo aim table like TeleOp. Adjustable intake lifts on pollen like TeleOp. Init: turret must face front (zeroed there).
 */
@Autonomous(name = "RedNectarAuto", group = "Autonomous")
public class RedNectarAuto extends OpMode {
    private static final double SPIN_UP_TOLERANCE = 20; // ticks/s; spin-up ends inside this...
    private static final double SPIN_UP_TIMEOUT = 3;    // ...or this many s after the shooter turned on
    private static final double AT_SPEED_HOLD = 0.2;    // s the shooter must stay inside SPIN_UP_TOLERANCE before spin-up counts as done
    private static final double PRELOAD_AT_SPEED_HOLD = 0.4; // s, same but for the preload (first) shot
    private static final double EARLY_SPIN_UP = 1.75;   // s before the end of the path into a shot the shooter turns on
    private static final double AFTER_FEED_WAIT = 0.5;  // s after the transfer stops before the next path
    private static final double TRANSFER_IDLE = -0.475; // transfer runs backwards whenever the intake is on
    private static final double FLOWER_INTAKE_INIT = 0.9;     // flower intake position during init
    private static final double ADJUSTABLE_INTAKE_INIT = 0.3; // held here during init, lowered at start
    private static final double POLLEN_SEEN_TIME = 0.025;     // s pollen must be seen before the intake lifts (same as TeleOp)
    private static final double INTAKE_FLOWER_TIMEOUT = 3;    // s; an intake flower / wiggle move not done by then moves on
    private static final double GARDEN_TIMEOUT = 1;           // s; the garden path not done by then holds where it is and moves on
    private static final double WIGGLE_DISTANCE = 3;          // in, backed out (+x) from where the intake path stopped
    private static final int WIGGLE_LEGS = 3;                 // out, in, out
    private static final double SHOOT_WAIT = 5;               // s waited at the shoot pose (after the garden) before that shot

    private enum State {
        SPIN_UP, FEED, AFTER_FEED, PREP_GARDEN, GARDEN, GARDEN_WAIT, SHOOT, SHOOT_WAIT, PREP_FLOWER, INTAKE_FLOWER, WIGGLE,
        SHOOT_2, PARK, PARK_WAIT, DONE
    }

    private Follower follower;
    private State state;
    private final ElapsedTime timer = new ElapsedTime(); // states run one at a time, so one timer covers them all
    private final ElapsedTime spinUpTimer = new ElapsedTime(); // since the shooter turned on (may be before SPIN_UP)
    private final ElapsedTime atSpeedTimer = new ElapsedTime(); // time the shooter has been on and at speed
    private State afterShot;     // where to go once the current shot's feed ends
    private int shot;
    private int wiggleLeg; // 0-based leg of the WIGGLE out/in moves
    private Pose flowerIn; // where the intake path actually stopped (short of flower if it hit the flower)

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
    private final Pose prepGarden = poseFactory.of(8.8, 30.713, 0); // garden poses same as RedNectarSolo
    private final Pose garden = poseFactory.of(7.5, 10.00, 0);
    private final Pose shoot = poseFactory.of(38.000, 14.812, 0);
    private final Pose prepFlower = poseFactory.of(22.577, 48.499, 0);
    private final Pose flower = poseFactory.of(15.7, 48.399, 0);
    private final Pose park = poseFactory.of(15.702, 93, 0);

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
                if (afterShot == State.PREP_FLOWER) flowerIntake.set(true); // shot before the flower: flower intake down
                break;
            case PREP_GARDEN:     follower.follow(prepGardenPath());     break;
            case GARDEN:          follower.follow(gardenPath());         break;
            case SHOOT:           follower.follow(shootPath());          break;
            case PREP_FLOWER:     follower.follow(prepFlowerPath());     break;
            case INTAKE_FLOWER:   follower.follow(intakeFlowerPath());   break;
            case WIGGLE:          follower.follow(wigglePath(wiggleLeg)); break;
            case SHOOT_2:
                flowerIntake.set(false); // lift on the way to the shoot pose
                follower.follow(shoot2Path());
                break;
            case PARK:            follower.follow(parkPath());           break;
            case DONE:            follower.hold(follower.pose()); break; // hold the end pose until the driver stops the OpMode
            default:              break; // wait states only use the timer
        }
    }

    private void updateStateMachine() {
        switch (state) {
            case SPIN_UP:
                if (atSpeedTimer.seconds() > (shot == 1 ? PRELOAD_AT_SPEED_HOLD : AT_SPEED_HOLD) || spinUpTimer.seconds() > SPIN_UP_TIMEOUT) setState(State.FEED);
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
                    follower.hold(follower.pose()); // stuck short of the end: stop pushing, SHOOT's path replaces this
                    setState(State.GARDEN_WAIT);
                } else if (!follower.isBusy()) setState(State.GARDEN_WAIT);
                break;
            case GARDEN_WAIT:     if (timer.milliseconds() > 750) setState(State.SHOOT);        break;
            case SHOOT:           if (!follower.isBusy()) setState(State.SHOOT_WAIT);           break;
            case SHOOT_WAIT:
                if (timer.seconds() > SHOOT_WAIT - EARLY_SPIN_UP) shooterOn(); // spin up EARLY_SPIN_UP before the wait ends
                if (timer.seconds() > SHOOT_WAIT) shoot(State.PREP_FLOWER);
                break;
            case PREP_FLOWER:     if (!follower.isBusy()) setState(State.INTAKE_FLOWER);        break;
            case INTAKE_FLOWER:
            case WIGGLE: {
                boolean stuck = timer.seconds() > INTAKE_FLOWER_TIMEOUT; // stuck short of the end: next move replaces this one
                if (!stuck && follower.isBusy()) break;
                if (state == State.INTAKE_FLOWER) { // intake path done: back out immediately, the out leg replaces the intake path
                    wiggleLeg = 0;
                    flowerIn = follower.pose();
                    setState(State.WIGGLE);
                    break;
                }
                wiggleLeg++;
                if (wiggleLeg < WIGGLE_LEGS) setState(State.WIGGLE);
                else setState(State.SHOOT_2); // SHOOT_2's path replaces the last leg
                break;
            }
            case SHOOT_2:         if (!follower.isBusy()) shoot(State.PARK);                    break;
            case PARK:            if (!follower.isBusy()) setState(State.PARK_WAIT);            break;
            case PARK_WAIT:       if (timer.milliseconds() > 1000) setState(State.DONE);        break;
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
        shoot(State.PREP_GARDEN); // preload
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
        boolean shotAtEnd = state == State.SHOOT_2; // SHOOT spins up near the end of SHOOT_WAIT instead
        if (shotAtEnd && follower.distanceToEndpoint() < EARLY_SPIN_UP * Math.abs(follower.tangentialVelocity())) shooterOn();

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
                .with(Constants.foresightConfig.maxVelocityConstraint.at(30.0));
    }

    public Path shootPath() {
        return Paths.line(garden, shoot).constant(h(180))
                .with(Constants.foresightConfig.maxVelocityConstraint.at(40.0));
    }

    public Path prepFlowerPath() {
        return Paths.line(shoot, prepFlower).constant(h(180))
                .with(Constants.foresightConfig.maxVelocityConstraint.at(40.0));
    }

    public Path intakeFlowerPath() {
        return Paths.line(prepFlower, flower).constant(h(180))
                .with(Constants.foresightConfig.maxVelocityConstraint.at(40.0));
    }

    /** Even legs back out WIGGLE_DISTANCE from where the intake stopped, odd legs drive back in; same heading as the intake path. */
    public Path wigglePath(int leg) {
        Pose out = flowerIn.withX(flowerIn.x() + (alliance == AimTable.Alliance.RED ? WIGGLE_DISTANCE : -WIGGLE_DISTANCE)); // flowerIn is already in this alliance's frame
        return (leg % 2 == 0 ? Paths.line(flowerIn, out) : Paths.line(out, flowerIn)).constant(h(180))
                .with(Constants.foresightConfig.maxVelocityConstraint.at(40.0));
    }

    public Path shoot2Path() {
        return Paths.line(flower, shoot).constant(h(180));
    }

    public Path parkPath() {
        return Paths.line(shoot, park).constant(h(180));
    }
}
