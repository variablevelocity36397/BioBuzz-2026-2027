package org.firstinspires.ftc.teamcode.teleop;

import android.annotation.SuppressLint;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.sensors.four_pollen;
import org.firstinspires.ftc.teamcode.subsytems.AimTable;
import org.firstinspires.ftc.teamcode.subsytems.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsytems.Intake;
import org.firstinspires.ftc.teamcode.subsytems.MotorToggle;
import org.firstinspires.ftc.teamcode.subsytems.ServoToggle;
import org.firstinspires.ftc.teamcode.subsytems.Shooter;
import org.firstinspires.ftc.teamcode.subsytems.Turret;

/**
 * Odometry aim (same as TeleopAimTable's odo mode, no camera): the aim table sets turret, hood and flywheel speed from
 * the robot's pose. Init: turret must face front (zeroed there), robot on the garden start pose; dpad left/right = alliance.
 * Always aims at our alliance's goals: the goal follows the robot's half (red frame y < 72 = the recorded goal, else
 * the one reflected across y = 72, AimTable.lookupOther). GP2 B toggles override: GP2 L1/R1 = hood -/+ 5 deg, GP2 right stick X =
 * turret (soft limits kept); speed still from the table. Empty table = turret front, hood start, SHOOTER_VELOCITY.
 */
@TeleOp(name = "TeleOp", group = "TeleOp")
public class Teleop extends OpMode {
    private static final double SLOW_SPEED = 0.4;
    private static final double TURN_SCALE = 0.85;
    public static final double SHOOTER_VELOCITY = 1970; // used only when the aim table is empty
    private static final double SPIN_UP_TOLERANCE = 12.5;
    private static final double READY_VELOCITY_TOLERANCE = 40; // ticks/s either side of target = "at speed" for the light
    // GUESS: deg the turret may be off its target and still count as aimed; too small = light flickers red while
    // the turret settles/wobbles, too big = light goes green while still visibly off target
    private static final double READY_TURRET_TOLERANCE_DEG = 3;
    // GUESS: deg from a soft limit the measured turret angle counts as "at the limit" (orange light); too small = turret
    // parked at the limit (stops a bit short) shows red instead of orange, too big = orange while still clear of the limit
    private static final double LIMIT_LIGHT_TOLERANCE_DEG = 2;
    private static final double LIGHT_RED = 0.279, LIGHT_ORANGE = 0.333, LIGHT_GREEN = 0.5; // goBILDA RGB indicator servo positions
    public static final double TRANSFER_POWER = 0.9; // transfer feed power, TeleOp and autos
    public static final double FLOWER_INTAKE_UP = 0.8;
    public static final double FLOWER_INTAKE_DOWN = 0.4;
    // GUESS: s after going down before the flower intake goes limp; too short = goes limp before it reaches the bottom,
    // too long = holds a bit longer
    public static final double FLOWER_INTAKE_LIMP_DELAY = 0.5;
    public static final double ADJUSTABLE_INTAKE_UP = 0.55;
    public static final double ADJUSTABLE_INTAKE_DOWN = 0.66;
    public static final double ADJUSTABLE_INTAKE_STEP_DELAY = 0.25; // s between each third on the way down
    // GUESS: s after the last third before the servo goes limp; too short = goes limp before it reaches the bottom, too long = holds a bit longer
    public static final double ADJUSTABLE_INTAKE_LIMP_DELAY = 0.15;
    public static final double POLLEN_SEEN_TIME = 0.025; // s pollen must be seen before the intake auto-lifts
    // X feed: transfer on 0-FEED_PULSE_1_END s, off, on FEED_PULSE_2_START-FEED_END s (shared with the autos)
    public static final double FEED_PULSE_1_END = 0.2, FEED_PULSE_2_START = 0.6, FEED_END = 1.0;
    public static final double HOOD_START_DEG = 50.2; // = servo 0.82, the old hood start; used when the table is empty
    private static final double OVERRIDE_HOOD_STEP_DEG = 5;
    // GUESS: full stick = this many deg/s of turret target; too high = hard to aim finely (turret speed itself is capped by Turret.MAX_POWER)
    private static final double OVERRIDE_TURRET_RATE = 90;
    // GUESS: deadband (in) either side of midfield so the goal doesn't flip back and forth on the line; too small =
    // turret swings between goals while driving along midfield, too big = keeps aiming at the old goal a bit past the line
    public static final double MIDFIELD_Y = 72, MIDFIELD_DEADBAND = 3;

    // Set by the autos' stop() (static = survives into the next OpMode); TeleOp starts here once, then clears it
    public static Pose autoEndPose;
    public static AimTable.Alliance autoAlliance; // same, the alliance the auto ran as

    private MecanumDrive drive;
    private Shooter shooter;
    private final ElapsedTime spinUpTimer = new ElapsedTime();
    private double spinUpTime = -1; // -1 = not at speed yet
    private DcMotorEx intake;
    private static final double INTAKE_JAM_AMPS = 7; // forward intake at or over this...
    private static final double INTAKE_JAM_TIME = 0.1; // ...for this many s straight = jam
    private static final double INTAKE_UNJAM_TIME = 0.07; // s reversed before running forward again
    private boolean unjamming;
    private final ElapsedTime unjamTimer = new ElapsedTime();
    private final ElapsedTime jamTimer = new ElapsedTime(); // time the current has been at/over the limit
    private MotorToggle transfer;
    private ServoToggle flowerIntake; // off = up, on = down
    private ServoImplEx adjustableIntake;
    private boolean adjustableIntakeLimp;
    private boolean adjustableIntakeUp;
    private final ElapsedTime adjustableIntakeTimer = new ElapsedTime();
    private four_pollen pollen;
    private boolean pollenHeld;
    private final ElapsedTime pollenTimer = new ElapsedTime();
    private Servo hood;
    private PinpointLocalizer localizer;
    private Turret turret;
    private Servo rgbIndicator;
    private AimTable table;
    private AimTable.Alliance alliance = AimTable.Alliance.RED;
    private boolean otherGoal; // true = aiming at our mirrored goal (robot on the y > 72 half, red frame)
    private boolean override;
    private double hoodDeg = HOOD_START_DEG;
    private double turretDeg; // turret target, deg (+ = left)
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime transferTimer = new ElapsedTime();
    private boolean sequenceActive; // true during the X feed sequence; a field so it lasts across loops
    boolean flag = true;

    @Override
    public void init() {
        drive = new MecanumDrive(hardwareMap);
        shooter = new Shooter(hardwareMap, SHOOTER_VELOCITY, 0); // fixed velocity, no step
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        transfer = new MotorToggle(hardwareMap, "transfer", true, TRANSFER_POWER); // feeds at TRANSFER_POWER; idle power set each loop
        // Moves to the start position during init
        flowerIntake = new ServoToggle(hardwareMap.get(Servo.class, "flowerintake2"), FLOWER_INTAKE_UP, FLOWER_INTAKE_DOWN,
                FLOWER_INTAKE_LIMP_DELAY); // limp once down
        adjustableIntake = hardwareMap.get(ServoImplEx.class, "adjustableintake");
        adjustableIntake.setPosition(ADJUSTABLE_INTAKE_DOWN);
        pollen = new four_pollen(hardwareMap);
        hood = hardwareMap.get(Servo.class, "hood");
        hood.setPosition(AimTable.hoodServo(hoodDeg)); // clipped to the hood's stall limits
        localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        turret = new Turret(hardwareMap); // zeroes here: turret must face front
        rgbIndicator = hardwareMap.get(Servo.class, "rgbIndicator");
        table = new AimTable();
        if (autoAlliance != null) alliance = autoAlliance; // dpad can still change it in init
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpadLeftWasPressed() || gamepad2.dpadLeftWasPressed()) alliance = AimTable.Alliance.BLUE;
        if (gamepad1.dpadRightWasPressed() || gamepad2.dpadRightWasPressed()) alliance = AimTable.Alliance.RED;
        telemetry.addLine("Turret must face FRONT now (zeroed at init). Robot on the garden start pose.");
        telemetry.addData("Alliance (dpad left = blue, right = red)", alliance);
        telemetry.addData("Start pose", autoEndPose != null ? "end of auto " + autoEndPose : "garden start (no auto ran)");
        telemetry.addData("Aim table rows", table.rows().size());
        telemetry.update();
    }

    @Override
    public void start() {
        localizer.setPose(autoEndPose != null ? autoEndPose : alliance.start);
        autoEndPose = null;
        autoAlliance = null; // a later TeleOp run (practice) starts from the garden again
        loopTimer.reset();

    }

    @SuppressLint("DefaultLocale")
    @Override
    public void loop() {
        double dt = loopTimer.seconds();
        loopTimer.reset();
        // GP2 dpad re-localizes to a corner, seen from our driver side (red frame, flipped for blue): robot pushed into the
        // corner with its back on the end wall, same offsets as the garden start pose
        // read all four every loop so an unread press isn't replayed next loop
        boolean dl = gamepad2.dpadLeftWasPressed(), dr = gamepad2.dpadRightWasPressed(),
                du = gamepad2.dpadUpWasPressed(), dd = gamepad2.dpadDownWasPressed();
        Pose corner = dr ? new Pose(10.1, 13.7, Math.toRadians(90))     // near left = red garden (start)
                : dl ? new Pose(10.1, 130.3, Math.toRadians(-90))         // far left = our other garden, same x, still red side
                : du ? new Pose(133.9, 130.3, Math.toRadians(-90))        // far right
                : dd ? new Pose(133.9, 13.7, Math.toRadians(90))          // near right
                : null;
        if (corner != null) localizer.setPose(AimTable.toRed(corner, alliance)); // toRed is its own inverse
        localizer.update();
        Pose pose = localizer.state().pose();
        double redY = AimTable.toRed(pose, alliance).y();
        otherGoal = redY > MIDFIELD_Y + MIDFIELD_DEADBAND || (otherGoal && redY >= MIDFIELD_Y - MIDFIELD_DEADBAND);

        // hold R2 for slow mode
        boolean slowMode = gamepad1.right_trigger > 0.2;
        drive.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x * TURN_SCALE,
                slowMode ? SLOW_SPEED : 1.0);

        if (gamepad1.aWasPressed()) {
            shooter.toggle();
            spinUpTimer.reset();
            spinUpTime = -1;
        }
        // toggle intake
        if (gamepad1.bWasPressed()) {
            unjamming = false; // a driver press overrides an unjam in progress
            if (flag) {
                intake.setPower(1);
            } else {
                intake.setPower(0);
            }
            flag = !flag;
        }
        // reverse intake. no matter what, if u reverse intake, next forward intake will alwyas power it forward
        if (gamepad2.aWasPressed()) {
            unjamming = false;
            flag = true;
            intake.setPower(-1);
        }
        // Jam: running forward with current at the limit for 0.1 s = reverse 0.08 s, then forward again
        boolean overCurrent = !unjamming && intake.getPower() > 0 && intake.getCurrent(CurrentUnit.AMPS) >= INTAKE_JAM_AMPS;
        if (!overCurrent) jamTimer.reset();
        if (unjamming && unjamTimer.seconds() >= INTAKE_UNJAM_TIME) {
            unjamming = false;
            intake.setPower(1);
        } else if (overCurrent && jamTimer.seconds() >= INTAKE_JAM_TIME) {
            unjamming = true;
            unjamTimer.reset();
            intake.setPower(-1);
        }
        // Transfer only runs while the shooter is on: X feeds twice (on 0-0.2 s, off 0.4 s, on 0.6-1.0 s)
        if (gamepad1.xWasPressed() && shooter.isOn()) {
            transferTimer.reset();
            transfer.set(true);
            sequenceActive = true;
        }

        double t = transferTimer.seconds();
        if (!shooter.isOn() || t >= FEED_END) sequenceActive = false;

        if (t > FEED_PULSE_1_END && t < FEED_PULSE_2_START) transfer.set(false);
        if (t > FEED_PULSE_2_START && t < FEED_END && sequenceActive) transfer.set(true);
        if (transfer.isOn() && (t >= FEED_END || !sequenceActive)) transfer.set(false);
        // Flower intake: GP2 Triangle moves it up/down
        if (gamepad2.yWasPressed()) flowerIntake.toggle();
        // Adjustable intake: GP1 Triangle moves it up/down
        if (gamepad1.yWasPressed()) {
            adjustableIntakeUp = !adjustableIntakeUp;
            adjustableIntakeTimer.reset();
        }
        // Seen > 0.025 s lifts (a ball at 1150 rpm only passes the sensor for a moment), losing it lowers (same thirds, then limp). Edge-triggered so GP1 Triangle still works
        boolean pollenNow = pollen.isPollenAtSensor();
        if (!pollenNow) pollenTimer.reset();
        boolean pollenSeen = pollenTimer.seconds() > POLLEN_SEEN_TIME;
        if (pollenSeen != pollenHeld) {
            pollenHeld = pollenSeen;
            adjustableIntakeUp = pollenSeen;
            adjustableIntakeTimer.reset();
        }

        // Aim from the odo table; in override GP2 moves hood and turret by hand, starting from there
        AimTable.Aim aim = otherGoal ? table.lookupOther(pose, alliance) : table.lookup(pose, alliance);
        if (gamepad2.bWasPressed()) override = !override;
        // read every loop so presses outside override aren't replayed later
        boolean hoodDown = gamepad2.leftBumperWasPressed(), hoodUp = gamepad2.rightBumperWasPressed();
        if (override) {
            if (hoodDown) hoodDeg -= OVERRIDE_HOOD_STEP_DEG;
            if (hoodUp) hoodDeg += OVERRIDE_HOOD_STEP_DEG;
            turretDeg -= gamepad2.right_stick_x * OVERRIDE_TURRET_RATE * dt; // stick right = turret right (- deg)
        } else {
            hoodDeg = aim == null ? HOOD_START_DEG : aim.hoodDeg;
            turretDeg = aim == null ? 0 : aim.turretDeg;
        }
        turret.setMaxPower(override ? Turret.MAX_POWER / 2 : Turret.MAX_POWER); // manual turret at half speed
        hoodDeg = Range.clip(hoodDeg, AimTable.HOOD_MIN_DEG, AimTable.HOOD_MAX_DEG);
        hood.setPosition(AimTable.hoodServo(hoodDeg));
        turret.setTargetDegrees(turretDeg); // clipped to the soft limits
        turretDeg = turret.getTargetDegrees(); // so the stick can't wind the target past a limit
        shooter.setVelocity(aim == null ? SHOOTER_VELOCITY : aim.velocity);

        shooter.update();
        turret.update();
        flowerIntake.update();
        // Idles slowly backwards only while the shooter is on; fully stopped otherwise
        if (!sequenceActive) transfer.setOffPower(!flag ? -0.475 : 0);
        transfer.update();
        if (adjustableIntakeUp) {
            adjustableIntake.setPosition(ADJUSTABLE_INTAKE_UP);
            if (adjustableIntakeLimp) {
                adjustableIntake.setPwmEnable(); // powered again only to lift
                adjustableIntakeLimp = false;
            }
        } else if (adjustableIntakeTimer.seconds() >= 2 * ADJUSTABLE_INTAKE_STEP_DELAY + ADJUSTABLE_INTAKE_LIMP_DELAY) {
            // All the way down: cut power so it goes limp
            if (!adjustableIntakeLimp) {
                adjustableIntake.setPwmDisable();
                adjustableIntakeLimp = true;
            }
        } else {
            // Down in thirds: 1/3 right away, 2/3 after 0.25 s, full after 0.5 s
            int step = Math.min(3, 1 + (int) (adjustableIntakeTimer.seconds() / ADJUSTABLE_INTAKE_STEP_DELAY));
            adjustableIntake.setPosition(ADJUSTABLE_INTAKE_UP + (ADJUSTABLE_INTAKE_DOWN - ADJUSTABLE_INTAKE_UP) * step / 3);
        }

        double shooterError = shooter.getVelocity() - shooter.getActualVelocity();
        if (shooter.isOn() && spinUpTime < 0 && Math.abs(shooterError) < SPIN_UP_TOLERANCE) {
            spinUpTime = spinUpTimer.seconds();
        }

        // Orange = turret at/past a soft limit (measured) or asked past one; else green = flywheel at speed and turret on target; red otherwise
        double turretDegNow = turret.getDegrees();
        boolean atLimit = turret.wasClipped() || turretDegNow >= Turret.MAX_DEG - LIMIT_LIGHT_TOLERANCE_DEG
                || turretDegNow <= Turret.MIN_DEG + LIMIT_LIGHT_TOLERANCE_DEG;
        boolean ready = shooter.isOn() && Math.abs(shooterError) <= READY_VELOCITY_TOLERANCE && !turret.wasClipped()
                && !turret.isCutOff() && Math.abs(turret.getTargetDegrees() - turret.getDegrees()) <= READY_TURRET_TOLERANCE_DEG;
        rgbIndicator.setPosition(atLimit ? LIGHT_ORANGE : ready ? LIGHT_GREEN : LIGHT_RED);

        if (gamepad2.aWasPressed()) {

        }

        telemetry.addData("Left Stick", "drive / strafe");
        telemetry.addData("Right Stick X", "turn (" + TURN_SCALE + ")");
        telemetry.addData("R2 (hold) - slow mode", slowMode);
        telemetry.addData("Cross - shooter", shooter.isOn());
        telemetry.addData("Circle - intake", unjamming ? "UNJAMMING (reversed)" : "");
        telemetry.addData("Square - transfer", transfer.isOn());
        telemetry.addData("GP2 B - aim override", override ? "ON (GP2 L1/R1 hood 5 deg, right stick X turret)" : "off (table)");
        telemetry.addData("Goal (follows field half)", alliance + (otherGoal ? " mirrored goal (y > 72)" : " recorded goal (y < 72)"));
        telemetry.addData("GP2 dpad - re-localize", "R red garden  L other garden (far left)  U far-right  D near-right");
        telemetry.addData("Pose", String.format("x %.1f  y %.1f  h %.1f", pose.x(), pose.y(), Math.toDegrees(pose.heading())));
        telemetry.addData("Aim table", aim == null ? "EMPTY, using defaults" : table.rows().size() + " rows");
        telemetry.addData("Hood", "%.1f deg (servo %.3f)", hoodDeg, AimTable.hoodServo(hoodDeg));
        telemetry.addData("Turret target / actual", "%.1f / %.1f deg%s", turret.getTargetDegrees(), turret.getDegrees(),
                turret.wasClipped() ? "  AT SOFT LIMIT" : "");
        if (turret.isCutOff()) telemetry.addLine("TURRET CUT OFF: passed " + Turret.CUTOFF_DEG + " deg. Restart the OpMode.");
        telemetry.addData("GP2 Triangle - flower intake", flowerIntake.isOn() ? (flowerIntake.isLimp() ? "DOWN (limp)" : "DOWN") : "UP");
        telemetry.addData("GP1 Triangle - adjustable intake", adjustableIntakeUp ? "UP" : adjustableIntakeLimp ? "DOWN (limp)" : "DOWN");
        telemetry.addData("Pollen sensor", (pollenNow ? "SEEN" : "clear") + (pollenHeld ? " (lifted)" : ""));
        telemetry.addData("Shot ready (light)", ready ? "GREEN" : "RED");
        telemetry.addData("Shooter target velocity", shooter.getVelocity());
        telemetry.addData("Shooter actual velocity", "%.1f", shooter.getActualVelocity());
        telemetry.addData("Shooter error", "%.1f", shooterError);
        telemetry.addData("Shooter spin-up time", !shooter.isOn() ? "off"
                : spinUpTime < 0 ? String.format("spinning up... %.2f s", spinUpTimer.seconds())
                : String.format("%.2f s", spinUpTime));
        telemetry.update();
    }
}
