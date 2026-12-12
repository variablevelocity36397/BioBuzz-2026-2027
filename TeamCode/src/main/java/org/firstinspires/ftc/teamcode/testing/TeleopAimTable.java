package org.firstinspires.ftc.teamcode.testing;

import android.annotation.SuppressLint;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
//import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.sensors.four_pollen;
import org.firstinspires.ftc.teamcode.subsytems.AimTable;
import org.firstinspires.ftc.teamcode.subsytems.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsytems.Intake;
import org.firstinspires.ftc.teamcode.subsytems.MotorToggle;
import org.firstinspires.ftc.teamcode.subsytems.ServoToggle;
import org.firstinspires.ftc.teamcode.subsytems.Shooter;
import org.firstinspires.ftc.teamcode.subsytems.Turret;
import org.firstinspires.ftc.teamcode.vision.HiveTagCamera;

/**
 * Teleop with camera + odometry aiming. When the Limelight (on the turret) sees the current goal's tracked tag (red: 32
 * near goal, 35 far goal; blue 40 / 43) and that tag has table data, the tag-space columns set hood and speed, and the
 * turret turns until the tag's tx matches the recorded tx. Whichever of the two tags it sees is used, whatever the
 * field half; if it sees both, odo aims. The far goal is the near one reflected across y = 72, so its tag is looked up in
 * the near tag's columns with camX and tx negated.
 * Otherwise (tag lost for LOST_GRACE_S) the aim table sets turret, hood and flywheel speed from the robot's pose.
 * The camera never changes the odometry pose.
 * Init: turret must face front (zeroed there), robot on the garden start pose; dpad left/right = alliance (start pose).
 * Always aims at our alliance's goals: each alliance has two, reflected across y = 72 (AimTable.lookupOther). After start
 * the goal follows the robot's half (red frame y < 72 = the goal the rows were recorded at, else the mirrored one).
 * GP2 B toggles override: then GP2 L1/R1 = hood -/+ 5 deg and GP2 right stick X = turret (soft limits kept);
 * speed still comes from the table. Empty table = turret front, hood start, SHOOTER_VELOCITY.
 */
@TeleOp(name = "TeleOp Aim Table", group = "Testing")
public class TeleopAimTable extends OpMode {
    // // Starts down (init), R1 toggles up. Set on robot 2026-11-25
    // private static final double ADJUSTABLE_INTAKE_DOWN = 0.635;
    // private static final double ADJUSTABLE_INTAKE_UP = 0.275;

    private static final double SLOW_SPEED = 0.45;
    private static final double TURN_SCALE = 0.85;
    private static final double SHOOTER_VELOCITY = 1970; // used only when the aim table is empty
    private static final double SPIN_UP_TOLERANCE = 12.5;
    private static final double FLOWER_INTAKE_UP = 0.8;
    private static final double FLOWER_INTAKE_DOWN = 0.2;
    private static final double ADJUSTABLE_INTAKE_UP = 0.3;
    private static final double ADJUSTABLE_INTAKE_DOWN = 0.66;
    private static final double ADJUSTABLE_INTAKE_STEP_DELAY = 0.25; // s between each third on the way down
    // GUESS: s after the last third before the servo goes limp; too short = goes limp before it reaches the bottom, too long = holds a bit longer
    private static final double ADJUSTABLE_INTAKE_LIMP_DELAY = 0.15;
    private static final double POLLEN_SEEN_TIME = 0.2; // s pollen must be seen before the intake auto-lifts
    private static final double HOOD_START_DEG = 50.2; // = servo 0.82, Teleop's hood start; used when the table is empty
    private static final double OVERRIDE_HOOD_STEP_DEG = 5;
    // GUESS: full stick = this many deg/s of turret target; too high = hard to aim finely (turret speed itself is capped by Turret.MAX_POWER)
    private static final double OVERRIDE_TURRET_RATE = 90;
    // Measured 2026-12-05: turning the turret left (+ deg) makes tx go DOWN, so -1. Wrong sign = turret turns away from
    // the tag until it loses it (then odo takes over) or hits the soft limit.
    private static final double TX_SIGN = -1;
    // Camera aim ON (user 2026-12-05, Limelight table filled): camera when the goal's tag is seen and has rows, else odo.
    private static final boolean CAMERA_AIM = true;
    // GUESS: share of the tx error corrected per camera frame (1 = all at once). Too high = turret twitches with tx jitter;
    // too low = slow to settle on the tag
    private static final double TX_GAIN = 0.5; // was 0.75, turret jittered (2026-12-05)
    // GUESS: s the last camera aim is held after the tag is lost, so one missed frame (~33 ms at 30 fps) doesn't flip to
    // odo. Kept short: odo is the fast source. Too long = aims on a stale tag; too short = flickers to odo, turret hops
    private static final double LOST_GRACE_S = 0.1;
    // Goal follows the robot's half (red frame): y < 72 = the recorded goal, y > 72 = the rotated one (our other goal).
    // GUESS: deadband (in) either side of midfield so the goal doesn't flip back and forth on the line; too small =
    // turret swings between goals while driving along midfield, too big = keeps aiming at the old goal a bit past the line
    private static final double MIDFIELD_Y = 72, MIDFIELD_DEADBAND = 3;

    private MecanumDrive drive;
    private Shooter shooter;
    private final ElapsedTime spinUpTimer = new ElapsedTime();
    private double spinUpTime = -1; // -1 = not at speed yet
    private Intake intake;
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
    private AimTable table;
    private HiveTagCamera camera;
    private AimTable.TagAim camAim; // last camera aim, null until the tag is first seen
    private int camTag; // tracked-tag index camAim came from
    private double camTurretDeg;
    private final ElapsedTime tagTimer = new ElapsedTime(); // since the tracked tag was last seen
    private final ElapsedTime frameTimer = new ElapsedTime(); // since the last new Limelight frame
    private double frameIntervalMs; // gap between the last two Limelight frames (diagnostic)
    private boolean noRows; // last frame saw the tag but the table has no camera rows for it (diagnostic)
    private AimTable.Alliance alliance = AimTable.Alliance.RED;
    private boolean otherGoal; // true = aiming at our mirrored goal (robot on the y > 72 half, red frame)
    private boolean override;
    private double hoodDeg = HOOD_START_DEG;
    private double turretDeg; // turret target, deg (+ = left)
    private final ElapsedTime loopTimer = new ElapsedTime();
    // private ServoToggle flowerLeft; //left servo for flower intake
    // private ServoToggle flowerRight; //right servo for flower intake
    private final ElapsedTime transferTimer = new ElapsedTime();

    @Override
    public void init() {
        drive = new MecanumDrive(hardwareMap);
        shooter = new Shooter(hardwareMap, SHOOTER_VELOCITY, 0); // fixed velocity, no step
        intake = new Intake(hardwareMap);
        transfer = new MotorToggle(hardwareMap, "transfer", true, 0.8); // feeds at 0.8; idle power set each loop
        // flowerLeft = new ServoToggle(hardwareMap.get(Servo.class, "flowerLeft"),
                // FLOWER_INTAKE_UP, FLOWER_INTAKE_DOWN);
        // flowerRight = new ServoToggle(hardwareMap.get(Servo.class, "flowerRight"),
                // FLOWER_INTAKE_UP, FLOWER_INTAKE_DOWN);
        // // Moves to the start position during init
        flowerIntake = new ServoToggle(hardwareMap.get(Servo.class, "flowerintake2"), FLOWER_INTAKE_UP, FLOWER_INTAKE_DOWN);
        adjustableIntake = hardwareMap.get(ServoImplEx.class, "adjustableintake");
        adjustableIntake.setPosition(ADJUSTABLE_INTAKE_DOWN);
        pollen = new four_pollen(hardwareMap);
        hood = hardwareMap.get(Servo.class, "hood");
        hood.setPosition(AimTable.hoodServo(hoodDeg)); // clipped to the hood's stall limits
        localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        turret = new Turret(hardwareMap); // zeroes here: turret must face front
        table = new AimTable();
        camera = new HiveTagCamera(hardwareMap);
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpadLeftWasPressed() || gamepad2.dpadLeftWasPressed()) alliance = AimTable.Alliance.BLUE;
        if (gamepad1.dpadRightWasPressed() || gamepad2.dpadRightWasPressed()) alliance = AimTable.Alliance.RED;
        telemetry.addLine("Turret must face FRONT now (zeroed at init). Robot on the garden start pose.");
        telemetry.addData("Alliance (dpad left = blue, right = red)", alliance);
        telemetry.addData("Aim table rows", table.rows().size());
        telemetry.update();
    }

    @Override
    public void start() {
        localizer.setPose(alliance.start);
        loopTimer.reset();
    }

    @SuppressLint("DefaultLocale")
    @Override
    public void loop() {
        double dt = loopTimer.seconds();
        loopTimer.reset();
        localizer.update();
        Pose pose = localizer.state().pose();
        double redY = AimTable.toRed(pose, alliance).y();
        boolean other = redY > MIDFIELD_Y + MIDFIELD_DEADBAND || (otherGoal && redY >= MIDFIELD_Y - MIDFIELD_DEADBAND);
        otherGoal = other; // odo goal only; the camera uses whichever tag it sees

        // hold R2 for slow mode
        boolean slowMode = gamepad1.right_trigger > 0.2;
        drive.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x * TURN_SCALE,
                slowMode ? SLOW_SPEED : 1.0);

        if (gamepad1.aWasPressed()) {
            shooter.toggle();
            spinUpTimer.reset();
            spinUpTime = -1;
        }
        // wasPressed() consumes the press, so read it once
        if (gamepad1.bWasPressed()) intake.toggle();
        // Transfer only runs while the shooter is on
        if (gamepad1.xWasPressed() && shooter.isOn()) {
            transferTimer.reset();
            transfer.set(true);
        }
        // Checked every loop so the transfer stops 1 s after the press, or right away if the shooter turns off
        if (transfer.isOn() && (transferTimer.seconds() >= 0.2 || !shooter.isOn())) transfer.set(false);
        // Flower intake: GP2 Triangle moves it up/down
        if (gamepad2.yWasPressed()) flowerIntake.toggle();
        // Adjustable intake: GP1 Triangle moves it up/down
        if (gamepad1.yWasPressed()) {
            adjustableIntakeUp = !adjustableIntakeUp;
            adjustableIntakeTimer.reset();
        }
        // Seen > 0.2 s lifts, losing it lowers (same thirds, then limp). Edge-triggered so GP1 Triangle still works
        boolean pollenNow = pollen.isPollenAtSensor();
        if (!pollenNow) pollenTimer.reset();
        boolean pollenSeen = pollenTimer.seconds() > POLLEN_SEEN_TIME;
        if (pollenSeen != pollenHeld) {
            pollenHeld = pollenSeen;
            adjustableIntakeUp = pollenSeen;
            adjustableIntakeTimer.reset();
        }
        // Camera aim, only on a new frame so one frame isn't applied twice. Turret angle is taken at the frame's capture time
        // because the camera turns with the turret.
        // Whichever tracked tag is seen is used (index 0 = near goal, 1 = far goal), whatever the field half (user 2026-12-06).
        // Both seen = ambiguous: odo aims right away. The far goal is the near one reflected across y = 72 (2026-12-10), so
        // its tag looks like the near tag seen left-right flipped: use the near tag's columns with camX and tx negated.
        boolean newFrame = camera.update(alliance == AimTable.Alliance.RED, otherGoal ? 1 : 0);
        boolean see0 = camera.trackedFresh(0), see1 = camera.trackedFresh(1);
        if (see0 && see1) camAim = null;
        int tag = see1 && !see0 ? 1 : 0;
        if (newFrame) {
            frameIntervalMs = frameTimer.milliseconds();
            frameTimer.reset();
        }
        if (newFrame) noRows = false;
        if (newFrame && see0 != see1) {
            double flip = tag == 1 ? -1 : 1; // far goal's tag = near tag mirrored left-right
            AimTable.TagAim tagAim = table.lookupTag(0, flip * camera.getCamX(tag), camera.getCamZ(tag));
            if (tagAim != null) tagAim = new AimTable.TagAim(flip * tagAim.tagTx, tagAim.hoodDeg, tagAim.velocity);
            if (tagAim != null) {
                camAim = tagAim;
                camTag = tag;
                camTurretDeg = turret.getDegreesAgo(camera.getLatencyMs())
                        - TX_SIGN * TX_GAIN * (camera.getTrackedTx(tag) - tagAim.tagTx);
                tagTimer.reset();
            } else noRows = true;
        }
        boolean useCamera = CAMERA_AIM && camAim != null && tagTimer.seconds() < LOST_GRACE_S;
        // Aim: camera when it sees the tag, else the odo table; in override GP2 moves hood and turret by hand, starting from there
        AimTable.Aim aim = otherGoal ? table.lookupOther(pose, alliance) : table.lookup(pose, alliance);
        if (gamepad2.bWasPressed()) override = !override;
        // read every loop so presses outside override aren't replayed later
        boolean hoodDown = gamepad2.leftBumperWasPressed(), hoodUp = gamepad2.rightBumperWasPressed();
        if (override) {
            if (hoodDown) hoodDeg -= OVERRIDE_HOOD_STEP_DEG;
            if (hoodUp) hoodDeg += OVERRIDE_HOOD_STEP_DEG;
            turretDeg -= gamepad2.right_stick_x * OVERRIDE_TURRET_RATE * dt; // stick right = turret right (- deg)
        } else if (useCamera) {
            hoodDeg = camAim.hoodDeg;
            turretDeg = camTurretDeg;
        } else {
            hoodDeg = aim == null ? HOOD_START_DEG : aim.hoodDeg;
            turretDeg = aim == null ? 0 : aim.turretDeg;
        }
        hoodDeg = Range.clip(hoodDeg, AimTable.HOOD_MIN_DEG, AimTable.HOOD_MAX_DEG);
        hood.setPosition(AimTable.hoodServo(hoodDeg));
        turret.setTargetDegrees(turretDeg); // clipped to the soft limits
        turretDeg = turret.getTargetDegrees(); // so the stick can't wind the target past a limit
        shooter.setVelocity(useCamera ? camAim.velocity : aim == null ? SHOOTER_VELOCITY : aim.velocity);

        // if (gamepad1.yWasPressed()) {
            // flowerRight.toggle();
            // flowerLeft.toggle();
        // }

        shooter.update();
        turret.update();
        intake.update();
        flowerIntake.update();
        // Idles slowly backwards only while the shooter is on; fully stopped otherwise
        transfer.setOffPower(shooter.isOn() ? -0.25 : 0);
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
        // flowerRight.update();
        // flowerLeft.update();

        double shooterError = shooter.getVelocity() - shooter.getActualVelocity();
        if (shooter.isOn() && spinUpTime < 0 && Math.abs(shooterError) < SPIN_UP_TOLERANCE) {
            spinUpTime = spinUpTimer.seconds();
        }

        telemetry.addData("Left Stick", "drive / strafe");
        telemetry.addData("Right Stick X", "turn (" + TURN_SCALE + ")");
        telemetry.addData("R2 (hold) - slow mode", slowMode);
        telemetry.addData("Cross - shooter", shooter.isOn());
        telemetry.addData("Circle - intake", intake.isOn());
        telemetry.addData("Square - transfer", transfer.isOn());
        telemetry.addData("GP2 B - aim override", override ? "ON (GP2 L1/R1 hood 5 deg, right stick X turret)" : "off (table)");
        telemetry.addData("Goal (follows field half)", alliance + (otherGoal ? " mirrored goal (y > 72)" : " recorded goal (y < 72)"));
        telemetry.addData("Pose", String.format("x %.1f  y %.1f  h %.1f", pose.x(), pose.y(), Math.toDegrees(pose.heading())));
        telemetry.addData("Aim table", aim == null ? "EMPTY, using defaults" : table.rows().size() + " rows");
        int[] tagIds = alliance == AimTable.Alliance.RED ? HiveTagCamera.TRACKED_TAGS_RED : HiveTagCamera.TRACKED_TAGS_BLUE;
        // Why it isn't on the camera, checked in the order the code decides
        String source;
        if (override) source = "OVERRIDE";
        else if (useCamera) source = String.format("CAMERA (tag %d, expected tx %.2f)", tagIds[camTag], camAim.tagTx);
        else if (!CAMERA_AIM) source = "ODO: CAMERA_AIM off";
        else if (camera.getFrameAgeMs() >= HiveTagCamera.MAX_FRAME_AGE_MS)
            source = String.format("ODO: frame age %d ms (max %.0f)", camera.getFrameAgeMs(), HiveTagCamera.MAX_FRAME_AGE_MS);
        else if (see0 && see1) source = "ODO: both tags seen";
        else if ((see0 || see1) && noRows) source = "ODO: tag " + tagIds[tag] + " seen, no table rows for it";
        else if (see0 || see1)
            source = String.format("ODO: tag %d seen, but no new frame for %.0f ms (grace %.0f)", tagIds[tag],
                    frameTimer.milliseconds(), LOST_GRACE_S * 1000);
        else source = "ODO: no tag seen (or no 3D pose)";
        telemetry.addData("Aim source", source);
        telemetry.addData("Limelight frame interval", "%.0f ms (grace %.0f)", frameIntervalMs, LOST_GRACE_S * 1000);
        for (int i = 0; i < AimTable.TAGS; i++) {
            telemetry.addData("Tag " + tagIds[i], !camera.trackedFresh(i) ? "not seen"
                    : String.format("tx %.2f  x %.1f  y(height) %.1f  z %.1f in", camera.getTrackedTx(i),
                    camera.getCamX(i), camera.getCamY(i), camera.getCamZ(i)));
        }
        telemetry.addData("Limelight latency", "%.0f ms", camera.getLatencyMs());
        telemetry.addData("Hood", "%.1f deg (servo %.3f)", hoodDeg, AimTable.hoodServo(hoodDeg));
        telemetry.addData("Turret target / actual", "%.1f / %.1f deg%s", turret.getTargetDegrees(), turret.getDegrees(),
                turret.wasClipped() ? "  AT SOFT LIMIT" : "");
        if (turret.isCutOff()) telemetry.addLine("TURRET CUT OFF: passed " + Turret.CUTOFF_DEG + " deg. Restart the OpMode.");
        telemetry.addData("GP2 Triangle - flower intake", flowerIntake.isOn() ? "DOWN" : "UP");
        telemetry.addData("GP1 Triangle - adjustable intake", adjustableIntakeUp ? "UP" : adjustableIntakeLimp ? "DOWN (limp)" : "DOWN");
        telemetry.addData("Pollen sensor", (pollenNow ? "SEEN" : "clear") + (pollenHeld ? " (lifted)" : ""));
        telemetry.addData("Shooter target velocity", shooter.getVelocity());
        telemetry.addData("Shooter actual velocity", "%.1f", shooter.getActualVelocity());
        telemetry.addData("Shooter error", "%.1f", shooterError);
        telemetry.addData("Shooter spin-up time", !shooter.isOn() ? "off"
                : spinUpTime < 0 ? String.format("spinning up... %.2f s", spinUpTimer.seconds())
                : String.format("%.2f s", spinUpTime));
        telemetry.update();
    }
}
