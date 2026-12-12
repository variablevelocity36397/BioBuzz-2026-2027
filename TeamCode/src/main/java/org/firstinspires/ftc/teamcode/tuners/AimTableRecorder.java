package org.firstinspires.ftc.teamcode.tuners;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.sensors.TurretEncoder;
import org.firstinspires.ftc.teamcode.subsytems.AimTable;
import org.firstinspires.ftc.teamcode.subsytems.Intake;
import org.firstinspires.ftc.teamcode.subsytems.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsytems.MotorToggle;
import org.firstinspires.ftc.teamcode.subsytems.Shooter;
import org.firstinspires.ftc.teamcode.subsytems.Turret;
import org.firstinspires.ftc.teamcode.vision.HiveTagCamera;

import java.io.IOException;
import java.util.Locale;

/**
 * Records aim table rows. Init: turret must face front; dpad left/right = alliance (robot starts in that garden).
 * Turret is aimed BY HAND (motor never powered, left floating); its angle is read from the Through Bore encoder.
 * GP1 same as Teleop: sticks drive, R2 slow, A shooter, B intake, X transfer (1 s, shooter on).
 * GP2: L1/R1 hood -/+ hood step, X hood step (1/5/10 deg), dpad up/down velocity +/- step, Y velocity step size,
 * A save row, B delete last row. A save also stores the Limelight's view of the tracked tag (tag-space camera
 * position + tx) when it's seen; otherwise the row is odo-only.
 */
@TeleOp(name = "Aim Table Recorder", group = "Tuning")
public class AimTableRecorder extends OpMode {
    private static final double SLOW_SPEED = 0.45;
    private static final double TURN_SCALE = 0.85;
    private static final double START_VELOCITY = 1970; // same as Teleop
    private static final double[] VELOCITY_STEPS = {100, 20, 5};

    private PinpointLocalizer localizer;
    private MecanumDrive drive;
    private Shooter shooter;
    private Intake intake;
    private MotorToggle transfer;
    private TurretEncoder turretEncoder;
    private Servo hood;
    private AimTable table;
    private HiveTagCamera camera;
    private final ElapsedTime transferTimer = new ElapsedTime();

    private AimTable.Alliance alliance = AimTable.Alliance.RED;
    private double hoodDeg = AimTable.HOOD_MIN_DEG;
    private int stepIndex;
    private int hoodStepIndex;
    private String status = "";

    @Override
    public void init() {
        localizer = new PinpointLocalizer(hardwareMap, Constants.localizerConfig);
        drive = new MecanumDrive(hardwareMap);
        shooter = new Shooter(hardwareMap, START_VELOCITY, 0);
        intake = new Intake(hardwareMap);
        transfer = new MotorToggle(hardwareMap, "transfer", true, 1.0);
        // Hand-aimed: never powered; FLOAT so it turns freely by hand
        hardwareMap.get(DcMotor.class, "turretEncoder").setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        turretEncoder = new TurretEncoder(hardwareMap); // zeroes here: turret must face front
        hood = hardwareMap.get(Servo.class, "hood");
        table = new AimTable();
        camera = new HiveTagCamera(hardwareMap);
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpadLeftWasPressed() || gamepad2.dpadLeftWasPressed()) alliance = AimTable.Alliance.BLUE;
        if (gamepad1.dpadRightWasPressed() || gamepad2.dpadRightWasPressed()) alliance = AimTable.Alliance.RED;
        telemetry.addLine("Turret must face FRONT now (zeroed at init). Robot on the garden start pose.");
        telemetry.addData("Alliance (dpad left = blue, right = red)", alliance);
        telemetry.addData("Start pose (garden)", alliance.start);
        telemetry.addData("Aim table rows (backup; new shots also go to " + AimTable.FILE.getName() + ")", table.rows().size());
        telemetry.update();
    }

    @Override
    public void start() {
        localizer.setPose(alliance.start);
    }

    @Override
    public void loop() {
        localizer.update();
        Pose pose = localizer.state().pose();
        camera.update(alliance == AimTable.Alliance.RED, 0);
        int[] tagIds = alliance == AimTable.Alliance.RED ? HiveTagCamera.TRACKED_TAGS_RED : HiveTagCamera.TRACKED_TAGS_BLUE;
        boolean anyTagSeen = false;
        double[] camX = new double[AimTable.TAGS], camZ = new double[AimTable.TAGS], tagTx = new double[AimTable.TAGS];
        for (int i = 0; i < AimTable.TAGS; i++) {
            boolean seen = camera.trackedFresh(i);
            anyTagSeen |= seen;
            camX[i] = seen ? camera.getCamX(i) : Double.NaN; // NaN = not seen, row is odo-only for this tag
            camZ[i] = seen ? camera.getCamZ(i) : Double.NaN;
            tagTx[i] = seen ? camera.getTrackedTx(i) : Double.NaN;
        }

        boolean slowMode = gamepad1.right_trigger > 0.2;
        drive.drive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x * TURN_SCALE,
                slowMode ? SLOW_SPEED : 1.0);
        if (gamepad1.aWasPressed()) shooter.toggle();
        if (gamepad1.bWasPressed()) intake.toggle();
        if (gamepad1.xWasPressed() && shooter.isOn()) {
            transferTimer.reset();
            transfer.set(true);
        }
        if (transfer.isOn() && (transferTimer.seconds() >= 1 || !shooter.isOn())) transfer.set(false);

        double turretDeg = turretEncoder.getTurretDegrees();
        boolean pastLimit = turretDeg < Turret.MIN_DEG || turretDeg > Turret.MAX_DEG;
        if (gamepad2.yWasPressed()) stepIndex = (stepIndex + 1) % VELOCITY_STEPS.length;
        if (gamepad2.xWasPressed()) hoodStepIndex = (hoodStepIndex + 1) % AimTable.HOOD_STEPS_DEG.length;
        if (gamepad2.leftBumperWasPressed()) hoodDeg -= AimTable.HOOD_STEPS_DEG[hoodStepIndex];
        if (gamepad2.rightBumperWasPressed()) hoodDeg += AimTable.HOOD_STEPS_DEG[hoodStepIndex];
        hoodDeg = Range.clip(hoodDeg, AimTable.HOOD_MIN_DEG, AimTable.HOOD_MAX_DEG);
        if (gamepad2.dpadUpWasPressed()) shooter.setVelocity(shooter.getVelocity() + VELOCITY_STEPS[stepIndex]);
        if (gamepad2.dpadDownWasPressed()) shooter.setVelocity(shooter.getVelocity() - VELOCITY_STEPS[stepIndex]);

        try {
            if (gamepad2.aWasPressed()) {
                // a shot past the wiring limit can't be reproduced by the motor turret, so it isn't saved
                status = pastLimit ? "NOT saved: turret past limit"
                        : (anyTagSeen ? "saved " : "saved ODO ONLY (no tag seen) ") + table.record(pose, alliance, turretDeg,
                        hoodDeg, shooter.getVelocity(), camX, camZ, tagTx);
            }
            if (gamepad2.bWasPressed()) {
                table.removeLast();
                status = "deleted last row";
            }
        } catch (IOException e) {
            status = "FILE ERROR, not saved: " + e.getMessage();
        }

        hood.setPosition(AimTable.hoodServo(hoodDeg));
        shooter.update();
        intake.update();
        transfer.update();

        AimTable.Aim aim = table.lookup(pose, alliance);
        telemetry.addData("Alliance", alliance);
        telemetry.addData("Pose", String.format(Locale.US, "x %.1f  y %.1f  h %.1f",
                pose.x(), pose.y(), Math.toDegrees(pose.heading())));
        telemetry.addLine("--- GP1: sticks drive, R2 slow" + (slowMode ? " (SLOW ON)" : ""));
        telemetry.addData("GP1 A - shooter", shooter.isOn() ? "ON" : "off");
        telemetry.addData("GP1 B - intake", intake.isOn() ? "ON" : "off");
        telemetry.addData("GP1 X - feed 1 s (shooter must be on)", transfer.isOn() ? "FEEDING" : "idle");
        telemetry.addLine("--- GP2: aim");
        telemetry.addData("Turret (BY HAND, + = left)", "%.2f deg%s", turretDeg,
                pastLimit ? "  PAST LIMIT: TURN BACK, wiring!" : "");
        telemetry.addData("Turret encoder raw ticks", turretEncoder.getTicks()); // 8192 per encoder turn; stuck = encoder not spinning
        telemetry.addData("GP2 X - hood step", "%d/%d: %.0f deg",
                hoodStepIndex + 1, AimTable.HOOD_STEPS_DEG.length, AimTable.HOOD_STEPS_DEG[hoodStepIndex]);
        telemetry.addData("GP2 L1/R1 - hood", "%.0f deg (servo %.2f)", hoodDeg, AimTable.hoodServo(hoodDeg));
        telemetry.addData("GP2 Y - velocity step", "%d/%d: %.0f", stepIndex + 1, VELOCITY_STEPS.length, VELOCITY_STEPS[stepIndex]);
        telemetry.addData("GP2 dpad U/D - velocity target", shooter.getVelocity());
        telemetry.addData("Shooter actual velocity", "%.1f", shooter.getActualVelocity());
        telemetry.addData("GP2 A save / B delete last", "%d rows", table.rows().size());
        telemetry.addData("Last", status);
        for (int i = 0; i < AimTable.TAGS; i++) {
            telemetry.addData("Tag " + tagIds[i], !camera.trackedFresh(i) ? "not seen (needs Full 3D in the pipeline)"
                    : String.format(Locale.US, "tx %.2f  x %.1f  y(height) %.1f  z %.1f in", camera.getTrackedTx(i),
                    camera.getCamX(i), camera.getCamY(i), camera.getCamZ(i)));
        }
        telemetry.addData("Limelight latency", "%.0f ms", camera.getLatencyMs());
        telemetry.addData("Lookup here", aim == null ? "table empty"
                : String.format(Locale.US, "turret %.1f  hood %.1f  velocity %.0f", aim.turretDeg, aim.hoodDeg, aim.velocity));
        telemetry.update();
    }
}
