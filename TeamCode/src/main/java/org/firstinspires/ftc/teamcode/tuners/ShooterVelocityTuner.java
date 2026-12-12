package org.firstinspires.ftc.teamcode.tuners;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.sensors.TurretEncoder;
import org.firstinspires.ftc.teamcode.subsytems.AimTable;
import org.firstinspires.ftc.teamcode.subsytems.Intake;
import org.firstinspires.ftc.teamcode.subsytems.MecanumDrive;
import org.firstinspires.ftc.teamcode.subsytems.MotorToggle;
import org.firstinspires.ftc.teamcode.subsytems.Shooter;

/**
 * GP1: dpad up/down = shooter velocity +/- step, Y (Triangle) = cycle step size.
 * A = shooter, B = intake, X = transfer (1 s, shooter on), same as Teleop.
 * L1/R1 = hood -/+ hood step, dpad left = cycle hood step (1/5/10 deg).
 * GP2 direction check: hold a button to run that motor forward at TEST_POWER, using the directions the code sets.
 * L1 = front left, R1 = front right, L2 = back left, R2 = back right, A = shooter, B = intake, X = transfer.
 */
@TeleOp(name = "Shooter Velocity Tuner", group = "Tuning")
public class ShooterVelocityTuner extends OpMode {
    TurretEncoder turretEncoder;
    private static final double SHOOTER_VELOCITY = 1760; // same as Teleop
    private static final double[] STEPS = {100, 50, 10};
    private static final double TEST_POWER = 0.6;
    // Order must match the held[] array in loop()
    private static final String[] MOTORS = {"flwheel", "frwheel", "blwheel", "brwheel", "shooter", "intake", "transfer"};
    private static final int DRIVE_MOTORS = 4; // first 4 are the drivetrain

    private Shooter shooter;
    private Intake intake;
    private MotorToggle transfer;
    private final ElapsedTime transferTimer = new ElapsedTime();
    private final DcMotor[] motors = new DcMotor[MOTORS.length];
    private int stepIndex;
    private Servo hood;
    private double hoodDeg = AimTable.HOOD_MIN_DEG;
    private int hoodStepIndex;

    @Override
    public void init() {
        shooter = new Shooter(hardwareMap, SHOOTER_VELOCITY, 0);
        intake = new Intake(hardwareMap);
        transfer = new MotorToggle(hardwareMap, "transfer", true, 1.0);
        new MecanumDrive(hardwareMap); // only to apply the drive motor directions
        turretEncoder = new TurretEncoder(hardwareMap);
        hood = hardwareMap.get(Servo.class, "hood");
        // Fetched after the subsystems so their directions are already set
        for (int i = 0; i < MOTORS.length; i++) motors[i] = hardwareMap.get(DcMotor.class, MOTORS[i]);

    }

    @Override
    public void start() {
        turretEncoder.zero();
    }

    @Override
    public void loop() {
        if (gamepad1.yWasPressed()) stepIndex = (stepIndex + 1) % STEPS.length;
        if (gamepad1.dpadUpWasPressed()) shooter.setVelocity(shooter.getVelocity() + STEPS[stepIndex]);
        if (gamepad1.dpadDownWasPressed()) shooter.setVelocity(shooter.getVelocity() - STEPS[stepIndex]);

        if (gamepad1.dpadLeftWasPressed()) hoodStepIndex = (hoodStepIndex + 1) % AimTable.HOOD_STEPS_DEG.length;
        if (gamepad1.leftBumperWasPressed()) hoodDeg -= AimTable.HOOD_STEPS_DEG[hoodStepIndex];
        if (gamepad1.rightBumperWasPressed()) hoodDeg += AimTable.HOOD_STEPS_DEG[hoodStepIndex];
        hoodDeg = Range.clip(hoodDeg, AimTable.HOOD_MIN_DEG, AimTable.HOOD_MAX_DEG);
        hood.setPosition(AimTable.hoodServo(hoodDeg));

        if (gamepad1.aWasPressed()) shooter.toggle();
        if (gamepad1.bWasPressed()) intake.toggle();
        if (gamepad1.xWasPressed() && shooter.isOn()) {
            transferTimer.reset();
            transfer.set(true);
        }
        if (transfer.isOn() && (transferTimer.seconds() >= 1 || !shooter.isOn())) transfer.set(false);

        shooter.update();
        intake.update();
        transfer.update();

        // GP2 overrides run after the subsystem updates so a held button wins
        boolean[] held = {gamepad2.left_bumper, gamepad2.right_bumper, gamepad2.left_trigger > 0.5,
                gamepad2.right_trigger > 0.5, gamepad2.a, gamepad2.b, gamepad2.x};
        for (int i = 0; i < MOTORS.length; i++) {
            // Drive motors have no other owner here, so they stop on release; the rest fall back to GP1 control
            if (held[i]) motors[i].setPower(TEST_POWER);
            else if (i < DRIVE_MOTORS) motors[i].setPower(0);
        }

        telemetry.addData("Triangle - step", STEPS[stepIndex]);
        telemetry.addData("Dpad up/down - target velocity", shooter.getVelocity());
        telemetry.addData("Shooter actual velocity", "%.1f", shooter.getActualVelocity());
        telemetry.addData("Dpad left - hood step", "%.0f deg", AimTable.HOOD_STEPS_DEG[hoodStepIndex]);
        telemetry.addData("L1/R1 - hood", "%.0f deg (servo %.2f)", hoodDeg, AimTable.hoodServo(hoodDeg));
        telemetry.addData("Cross - shooter", shooter.isOn());
        telemetry.addData("Circle - intake", intake.isOn());
        telemetry.addData("Square - transfer (1 s, shooter on)", transfer.isOn());
        telemetry.addLine("GP2 hold: L1 FL | R1 FR | L2 BL | R2 BR | A shooter | B intake | X transfer");
        for (int i = 0; i < MOTORS.length; i++) if (held[i]) telemetry.addData("Running forward", MOTORS[i]);
        telemetry.addData("Turret encoder ticks", turretEncoder.getTicks());
        telemetry.addData("Turret encoder degrees", "%.1f", turretEncoder.getEncoderDegrees());
        telemetry.addData("Turret degrees", "%.1f", turretEncoder.getTurretDegrees());
        telemetry.update();
    }
}
