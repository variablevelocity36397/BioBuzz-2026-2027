package org.firstinspires.ftc.teamcode.tuners;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.sensors.TurretEncoder;
import org.firstinspires.ftc.teamcode.subsytems.Intake;
import org.firstinspires.ftc.teamcode.subsytems.MotorToggle;

@TeleOp(group = "Tuning", name = "FlywheelTuner")
public class FlyWheelTuner extends OpMode {
    TurretEncoder turretEncoder;

    public DcMotorEx shooter;
    Intake intake;
    MotorToggle transfer;
    public double lowVelocity = 300;
    public double highvelocity = 1760;
    double curTargetVelocity = lowVelocity;
    double F = 0;
    double P = 0;
    double[] stepSizes = {10.0, 1.0, 0.1, 0.001, 0.0001};
    int stepIndex = 1;
    static final double SPIN_UP_TOLERANCE = 12.5; // same as Teleop
    final ElapsedTime spinUpTimer = new ElapsedTime();
    double spinUpTime = -1; // -1 = still spinning up or not timing
    boolean timingSpinUp = false;
    double peakCurrent = 0; // spin-up is too fast to read live, so keep the highest

    // kS test: ramp raw power from 0 until the wheel turns; that power is kS
    static final double KS_RAMP_PER_SEC = 0.05;
    static final double KS_MAX_POWER = 0.3; // abort here so a dead encoder can't run the wheel up
    static final double KS_MOVING_VELOCITY = 20; // ticks/s that counts as "started turning"
    enum KsState { IDLE, COASTING, RAMPING }
    KsState ksState = KsState.IDLE;
    final ElapsedTime ksTimer = new ElapsedTime();
    double ksPower = 0;
    String ksResult = "press RB to measure";


    @Override
    public void init() {
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);

        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);

        intake = new Intake(hardwareMap);
        transfer = new MotorToggle(hardwareMap, "transfer", true, 0.75); // same as Teleop
        turretEncoder = new TurretEncoder(hardwareMap);

        telemetry.addLine("Init Done");
    }

    @Override
    public void start() {
        turretEncoder.zero();
    }

    @Override
    public void loop() {
        if (gamepad1.yWasPressed()) {
            if (curTargetVelocity == lowVelocity) {
                curTargetVelocity = highvelocity;
                spinUpTimer.reset();
                spinUpTime = -1;
                timingSpinUp = true;
                peakCurrent = 0;
            } else {
                curTargetVelocity = lowVelocity;
                timingSpinUp = false;
            }
        }

        if (gamepad1.aWasPressed()) intake.toggle();
        if (gamepad1.xWasPressed()) transfer.toggle();
        intake.update();
        transfer.update();

        if (gamepad1.bWasPressed()) {
            stepIndex = (stepIndex + 1) % stepSizes.length;
        }

        if (gamepad1.dpadLeftWasPressed()) {
            F -= stepSizes[stepIndex];
        }
        if (gamepad1.dpadRightWasPressed()) {
            F += stepSizes[stepIndex];
        }

        if (gamepad1.dpadUpWasPressed()) {
            P += stepSizes[stepIndex];
        }
        if (gamepad1.dpadDownWasPressed()) {
            P -= stepSizes[stepIndex];
        }

        if (gamepad1.rightBumperWasPressed()) {
            if (ksState == KsState.IDLE) {
                shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                ksState = KsState.COASTING;
                timingSpinUp = false;
            } else {
                endKsTest("cancelled");
            }
        }

        double curVelocity = shooter.getVelocity();
        if (ksState == KsState.COASTING) {
            shooter.setPower(0); // wait for a full stop so we measure static, not rolling, friction
            if (Math.abs(curVelocity) < 1) {
                ksState = KsState.RAMPING;
                ksTimer.reset();
            }
        } else if (ksState == KsState.RAMPING) {
            ksPower = KS_RAMP_PER_SEC * ksTimer.seconds();
            if (Math.abs(curVelocity) > KS_MOVING_VELOCITY) {
                endKsTest(String.format("%.4f power", ksPower));
            } else if (ksPower > KS_MAX_POWER) {
                endKsTest("no movement by max power, check encoder");
            } else {
                shooter.setPower(ksPower);
            }
        } else {
            PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
            shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
            shooter.setVelocity(curTargetVelocity);
        }

        double error = curTargetVelocity - curVelocity;
        double current = shooter.getCurrent(CurrentUnit.AMPS);
        if (timingSpinUp && spinUpTime < 0) peakCurrent = Math.max(peakCurrent, current);
        if (timingSpinUp && spinUpTime < 0 && Math.abs(error) < SPIN_UP_TOLERANCE) {
            spinUpTime = spinUpTimer.seconds();
        }

        telemetry.addData("Target Velocity", curTargetVelocity);
        telemetry.addData("Current Velocity", "%.2f", curVelocity);
        telemetry.addData("Error", "%.2f", error);
        telemetry.addData("Spin-up time to high", !timingSpinUp ? "press Y for high"
                : spinUpTime < 0 ? String.format("spinning up... %.2f s", spinUpTimer.seconds())
                : String.format("%.2f s", spinUpTime));
        // Peak near the motor's stall current = maxed out, more P won't make it faster
        telemetry.addData("Motor Current (A)", "%.2f", current);
        telemetry.addData("Peak Current during spin-up (A)", "%.2f", peakCurrent);
        telemetry.addData("Intake (A)", intake.isOn());
        telemetry.addData("Transfer (X)", transfer.isOn());
        telemetry.addLine("------------------------");
        telemetry.addData("Tuning P", "%.4f (Dpad U/D)", P);
        telemetry.addData("Tuning F", "%.4f (Dpad L/R)", F);
        telemetry.addData("Step Size", "%.4f (B Button)", stepSizes[stepIndex]);
        telemetry.addData("kS (RB)", ksState == KsState.COASTING ? "waiting for wheel to stop..."
                : ksState == KsState.RAMPING ? String.format("ramping... %.4f", ksPower) : ksResult);
        telemetry.addData("Turret encoder ticks", turretEncoder.getTicks());
        telemetry.addData("Turret encoder degrees", "%.1f", turretEncoder.getEncoderDegrees());
        telemetry.addData("Turret degrees", "%.1f", turretEncoder.getTurretDegrees());
    }

    void endKsTest(String result) {
        shooter.setPower(0);
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        ksState = KsState.IDLE;
        ksResult = result;
    }
}
