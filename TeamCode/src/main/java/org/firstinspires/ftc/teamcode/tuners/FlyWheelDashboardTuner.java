package org.firstinspires.ftc.teamcode.tuners;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.sensors.TurretEncoder;
import org.firstinspires.ftc.teamcode.subsytems.Intake;

/**
 * FlyWheelTuner plus FTC Dashboard telemetry/graphs and per-shot recovery stats for rapid shooting.
 * P/F are set with the dpad, not @Config: Pedro's tuning lib loads TeamCode through Sloth, so
 * Dashboard config edits never reach this class. Dashboard gamepad input does work.
 */
@TeleOp(group = "Tuning", name = "FlywheelDashboardTuner")
public class FlyWheelDashboardTuner extends OpMode {
    static final double LOW_VELOCITY = 300;
    double highVelocity = 1970; // gamepad2 dpad L/R +/- HIGH_VELOCITY_STEP, to tune Shooter.PIDF_TABLE rows
    static final double HIGH_VELOCITY_STEP = 50;
    static final double SPIN_UP_TOLERANCE = 12.5; // same as Teleop
    static final double SHOT_DIP_THRESHOLD = 60; // velocity reads in 20 tick/s steps, so smaller dips are noise
    double P = 0;
    double F = 0;
    double[] stepSizes = {10.0, 1.0, 0.1, 0.001, 0.0001};
    int stepIndex = 1;

    TurretEncoder turretEncoder;
    public DcMotorEx shooter;
    Intake intake;
    DcMotor transfer;
    boolean transferOn = false;
    double transferPower = 0.7;
    static final double TRANSFER_MIN = 0.5; // old gearing: at 0.5 the last ball got stuck; retesting on new gearing
    boolean high = false;
    final ElapsedTime spinUpTimer = new ElapsedTime();
    double spinUpTime = -1; // -1 = still spinning up or not timing
    boolean timingSpinUp = false;
    double peakCurrent = 0; // spin-up is too fast to read live, so keep the highest

    // Shot recovery: a shot drops the wheel out of tolerance; time until it's back in tolerance
    final ElapsedTime recoveryTimer = new ElapsedTime();
    boolean recovering = false;
    double shotDip = 0;      // lowest velocity during the current/last shot
    double lastDip = -1;     // drop below target of the last finished shot
    double lastRecovery = -1;
    double worstRecovery = 0;
    int shots = 0;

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
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setDirection(DcMotorSimple.Direction.REVERSE);
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(P, 0, 0, F));

        intake = new Intake(hardwareMap);
        transfer = hardwareMap.get(DcMotor.class, "transfer");
        transfer.setDirection(DcMotorSimple.Direction.REVERSE); // same as Teleop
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
            high = !high;
            timingSpinUp = high;
            recovering = false;
            if (high) {
                spinUpTimer.reset();
                spinUpTime = -1;
                peakCurrent = 0;
            }
        }
        double curTargetVelocity = high ? highVelocity : LOW_VELOCITY;

        if (gamepad1.aWasPressed()) intake.toggle();
        if (gamepad1.xWasPressed()) transferOn = !transferOn;
        if (gamepad2.dpadUpWasPressed()) transferPower += 0.05;
        if (gamepad2.dpadDownWasPressed()) transferPower -= 0.05;
        if (gamepad2.dpadLeftWasPressed()) highVelocity -= HIGH_VELOCITY_STEP;
        if (gamepad2.dpadRightWasPressed()) highVelocity += HIGH_VELOCITY_STEP;
        transferPower = Range.clip(transferPower, TRANSFER_MIN, 1.0);
        intake.update();
        transfer.setPower(transferOn ? transferPower : 0);

        if (gamepad1.bWasPressed()) stepIndex = (stepIndex + 1) % stepSizes.length;
        if (gamepad1.dpadLeftWasPressed()) F -= stepSizes[stepIndex];
        if (gamepad1.dpadRightWasPressed()) F += stepSizes[stepIndex];
        if (gamepad1.dpadUpWasPressed()) P += stepSizes[stepIndex];
        if (gamepad1.dpadDownWasPressed()) P -= stepSizes[stepIndex];

        if (gamepad1.leftBumperWasPressed()) { // reset shot stats between tuning runs
            shots = 0;
            lastDip = -1;
            lastRecovery = -1;
            worstRecovery = 0;
        }

        if (gamepad1.rightBumperWasPressed()) {
            if (ksState == KsState.IDLE) {
                shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                ksState = KsState.COASTING;
                timingSpinUp = false;
                recovering = false;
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
            shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(P, 0, 0, F));
            shooter.setVelocity(curTargetVelocity);
        }

        double error = curTargetVelocity - curVelocity;
        double current = shooter.getCurrent(CurrentUnit.AMPS);
        if (timingSpinUp && spinUpTime < 0) peakCurrent = Math.max(peakCurrent, current);
        if (timingSpinUp && spinUpTime < 0 && Math.abs(error) < SPIN_UP_TOLERANCE) {
            spinUpTime = spinUpTimer.seconds();
        }

        // Only count shots once the wheel has reached high speed, so spin-up isn't a "shot"
        if (high && spinUpTime >= 0 && ksState == KsState.IDLE) {
            if (!recovering && error > SHOT_DIP_THRESHOLD) {
                recovering = true;
                recoveryTimer.reset();
                shotDip = curVelocity;
            } else if (recovering) {
                shotDip = Math.min(shotDip, curVelocity);
                if (error < SPIN_UP_TOLERANCE) {
                    recovering = false;
                    shots++;
                    lastDip = curTargetVelocity - shotDip;
                    lastRecovery = recoveryTimer.seconds();
                    worstRecovery = Math.max(worstRecovery, lastRecovery);
                }
            }
        }

        telemetry.addData("Target Velocity", curTargetVelocity);
        telemetry.addData("High velocity (gamepad2 Dpad L/R)", highVelocity);
        telemetry.addData("Current Velocity", curVelocity);
        telemetry.addData("Error", error);
        telemetry.addData("Spin-up time to high", !timingSpinUp ? "press Y for high"
                : spinUpTime < 0 ? String.format("spinning up... %.2f s", spinUpTimer.seconds())
                : String.format("%.2f s", spinUpTime));
        // Peak near the motor's stall current = maxed out, more P won't make it faster
        telemetry.addData("Motor Current (A)", current);
        telemetry.addData("Peak Current during spin-up (A)", peakCurrent);
        telemetry.addData("Intake (A)", intake.isOn());
        telemetry.addData("Transfer (X)", transferOn);
        telemetry.addData("Transfer power", "%.2f (gamepad2 Dpad U/D)", transferPower);
        telemetry.addLine("------------------------");
        telemetry.addData("Shots (LB resets)", shots);
        telemetry.addData("Recovering", recovering ? String.format("%.2f s", recoveryTimer.seconds()) : "no");
        telemetry.addData("Last shot dip (ticks/s)", lastDip < 0 ? "-" : String.format("%.1f", lastDip));
        telemetry.addData("Last recovery (s)", lastRecovery < 0 ? "-" : String.format("%.3f", lastRecovery));
        telemetry.addData("Worst recovery (s)", "%.3f", worstRecovery);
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
