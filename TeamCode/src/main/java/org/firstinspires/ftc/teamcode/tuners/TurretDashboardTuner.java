package org.firstinspires.ftc.teamcode.tuners;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.sensors.TurretEncoder;
import org.firstinspires.ftc.teamcode.subsytems.Turret;

/**
 * Tunes Turret's KP/KD/KS/MAX_POWER with step responses, graphed on FTC Dashboard. Same control math as Turret.power().
 * NO soft limits and NO cutoff: ONLY run with the turret wiring removed so it can spin freely. Turret faces front at init (= 0).
 * Gains are set with the gamepad, not @Config: Pedro's tuning lib loads TeamCode through Sloth, so Dashboard config
 * edits never reach this class. Dashboard gamepad input does work.
 * GP1: Y step target 0 <-> step size, X select value, B step size, dpad U/D selected value +/-, LB enable/disable,
 * RB kS test (ramps power until the turret moves).
 */
@TeleOp(group = "Tuning", name = "TurretDashboardTuner")
public class TurretDashboardTuner extends OpMode {
    static final String[] NAMES = {"kP", "kD", "kS", "max power", "step (deg)"};
    // Start from Turret's values; the step starts small
    final double[] values = {Turret.KP, Turret.KD, Turret.KS, Turret.MAX_POWER, 30};
    static final double[] STEP_SIZES = {10, 1, 0.1, 0.01, 0.001, 0.0001};
    int selected = 0;
    int stepIndex = 3;

    static final double SETTLE_TIME = 0.3; // s inside tolerance to count as settled

    // kS test: ramp power from 0 until the turret turns; that power is kS
    static final double KS_RAMP_PER_SEC = 0.05;
    static final double KS_MAX_POWER = 0.4;   // abort here so a dead encoder can't run it up
    static final double KS_MOVING_DEG = 0.5;  // movement that counts as "started turning"

    DcMotor motor;
    TurretEncoder encoder;
    final ElapsedTime loopTimer = new ElapsedTime();
    final ElapsedTime stepTimer = new ElapsedTime();
    final ElapsedTime settleTimer = new ElapsedTime();
    final ElapsedTime ksTimer = new ElapsedTime();
    boolean enabled = true;
    boolean stepped = false; // false = target 0, true = target step
    double lastDeg;

    // Step response stats (for the last step)
    double stepStart, stepTarget;
    double riseTime = -1, settleTime = -1, overshoot = 0;
    boolean inTolerance = false;

    boolean ksRunning = false;
    double ksStartDeg, ksPower;
    String ksResult = "press RB to measure";

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        motor = hardwareMap.get(DcMotor.class, "turretEncoder"); // same motor setup as Turret
        motor.setDirection(Turret.REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        encoder = new TurretEncoder(hardwareMap);
        telemetry.addLine("WIRING MUST BE REMOVED: no limits in this tuner. Turret faces front = 0.");
    }

    @Override
    public void start() {
        encoder.zero();
        loopTimer.reset();
    }

    @Override
    public void loop() {
        double deg = encoder.getTurretDegrees();
        double dt = loopTimer.seconds();
        loopTimer.reset();
        double speed = dt > 0 ? (deg - lastDeg) / dt : 0;
        lastDeg = deg;

        if (gamepad1.xWasPressed()) selected = (selected + 1) % NAMES.length;
        if (gamepad1.bWasPressed()) stepIndex = (stepIndex + 1) % STEP_SIZES.length;
        if (gamepad1.dpadUpWasPressed()) values[selected] += STEP_SIZES[stepIndex];
        if (gamepad1.dpadDownWasPressed()) values[selected] = Math.max(0, values[selected] - STEP_SIZES[stepIndex]);
        if (gamepad1.leftBumperWasPressed()) enabled = !enabled;
        if (gamepad1.yWasPressed()) {
            stepped = !stepped;
            stepStart = deg;
            stepTarget = stepped ? values[4] : 0;
            riseTime = -1;
            settleTime = -1;
            overshoot = 0;
            inTolerance = false;
            stepTimer.reset();
        }
        if (gamepad1.rightBumperWasPressed()) {
            ksRunning = !ksRunning;
            if (ksRunning) {
                ksStartDeg = deg;
                ksTimer.reset();
            } else {
                ksResult = "cancelled";
            }
        }

        double target = stepped ? values[4] : 0;
        double error = target - deg;
        double power;
        if (ksRunning) {
            ksPower = KS_RAMP_PER_SEC * ksTimer.seconds();
            if (Math.abs(deg - ksStartDeg) > KS_MOVING_DEG) {
                ksResult = String.format("%.4f power", ksPower);
                ksRunning = false;
            } else if (ksPower > KS_MAX_POWER) {
                ksResult = "no movement by max power, check encoder/motor";
                ksRunning = false;
            }
            power = ksRunning ? ksPower : 0;
        } else {
            power = enabled ? Turret.power(error, speed, values[0], values[1], values[2], values[3]) : 0;
        }
        motor.setPower(power);

        // Step stats: rise = first reach of target, overshoot = furthest past it, settled = in tolerance for SETTLE_TIME
        double travel = stepTarget - stepStart;
        if (travel != 0) {
            double past = (deg - stepTarget) * Math.signum(travel);
            if (riseTime < 0 && past >= 0) riseTime = stepTimer.seconds();
            overshoot = Math.max(overshoot, past);
            boolean inside = Math.abs(stepTarget - deg) <= Turret.TOLERANCE_DEG;
            if (inside && !inTolerance) settleTimer.reset();
            inTolerance = inside;
            if (!inside) settleTime = -1;
            else if (settleTime < 0 && settleTimer.seconds() >= SETTLE_TIME) settleTime = stepTimer.seconds() - SETTLE_TIME;
        }

        telemetry.addData("Target (deg)", target);
        telemetry.addData("Turret (deg)", deg);
        telemetry.addData("Error (deg)", error);
        telemetry.addData("Speed (deg/s)", speed);
        telemetry.addData("Power", power);
        telemetry.addData("Loop (ms)", dt * 1000);
        telemetry.addLine("------------------------");
        telemetry.addData("Rise time (s)", riseTime < 0 ? "-" : String.format("%.3f", riseTime));
        telemetry.addData("Overshoot (deg)", "%.2f", overshoot);
        telemetry.addData("Settle time (s)", settleTime < 0 ? "-" : String.format("%.3f", settleTime));
        telemetry.addLine("------------------------");
        for (int i = 0; i < NAMES.length; i++)
            telemetry.addData((i == selected ? "> " : "  ") + NAMES[i], "%.4f", values[i]);
        telemetry.addData("Step size (B)", "%.4f", STEP_SIZES[stepIndex]);
        telemetry.addData("Enabled (LB)", enabled);
        telemetry.addData("kS (RB)", ksRunning ? String.format("ramping... %.4f", ksPower) : ksResult);
    }
}
