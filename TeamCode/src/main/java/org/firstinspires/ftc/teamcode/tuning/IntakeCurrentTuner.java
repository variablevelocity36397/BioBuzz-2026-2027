package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * A = toggle intake. Always shows intake current. B = reset peak.
 * Dpad left = arm auto reject with threshold = recorded peak (press again = disarm). Once armed, if current stays
 * above the threshold, reverses for the reverse time then runs forward again.
 * Bumpers = threshold -/+ 0.25 A, dpad up/down = reverse time +/- 0.05 s.
 */
@TeleOp(name = "Intake Current Tuner", group = "Tuning")
public class IntakeCurrentTuner extends OpMode {
    // GUESS: amps that count as stalled; too low = reverses during normal intaking, too high = never catches a stall
    // and the motor sits stalled (heats up). Read "peak" while a nectar jams it, then set this between normal and jammed.
    // Overwritten by the recorded peak when dpad left arms auto reject.
    private double stallAmps = 6.0;
    // GUESS: s current must stay above the threshold; too short = the startup spike triggers a reverse, too long = stalls longer
    private static final double STALL_TIME = 0.15;
    private double reverseTime = 0.2;

    private DcMotorEx intake;
    private boolean on, reversing, autoReject;
    private double peak;
    private final ElapsedTime overTimer = new ElapsedTime(), reverseTimer = new ElapsedTime();

    @Override
    public void init() {
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        // The turret encoder is on this port: plain power only, never reset it
        intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    @Override
    public void loop() {
        double amps = intake.getCurrent(CurrentUnit.AMPS);
        peak = Math.max(peak, amps);

        if (gamepad1.aWasPressed()) { on = !on; reversing = false; }
        if (gamepad1.bWasPressed()) peak = 0;
        // Only arm off a real reading: a ~0 A peak would reject constantly
        if (gamepad1.dpadLeftWasPressed()) {
            if (autoReject) autoReject = reversing = false;
            else if (peak >= 0.25) { stallAmps = peak; autoReject = true; }
        }
        if (gamepad1.rightBumperWasPressed()) stallAmps += 0.25;
        if (gamepad1.leftBumperWasPressed()) stallAmps = Math.max(0.25, stallAmps - 0.25);
        if (gamepad1.dpadUpWasPressed()) reverseTime += 0.05;
        if (gamepad1.dpadDownWasPressed()) reverseTime = Math.max(0.05, reverseTime - 0.05);

        if (reversing && reverseTimer.seconds() >= reverseTime) { reversing = false; overTimer.reset(); }
        if (!on || !autoReject || reversing || amps < stallAmps) {
            if (!reversing) overTimer.reset();
        } else if (overTimer.seconds() >= STALL_TIME) {
            reversing = true;
            reverseTimer.reset();
        }

        intake.setPower(!on ? 0 : reversing ? -1 : 1);

        telemetry.addData("Intake", !on ? "OFF" : reversing ? "REVERSING (stall)" : "ON");
        telemetry.addData("Current (A)", "%.2f", amps);
        telemetry.addData("Peak (A)", "%.2f", peak);
        telemetry.addData("Auto reject", autoReject ? "ARMED" : "off (dpad left to arm at peak)");
        telemetry.addData("Stall threshold (A)", "%.2f", stallAmps);
        telemetry.addData("Reverse time (s)", "%.2f", reverseTime);
    }
}
