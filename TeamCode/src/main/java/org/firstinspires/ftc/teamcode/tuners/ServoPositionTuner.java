package org.firstinspires.ftc.teamcode.tuners;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "ServoPositionTuner", group = "Tuning")
public class ServoPositionTuner extends OpMode {
    private static final double[] STEPS = {0.1, 0.05, 0.005};
    private static final String[] NAMES = {"adjustableintake", "flowerintake1", "flowerintake2", "hood"};
    private int stepIndex;
    private int selected;

    private final Servo[] servos = new Servo[NAMES.length];
    private final double[] positions = new double[NAMES.length];
    private final boolean[] moved = new boolean[NAMES.length]; // a servo isn't powered until you move it, so nothing jumps on start

    @Override
    public void init() {
        for (int i = 0; i < NAMES.length; i++) {
            servos[i] = hardwareMap.get(Servo.class, NAMES[i]);
            positions[i] = 0.5;
        }
    }

    @Override
    public void loop() {
        if (gamepad1.rightBumperWasPressed()) selected = (selected + 1) % NAMES.length;
        if (gamepad1.leftBumperWasPressed()) selected = (selected + NAMES.length - 1) % NAMES.length;
        if (gamepad1.bWasPressed()) stepIndex = (stepIndex + 1) % STEPS.length;

        double delta = (gamepad1.dpadUpWasPressed() ? STEPS[stepIndex] : 0) - (gamepad1.dpadDownWasPressed() ? STEPS[stepIndex] : 0);
        if (delta != 0) {
            positions[selected] = Range.clip(positions[selected] + delta, 0, 1);
            moved[selected] = true;
        }
        // only the selected servo gets commanded, and only once you've moved it
        if (moved[selected]) servos[selected].setPosition(positions[selected]);

        telemetry.addData("Selected (bumpers)", NAMES[selected]);
        telemetry.addData("Step (B)", STEPS[stepIndex]);
        telemetry.addLine("------------------------");
        for (int i = 0; i < NAMES.length; i++) {
            telemetry.addData((i == selected ? "> " : "  ") + NAMES[i], moved[i] ? String.format("%.3f", positions[i]) : "not moved yet");
        }
    }
}
