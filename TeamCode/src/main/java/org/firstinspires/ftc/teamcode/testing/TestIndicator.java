package org.firstinspires.ftc.teamcode.testing;

import android.graphics.Color;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@TeleOp(name = "Test Indicator", group = "Test")
public class TestIndicator extends OpMode {

    // Yellow detection settings
    private static final float GAIN = 2.0f;
    private static final float yellowmin = 50;
    private static final float yellowmax = 110;
    private static final float saturationmin = 0.35f;
    private static final double distmax = 4.0;

    private static final double DETECTION_TIME = 0.5;

    // Color sensors
    private NormalizedColorSensor colorSensor1;
    private NormalizedColorSensor colorSensor2;

    private final float[] hsv = new float[3];

    // Timer
    private final ElapsedTime detectionTimer = new ElapsedTime();

    private boolean timerStarted = false;
    private boolean intakeStopDisplayed = false;

    private Servo rgbIndicator;
    ElapsedTime timer = new ElapsedTime();


    @Override
    public void init() {

        colorSensor1 = hardwareMap.get(
                NormalizedColorSensor.class, "test_color1");

        colorSensor2 = hardwareMap.get(
                NormalizedColorSensor.class, "test_color2");
        rgbIndicator = hardwareMap.get(Servo.class, "rgbIndicator");

        colorSensor1.setGain(GAIN);
        colorSensor2.setGain(GAIN);
    }

    private boolean isYellowPollen(NormalizedColorSensor sensor) {

        NormalizedRGBA c = sensor.getNormalizedColors();

        float max = Math.max(c.red, Math.max(c.green, c.blue));

        if (max <= 0) max = 1;

        Color.RGBToHSV(
                (int) (c.red / max * 255),
                (int) (c.green / max * 255),
                (int) (c.blue / max * 255),
                hsv
        );

        double distanceCm =
                ((DistanceSensor) sensor).getDistance(DistanceUnit.CM);

        return distanceCm < distmax
                && hsv[0] >= yellowmin
                && hsv[0] <= yellowmax
                && hsv[1] >= saturationmin;
    }

    @Override
    public void loop() {

        // Read both sensors
        boolean sensor1Detected = isYellowPollen(colorSensor1);
        boolean sensor2Detected = isYellowPollen(colorSensor2);

        // Either sensor detecting pollen counts
        boolean pollenNow = sensor1Detected || sensor2Detected;

        // Detection timer
        if (pollenNow) {

            if (!timerStarted) {
                detectionTimer.reset();
                timerStarted = true;
            }

            intakeStopDisplayed =
                    detectionTimer.seconds() > DETECTION_TIME;

        } else {

            timerStarted = false;
            intakeStopDisplayed = false;
        }

        if (sensor1Detected || sensor2Detected) {

            if (!timerStarted) {
                timer.reset();
                timerStarted = true;
            }

            if (timer.seconds() >= 0.5) {
                rgbIndicator.setPosition(0.5);
            } else {
                rgbIndicator.setPosition(0.75);
            }

        } else {
            timerStarted = false;
            rgbIndicator.setPosition(0.5);
        }
        // Individual sensor telemetry
        telemetry.addData(
                "Sensor 1",
                sensor1Detected ? "POLLEN SEEN" : "POLLEN NOT SEEN"
        );

        telemetry.addData(
                "Sensor 2",
                sensor2Detected ? "POLLEN SEEN" : "POLLEN NOT SEEN"
        );

        // Overall status
        if (intakeStopDisplayed) {

            telemetry.addData("STATUS", "INTAKE STOP");

        } else if (pollenNow) {

            telemetry.addData("STATUS", "POLLEN SEEN");

        } else {

            telemetry.addData("STATUS", "POLLEN NOT SEEN");
        }

        telemetry.update();


    }
}
