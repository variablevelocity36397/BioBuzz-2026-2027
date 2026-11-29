
package org.firstinspires.ftc.teamcode.testing;

import android.graphics.Color;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import sensors.four_pollen_adjustable;

@TeleOp(name = "Test Four Pollen one", group = "Test")
public class TestFourPollen2 extends OpMode {

    // Yellow detection settings
    private static final float GAIN = 2.0f;
    private static final float yellowmin = 50;
    private static final float yellowmax = 110;
    private static final float saturationmin = 0.35f;
    private static final double distmax = 4.0;

    // Pollen counting settings
    private static final int maxpollen = 4;
    private static final double min_time_between_counts = 0.15;
    private static final int REQUIRED_SAMPLES = 5;

    // One color sensor
    private NormalizedColorSensor colorSensor1;

    // Intake mechanism
    private four_pollen_adjustable pollenAdjustable;

    private final ElapsedTime countTimer = new ElapsedTime();
    private final float[] hsv = new float[3];

    private int pollenCount = 0;

    // Sensor stabilization
    private int yellowSamples = 0;
    private int clearSamples = 0;

    private boolean lastSensorState = false;
    private boolean stableSensorState = false;

    @Override
    public void init() {

        colorSensor1 = hardwareMap.get(
                NormalizedColorSensor.class, "test_color1"
        );

        colorSensor1.setGain(GAIN);

        pollenAdjustable = new four_pollen_adjustable(hardwareMap);
    }

    @Override
    public void start() {

        boolean initialState = isYellowPollen(colorSensor1);

        stableSensorState = initialState;
        lastSensorState = initialState;

        pollenCount = 0;

        yellowSamples = 0;
        clearSamples = 0;

        countTimer.reset();
    }

    // Detect yellow pollen using color and distance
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

        // Read the single color sensor
        boolean sensor1Detected = isYellowPollen(colorSensor1);

        boolean pollenNow = sensor1Detected;

        // Require 5 consecutive readings
        if (pollenNow) {

            yellowSamples++;
            clearSamples = 0;

        } else {

            clearSamples++;
            yellowSamples = 0;
        }

        // Confirm pollen detection
        if (yellowSamples >= REQUIRED_SAMPLES) {
            stableSensorState = true;
        }

        // Confirm sensor is clear
        if (clearSamples >= REQUIRED_SAMPLES) {
            stableSensorState = false;
        }

        // Count only confirmed CLEAR -> YELLOW transitions
        if (stableSensorState && !lastSensorState
                && countTimer.seconds() > min_time_between_counts) {

            pollenCount = Math.min(pollenCount + 1, maxpollen);

            countTimer.reset();
        }

        lastSensorState = stableSensorState;

        // Check if maximum capacity is reached
        boolean full = pollenCount >= maxpollen;

        // Gamepad 2: D-pad down resets pollen count
        if (gamepad2.dpad_down) {

            pollenCount = 0;
            full = false;
        }

        // Intake control
        if (full) {

            // Four pollen loaded: stop intake and raise mechanism
            pollenAdjustable.stopIntakeMotor();
            pollenAdjustable.raiseIntake();

        } else {

            pollenAdjustable.lowerIntake();

        }

        // Telemetry
        telemetry.addData(
                "Color Sensor",
                sensor1Detected ? "YELLOW" : "CLEAR"
        );

        telemetry.addData(
                "Stable Detection",
                stableSensorState ? "POLLEN DETECTED" : "CLEAR"
        );

        telemetry.addData(
                "Yellow Samples",
                "%d / %d", yellowSamples, REQUIRED_SAMPLES
        );

        telemetry.addData(
                "Pollen Count",
                "%d / %d", pollenCount, maxpollen
        );

        telemetry.addData(
                "Intake Status",
                full ? "FULL - STOPPED" : "AVAILABLE"
        );

        telemetry.update();
    }
}
