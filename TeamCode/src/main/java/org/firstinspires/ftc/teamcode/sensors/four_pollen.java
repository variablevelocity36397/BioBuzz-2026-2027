package org.firstinspires.ftc.teamcode.sensors;

import android.graphics.Color;

import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/** Two REV Color Sensor V3s; either one seeing yellow pollen counts. Thresholds from TestFourPollen, where they worked. */
public class four_pollen {

    private static final float GAIN = 2.0f;
    private static final float YELLOW_MIN = 50;
    private static final float YELLOW_MAX = 110;
    private static final float SATURATION_MIN = 0.35f;
    private static final double DIST_MAX_CM = 4.0;

    private final RevColorSensorV3 sensor1;
    private final RevColorSensorV3 sensor2;
    private final float[] hsv = new float[3];

    public four_pollen(HardwareMap hardwareMap) {
        sensor1 = hardwareMap.get(RevColorSensorV3.class, "pollenSensor1");
        sensor2 = hardwareMap.get(RevColorSensorV3.class, "pollenSensor2");
        sensor1.setGain(GAIN);
        sensor2.setGain(GAIN);
    }

    public boolean isPollenAtSensor() {
        return isYellowPollen(sensor1) || isYellowPollen(sensor2);
    }

    private boolean isYellowPollen(RevColorSensorV3 sensor) {
        NormalizedRGBA c = sensor.getNormalizedColors();
        // Scale so the brightest channel is 255: hue/saturation then don't depend on how bright the light is
        float max = Math.max(c.red, Math.max(c.green, c.blue));
        if (max <= 0) max = 1;
        Color.RGBToHSV((int) (c.red / max * 255), (int) (c.green / max * 255), (int) (c.blue / max * 255), hsv);
        return sensor.getDistance(DistanceUnit.CM) < DIST_MAX_CM
                && hsv[0] >= YELLOW_MIN && hsv[0] <= YELLOW_MAX
                && hsv[1] >= SATURATION_MIN;
    }
}
