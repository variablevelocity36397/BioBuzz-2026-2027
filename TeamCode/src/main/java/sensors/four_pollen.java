package sensors;

import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class four_pollen {

    private static final String SENSOR_NAME = "pollenSensor";
    private static final String SERVO_NAME = "intakeServo";

    private static final double INTAKE_UP = 0.0;
    private static final double INTAKE_DOWN = 0.5;

    private final DigitalChannel pollenSensor;
    private final Servo intakeServo;

    public four_pollen(HardwareMap hardwareMap) {
        pollenSensor = hardwareMap.get(DigitalChannel.class, SENSOR_NAME);
        intakeServo = hardwareMap.get(Servo.class, SERVO_NAME);

        pollenSensor.setMode(DigitalChannel.Mode.INPUT);
    }

    public boolean isPollenAtSensor() {
        return !pollenSensor.getState();
    }

    public void update() {
        if (isPollenAtSensor()) {
            raiseIntake();
        } else {
            lowerIntake();
        }
    }

    public void raiseIntake() {
        intakeServo.setPosition(INTAKE_UP);
    }

    public void lowerIntake() {
        intakeServo.setPosition(INTAKE_DOWN);
    }
}
