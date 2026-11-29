
package sensors;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

public class four_pollen_adjustable {

    private static final String SERVO_NAME = "intakeServo";
    private static final String ADJUSTABLE_SERVO_NAME = "adjustableintake";
    private static final String MOTOR_NAME = "intake1";

    private static final double INTAKE_UP = 0.0;
    private static final double INTAKE_DOWN = 0.5;

    private static final double ADJUSTABLE_START_POS = 0.45;
    private static final double ADJUSTABLE_STEP = 0.05;

    private static final double INTAKE_MOTOR_SPEED = -0.8;

    private final Servo intakeServo;
    private final Servo adjustableIntake;
    private final DcMotor intakeMotor;

    private double adjustablePosition = ADJUSTABLE_START_POS;

    public four_pollen_adjustable(HardwareMap hardwareMap) {

        intakeServo = hardwareMap.get(
                Servo.class, SERVO_NAME
        );

        adjustableIntake = hardwareMap.get(
                Servo.class, ADJUSTABLE_SERVO_NAME
        );

        DcMotor motor = null;

        try {
            motor = hardwareMap.get(
                    DcMotor.class, MOTOR_NAME
            );
        } catch (Exception ignored) {
            // Motor is optional for testing
        }

        intakeMotor = motor;

        adjustableIntake.setPosition(adjustablePosition);
    }

    public void setIntakeMotorPower(double power) {
        if (intakeMotor != null) {
            intakeMotor.setPower(Range.clip(power, -1.0, 1.0));
        }
    }

    public void runIntakeMotor() {
        setIntakeMotorPower(INTAKE_MOTOR_SPEED);
    }

    public void stopIntakeMotor() {
        setIntakeMotorPower(0.0);
    }

    public void adjustUp() {
        adjustablePosition = Range.clip(
                adjustablePosition + ADJUSTABLE_STEP, 0.0, 1.0
        );

        adjustableIntake.setPosition(adjustablePosition);
    }

    public void adjustDown() {
        adjustablePosition = Range.clip(
                adjustablePosition - ADJUSTABLE_STEP, 0.0, 1.0
        );

        adjustableIntake.setPosition(adjustablePosition);
    }

    public void setAdjustablePosition(double position) {
        adjustablePosition = Range.clip(position, 0.0, 1.0);

        adjustableIntake.setPosition(adjustablePosition);
    }

    public double getAdjustablePosition() {
        return adjustablePosition;
    }

    public void raiseIntake() {
        intakeServo.setPosition(INTAKE_UP);
    }

    public void lowerIntake() {
        intakeServo.setPosition(INTAKE_DOWN);
    }
}
