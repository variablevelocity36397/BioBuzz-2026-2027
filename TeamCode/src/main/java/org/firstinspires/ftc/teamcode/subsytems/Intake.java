package org.firstinspires.ftc.teamcode.subsytems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Intake extends MotorToggle {
    public Intake(HardwareMap hw) {
        super(hw, "intake", false, 1);
        // The turret encoder is on this port: plain power only, so the intake never speed-controls off the turret's ticks
        hw.get(DcMotor.class, "intake").setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }
}
