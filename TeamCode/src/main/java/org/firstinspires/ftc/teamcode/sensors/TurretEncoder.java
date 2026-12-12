package org.firstinspires.ftc.teamcode.sensors;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;

/** REV Through Bore encoder on the turret. 2 encoder turns = 1 turret turn. */
public class TurretEncoder {
    public static final String NAME = "intake"; // encoder cable is in the INTAKE motor's encoder port (moved 2026-12-03)
    public static final double TICKS_PER_REV = 8192; // REV Through Bore
    public static final double ENCODER_REVS_PER_TURRET_REV = 2;

    private final DcMotor encoder;
    private int zero;

    public TurretEncoder(HardwareMap hardwareMap) {
        encoder = hardwareMap.get(DcMotor.class, NAME);
        zero();
    }

    // Offset instead of STOP_AND_RESET_ENCODER so a motor sharing this port keeps its run mode
    public void zero() { zero = encoder.getCurrentPosition(); }

    public int getTicks() { return encoder.getCurrentPosition() - zero; }

    public double getEncoderDegrees() { return getTicks() / TICKS_PER_REV * 360; }

    public double getTurretDegrees() { return getEncoderDegrees() / ENCODER_REVS_PER_TURRET_REV; }
}
