package org.firstinspires.ftc.teamcode.subsytems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

/** Flywheel that holds a target velocity when on and coasts when off. Call update() every loop. */
public class Shooter {
    private final DcMotorEx motor;
    private final double step;
    private boolean on;
    private double velocity;
    private double appliedP = Double.NaN, appliedF = Double.NaN;

    // Tuned P/F per target velocity, ascending by velocity. Between rows P and F blend linearly; outside they hold the end row.
    static final double[][] PIDF_TABLE = {
            // velocity, P, F
            {1970, 110, 15.6}, // tuned 2026-12-04
    };

    public Shooter(HardwareMap hw, double startVelocity, double step) {
        motor = hw.get(DcMotorEx.class, "shooter");
        motor.setDirection(DcMotorSimple.Direction.REVERSE);
        this.velocity = startVelocity;
        this.step = step;
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    public void toggle() { on = !on; }

    public void set(boolean on) { this.on = on; }

    public boolean isOn() { return on; }

    public void faster() { velocity += step; }

    public void slower() { setVelocity(velocity - step); }

    public void setVelocity(double velocity) { this.velocity = Math.max(0, velocity); }

    public double getVelocity() { return velocity; }

    public double getActualVelocity() { return motor.getVelocity(); }

    public void update() {
        if (on) {
            double[] pf = pidfFor(velocity);
            if (pf[0] != appliedP || pf[1] != appliedF) { // only on change: each write is a slow hub command
                motor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(pf[0], 0, 0, pf[1]));
                appliedP = pf[0];
                appliedF = pf[1];
            }
            motor.setVelocity(velocity);
        } else {
            motor.setPower(0);
        }
    }

    /** {P, F} for a target velocity from PIDF_TABLE. */
    static double[] pidfFor(double v) {
        double[][] t = PIDF_TABLE;
        if (v <= t[0][0]) return new double[]{t[0][1], t[0][2]};
        for (int i = 0; i < t.length - 1; i++) {
            if (v <= t[i + 1][0]) {
                double k = (v - t[i][0]) / (t[i + 1][0] - t[i][0]);
                return new double[]{t[i][1] + k * (t[i + 1][1] - t[i][1]), t[i][2] + k * (t[i + 1][2] - t[i][2])};
            }
        }
        return new double[]{t[t.length - 1][1], t[t.length - 1][2]};
    }
}
