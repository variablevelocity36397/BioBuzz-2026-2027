package org.firstinspires.ftc.teamcode.subsytems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.sensors.TurretEncoder;

import java.util.ArrayDeque;

/**
 * Motor turret held at a target angle by its own PD loop. The angle comes from TurretEncoder (the Through Bore sits on
 * the intake port, so the turret motor's own port can't be used). 0 deg = facing front, + = left.
 * The turret MUST face front at init: that's zero. Call update() every loop.
 */
public class Turret {
    // Soft limits: past these the turret rips or tangles its wiring. Never widen or bypass.
    public static final double MIN_DEG = -180;
    public static final double MAX_DEG = 110;
    // Measured-angle cutoff: if the real angle passes this, power is cut until restart (catches a runaway,
    // e.g. motor direction opposite to the encoder, which the target clip above can't stop)
    // OFF for now (user request 2026-12-05). Soft limits above still clip the target; true = turn the cutoff back on
    public static final boolean CUTOFF_ENABLED = false;
    public static final double CUTOFF_DEG = 95; // GUESS: too high = turret passes the wiring limit before cutting off; too low = cuts off during normal moves

    // Tuned 2026-12-04 with TurretDashboardTuner, wiring removed: 90 deg step ~0.55 s, overshoot <2 deg
    public static final double KP = 0.01;      // power per deg of error
    public static final double KD = 0.0012;    // power per deg/s of turret speed (damping)
    public static final double KS = 0.13;      // power to overcome static friction (breakaway measured 0.124; more needed near 85 deg)
    public static final double MAX_POWER = 0.35; // peak ~210 deg/s
    // GUESS: inside this kS is off so it doesn't buzz on target; too low = buzzes/hunts, too high = stops this far short.
    // 0.5 hunted around a steady target with the wiring on (2026-12-05), so 1.0
    public static final double TOLERANCE_DEG = 1.0;
    // Confirmed 2026-12-04: + power raises the encoder angle. Wrong =   runs away until the cutoff.
    public static final boolean REVERSED = false;

    private final DcMotor turretMotor;
    private final TurretEncoder encoder;
    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime clock = new ElapsedTime();
    // GUESS: angle history kept this long (s) for camera latency; shorter than the Limelight latency = uses the oldest
    // sample, so the camera aim slightly overshoots while the turret moves
    public static final double HISTORY_S = 0.5;
    private final ArrayDeque<double[]> history = new ArrayDeque<>(); // {time s, deg}, newest last
    private double lastDeg;
    private double targetDeg;
    private boolean clipped;
    private boolean cutOff;
    private double maxPower = MAX_POWER;

    public Turret(HardwareMap hw) {
        turretMotor = hw.get(DcMotor.class, "turretEncoder"); // motor's config name
        turretMotor.setDirection(REVERSED ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
        turretMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turretMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        encoder = new TurretEncoder(hw); // zeroes here: turret must face front
    }

    /** Clipped to the soft limits; wasClipped() tells if the request was outside them. */
    public void setTargetDegrees(double deg) {
        targetDeg = Range.clip(deg, MIN_DEG, MAX_DEG);
        clipped = targetDeg != deg;
    }

    public double getTargetDegrees() { return targetDeg; }

    /** Power cap for update(), clipped to 0..MAX_POWER so it can only slow the turret down. */
    public void setMaxPower(double power) { maxPower = Range.clip(power, 0, MAX_POWER); }

    public boolean wasClipped() { return clipped; }

    public double getDegrees() { return encoder.getTurretDegrees(); }

    /** Measured angle (deg) msAgo ms ago, from the samples update() keeps (nearest one). Before any update: now. */
    public double getDegreesAgo(double msAgo) {
        double t = clock.seconds() - msAgo / 1000;
        double[] best = null;
        for (double[] h : history) if (best == null || Math.abs(h[0] - t) < Math.abs(best[0] - t)) best = h;
        return best == null ? getDegrees() : best[1];
    }

    /** True once the measured angle passed CUTOFF_DEG; the turret stays unpowered until the OpMode restarts. */
    public boolean isCutOff() { return cutOff; }

    public void update() {
        double deg = getDegrees();
        double dt = timer.seconds();
        timer.reset();
        double speed = dt > 0 ? (deg - lastDeg) / dt : 0;
        lastDeg = deg;
        double now = clock.seconds();
        history.addLast(new double[]{now, deg});
        while (now - history.peekFirst()[0] > HISTORY_S) history.removeFirst();
        if (CUTOFF_ENABLED && Math.abs(deg) > CUTOFF_DEG) cutOff = true;
        turretMotor.setPower(cutOff ? 0 : power(targetDeg - deg, speed, KP, KD, KS, maxPower));
    }

    /** PD + static friction, clipped to +/- maxPower. D acts on the turret's speed so a target jump doesn't kick. Shared with the tuner. */
    public static double power(double errorDeg, double speedDegPerSec, double kP, double kD, double kS, double maxPower) {
        double p = kP * errorDeg - kD * speedDegPerSec;
        if (Math.abs(errorDeg) > TOLERANCE_DEG) p += Math.signum(errorDeg) * kS;
        return Range.clip(p, -maxPower, maxPower);
    }
}
