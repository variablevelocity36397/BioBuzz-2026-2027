package org.firstinspires.ftc.teamcode.subsytems;

import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Servo that toggles between two positions. Optionally goes limp (PWM off) a set time after switching on, and is
 * powered again when switched off. Call update() every loop.
 */
public class ServoToggle {
    private final Servo servo;
    private final double offPosition, onPosition;
    private final double onLimpDelay; // s after switching on before going limp; < 0 = never
    private final ElapsedTime onTimer = new ElapsedTime();
    private boolean on, limp;

    public ServoToggle(Servo servo, double offPosition, double onPosition) {
        this(servo, offPosition, onPosition, -1);
    }

    public ServoToggle(Servo servo, double offPosition, double onPosition, double onLimpDelay) {
        this.servo = servo;
        this.offPosition = offPosition;
        this.onPosition = onPosition;
        this.onLimpDelay = onLimpDelay;
    }

    public void toggle() { set(!on); }

    public void set(boolean on) {
        if (on && !this.on) onTimer.reset();
        this.on = on;
    }

    public boolean isOn() { return on; }

    public boolean isLimp() { return limp; }

    public double getPosition() { return servo.getPosition(); }

    public void update() {
        boolean goLimp = on && onLimpDelay >= 0 && onTimer.seconds() >= onLimpDelay && servo instanceof PwmControl;
        if (goLimp != limp) { // only on change: each PWM write is a hub command
            if (goLimp) ((PwmControl) servo).setPwmDisable();
            else ((PwmControl) servo).setPwmEnable();
            limp = goLimp;
        }
        if (!limp) servo.setPosition(on ? onPosition : offPosition);
    }
}
