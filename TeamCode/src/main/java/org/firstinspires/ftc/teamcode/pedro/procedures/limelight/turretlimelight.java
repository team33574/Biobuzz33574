package org.firstinspires.ftc.teamcode.pedro.procedures.limelight;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

public class turretlimelight {
    private final ServoImplEx servo;
    private final llfunc lime;

    private static final double PWM_MIN_US = 500, PWM_MAX_US = 2500;
    private static final double[] CAL_ANGLE = {    90,     0,    -90 };
    private static final double[] CAL_POS   = { 0.086, 0.376, 0.646 };//turret positions for directions

    private static final double SIGN = 1;
    private static final double K_PER_SEC = 9;
    private static final double MAX_SPEED_DEG_PER_SEC = 400;
    private static final double DEADBAND_DEG = 0.3;
    private static final double LOST_DELAY_SEC = 0.2;

    private final double minDeg, maxDeg;
    private double angleDeg = 90;
    private double lastPos = -1;
    private double lastTime, lastSeenTime;
    private double lastHeading = 0;
    private boolean hasHeading = false;

    public turretlimelight(HardwareMap hw, llfunc lime) {
        this.lime = lime;
        servo = hw.get(ServoImplEx.class, "turret1");
        servo.setPwmRange(new PwmControl.PwmRange(PWM_MIN_US, PWM_MAX_US));

        double a = posToAngle(0.0), b = posToAngle(1.0);
        minDeg = Math.min(a, b);
        maxDeg = Math.max(a, b);

        lastTime = lastSeenTime = System.nanoTime() / 1e9;
        write(angleDeg);
    }

    /** Tracking mode. Call every loop with the robot heading (radians) from Pedro. */
    public void track(double headingRad) {
        double now = System.nanoTime() / 1e9;
        double dt = Range.clip(now - lastTime, 0.0, 0.05);
        lastTime = now;

        double dHeadingDeg = 0;
        if (hasHeading) dHeadingDeg = Math.toDegrees(angleWrap(headingRad - lastHeading));
        lastHeading = headingRad;
        hasHeading = true;

        double tx = lime.giveTx(); // NaN when no valid target
        boolean seen = !Double.isNaN(tx);
        if (seen) lastSeenTime = now;
        boolean recent = (now - lastSeenTime) <= LOST_DELAY_SEC;

        double maxStep = MAX_SPEED_DEG_PER_SEC * dt;

        double next = angleDeg;
        if (recent) next -= dHeadingDeg; // counter-rotate against the robot's turning

        if (seen) {
            if (Math.abs(tx) >= DEADBAND_DEG) {
                next += SIGN * Range.clip(tx * K_PER_SEC * dt, -maxStep, maxStep);
            }
        } else if (!recent) {
            next += Range.clip(-angleDeg, -maxStep, maxStep); // no tag: return to forward
        }
        write(next);
    }

    /** Hold mode: go to forward (0 deg) and stay there. Call every loop while not tracking. */
    /** Hold mode: go to forward (0 deg) and stay there. */
    /** Hold mode: go to the given angle and stay there (0 = forward, + = left, in degrees). */
    public void hold(double deg) {
        hasHeading = false; // the next track() call starts from a fresh heading reference
        lastSeenTime = 0;
        write(deg);         // clamped to the reachable window
    }
    /** Hold at forward. */
    public void hold() { hold(0); }

    public void write(double deg) {
        angleDeg = Range.clip(deg, minDeg, maxDeg);
        double pos = angleToPos(angleDeg);
        if (Math.abs(pos - lastPos) < 0.0002) return;
        servo.setPosition(pos);
        lastPos = pos;
    }

    private double angleToPos(double deg) {
        int i = 0;
        while (i < CAL_ANGLE.length - 2 && deg < CAL_ANGLE[i + 1]) i++;
        double slope = (CAL_POS[i + 1] - CAL_POS[i]) / (CAL_ANGLE[i + 1] - CAL_ANGLE[i]);
        return Range.clip(CAL_POS[i] + slope * (deg - CAL_ANGLE[i]), 0.0, 1.0);
    }

    private double posToAngle(double pos) {
        int i = 0;
        while (i < CAL_POS.length - 2 && pos > CAL_POS[i + 1]) i++;
        double slope = (CAL_ANGLE[i + 1] - CAL_ANGLE[i]) / (CAL_POS[i + 1] - CAL_POS[i]);
        return CAL_ANGLE[i] + slope * (pos - CAL_POS[i]);
    }

    private static double angleWrap(double a) {
        while (a > Math.PI)  a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }

    public double getAngle() { return angleDeg; }
    public double getPos()   { return lastPos; }
}