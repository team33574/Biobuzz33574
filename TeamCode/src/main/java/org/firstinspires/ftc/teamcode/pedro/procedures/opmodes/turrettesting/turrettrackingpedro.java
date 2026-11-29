package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.turrettesting;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

public class turrettrackingpedro {
    private final ServoImplEx servo;

    // ---------- Pulse range: 500-2500 us = 2000 us, at 0.175 deg/us = 350 deg of travel ----------
    private static final double PWM_MIN_US = 500, PWM_MAX_US = 2500;

    // ---------- Calibration (estimated for the 500-2500 us range) ----------
    // 350 deg over position 0..1 means 90 deg = 0.257 of position. Left is positive (lower position).
    private static final double[] CAL_ANGLE = {    90,     0,    -90 };
    private static final double[] CAL_POS   = { 0.176, 0.433, 0.690 };

    // Servo position limits. 0.0 to 1.0 uses the full 350 deg.
    // If it buzzes or stops moving near an end, move these in (e.g. 0.02 and 0.98).
    private static final double POS_MIN = 0.0;
    private static final double POS_MAX = 1.0;

    // Turret angle when you press Init. 90 = pointing left.
    private static final double START_ANGLE_DEG = 90;

    // Turret pivot relative to the robot center (inches): forward and left are positive. Leave 0 if centered.
    private static final double PIVOT_X = 0, PIVOT_Y = 0;

    // Stops the turret swinging across its range when the target sits in the gap behind the robot
    private static final double GAP_HYSTERESIS_DEG = 3;

    private final double minDeg, maxDeg; // reachable turret angles

    private double targetX, targetY;
    private double lastPos = -1;
    private double angleDeg = START_ANGLE_DEG;
    private double rawDeg = 0;
    private boolean inGap = false;

    public turrettrackingpedro(HardwareMap hw) {
        servo = hw.get(ServoImplEx.class, "turret1");
        servo.setPwmRange(new PwmControl.PwmRange(PWM_MIN_US, PWM_MAX_US));

        double a = posToAngle(POS_MIN);
        double b = posToAngle(POS_MAX);
        minDeg = Math.min(a, b);
        maxDeg = Math.max(a, b);

        write(START_ANGLE_DEG);
    }

    /** Change the point the turret faces (inches). */
    public void setTarget(double x, double y) {
        targetX = x;
        targetY = y;
    }

    /** Call every loop with the robot pose (x, y in inches, heading in radians). */
    public void update(double x, double y, double headingRad) {
        double px = x + PIVOT_X * Math.cos(headingRad) - PIVOT_Y * Math.sin(headingRad);
        double py = y + PIVOT_X * Math.sin(headingRad) + PIVOT_Y * Math.cos(headingRad);

        double desired = Math.atan2(targetY - py, targetX - px);
        double error = angleWrap(desired - headingRad); // same formula as the auto-rotate code
        rawDeg = Math.toDegrees(error);
        write(fitToRange(rawDeg));
    }

    /** For testing: command a turret angle directly (0 = forward, + = left). */
    public void setAngle(double deg) { write(fitToRange(deg)); }

    /** Pick the equivalent angle (+/-360) the servo can reach; in the gap, park on an end. */
    private double fitToRange(double deg) {
        double d = wrapDeg(deg);
        for (int k = -1; k <= 1; k++) {
            double c = d + 360.0 * k;
            if (c >= minDeg && c <= maxDeg) { inGap = false; return c; }
        }
        inGap = true;
        double toMax = Math.abs(wrapDeg(d - maxDeg));
        double toMin = Math.abs(wrapDeg(d - minDeg));
        if (Math.abs(toMax - toMin) < GAP_HYSTERESIS_DEG) {
            return (Math.abs(angleDeg - maxDeg) < Math.abs(angleDeg - minDeg)) ? maxDeg : minDeg;
        }
        return toMax < toMin ? maxDeg : minDeg;
    }

    private double angleToPos(double deg) {
        int n = CAL_ANGLE.length;
        int i = 0;
        while (i < n - 2 && deg < CAL_ANGLE[i + 1]) i++;
        double slope = (CAL_POS[i + 1] - CAL_POS[i]) / (CAL_ANGLE[i + 1] - CAL_ANGLE[i]);
        return Range.clip(CAL_POS[i] + slope * (deg - CAL_ANGLE[i]), POS_MIN, POS_MAX);
    }

    private double posToAngle(double pos) {
        int n = CAL_POS.length;
        boolean increasing = CAL_POS[n - 1] > CAL_POS[0];
        int i = 0;
        while (i < n - 2 && (increasing ? pos > CAL_POS[i + 1] : pos < CAL_POS[i + 1])) i++;
        double slope = (CAL_ANGLE[i + 1] - CAL_ANGLE[i]) / (CAL_POS[i + 1] - CAL_POS[i]);
        return CAL_ANGLE[i] + slope * (pos - CAL_POS[i]);
    }

    private void write(double deg) {
        angleDeg = deg;
        double pos = angleToPos(deg);
        if (Math.abs(pos - lastPos) < 0.001) return;
        servo.setPosition(pos);
        lastPos = pos;
    }

    private static double angleWrap(double a) {
        while (a > Math.PI)  a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }

    private static double wrapDeg(double a) {
        while (a > 180)   a -= 360;
        while (a <= -180) a += 360;
        return a;
    }

    public double getAngle()   { return angleDeg; }
    public double getRawDeg()  { return rawDeg; }
    public double getPos()     { return lastPos; }
    public double getMinDeg()  { return minDeg; }
    public double getMaxDeg()  { return maxDeg; }
    public boolean isInGap()   { return inGap; }
}