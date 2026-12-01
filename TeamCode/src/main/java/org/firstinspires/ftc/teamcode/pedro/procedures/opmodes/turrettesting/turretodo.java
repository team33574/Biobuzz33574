package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.turrettesting; // match your folder

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

public class turretodo {
    // ---------- Shared ----------
    private static final double PWM_MIN_US = 500, PWM_MAX_US = 2500;
    private static final double START_ANGLE_DEG = 90; // turret angle at Init
    private static final double LIMIT_DEG = 170;       // each turret limited to -limit-deg and + limitdege
    private static final double[] NECTAR_ANGLE = {   0,     90 };
    private static final double[] NECTAR_POS   = { 0.940, 0.65 };
    private static final double NECTAR_POS_MIN = 0.0, NECTAR_POS_MAX = 1.0;
    // Pivot pos relative to the robot center, in inches (forward = +X, left = +Y).
    private static final double NECTAR_OFFSET_X = 5, NECTAR_OFFSET_Y = 0;

    // ---------- Pollen turret ("turret2") ----------
    private static final double[] POLLEN_ANGLE = {  -90,     0,     90 };
    private static final double[] POLLEN_POS   = { 0.800, 0.512,  0.230 };
    private static final double POLLEN_POS_MIN = 0.0, POLLEN_POS_MAX = 1.0;
    private static final double POLLEN_OFFSET_X = -5, POLLEN_OFFSET_Y = 0; // MEASURE THESE

    private static class Mount {
        private final ServoImplEx servo;
        private final double[] ang, pos;
        private final double posMin, posMax, offX, offY;
        final double minDeg, maxDeg; // reachable window, limited to +/-LIMIT_DEG
        double angleDeg = START_ANGLE_DEG;
        double rawDeg = 0;
        double lastPos = -1;
        boolean outOfReach = false;

        Mount(ServoImplEx servo, double[] ang, double[] pos, double posMin, double posMax,
              double offX, double offY) {
            this.servo = servo;
            this.ang = ang;
            this.pos = pos;
            this.posMin = posMin;
            this.posMax = posMax;
            this.offX = offX;
            this.offY = offY;

            double a = posToAngle(posMax), b = posToAngle(posMin);
            minDeg = Math.max(-LIMIT_DEG, Math.min(a, b));
            maxDeg = Math.min(LIMIT_DEG, Math.max(a, b));

            write(START_ANGLE_DEG);
        }

        double angleToPos(double a) {
            int i = 0;
            while (i < ang.length - 2 && a > ang[i + 1]) i++;
            double slope = (pos[i + 1] - pos[i]) / (ang[i + 1] - ang[i]);
            return pos[i] + slope * (a - ang[i]);
        }

        double posToAngle(double p) {
            int i = 0;
            while (i < ang.length - 2 && p < pos[i + 1]) i++;
            double slope = (ang[i + 1] - ang[i]) / (pos[i + 1] - pos[i]);
            return ang[i] + slope * (p - pos[i]);
        }

        /** Aim from this turret's own pivot (robot pose + rotated offset) at the target. */
        void aim(double x, double y, double headingRad, double tx, double ty) {
            double px = x + offX * Math.cos(headingRad) - offY * Math.sin(headingRad);
            double py = y + offX * Math.sin(headingRad) + offY * Math.cos(headingRad);

            double desired = Math.atan2(ty - py, tx - px);
            rawDeg = Math.toDegrees(angleWrap(desired - headingRad)); // same formula as the auto-rotate code

            double clipped = Range.clip(rawDeg, minDeg, maxDeg);
            outOfReach = Math.abs(clipped - rawDeg) > 1e-6;
            write(clipped);
        }

        void write(double deg) {
            angleDeg = deg;
            double p = Range.clip(angleToPos(deg), posMin, posMax);
            if (Math.abs(p - lastPos) < 0.0003) return;
            servo.setPosition(p);
            lastPos = p;
        }
    }

    private final Mount nectar, pollen;
    private double targetX = 85, targetY = 58;

    public turretodo(HardwareMap hw) {
        ServoImplEx s1 = hw.get(ServoImplEx.class, "turret1");
        ServoImplEx s2 = hw.get(ServoImplEx.class, "turret2");
        s1.setPwmRange(new PwmControl.PwmRange(PWM_MIN_US, PWM_MAX_US));
        s2.setPwmRange(new PwmControl.PwmRange(PWM_MIN_US, PWM_MAX_US));

        nectar = new Mount(s1, NECTAR_ANGLE, NECTAR_POS, NECTAR_POS_MIN, NECTAR_POS_MAX,
                NECTAR_OFFSET_X, NECTAR_OFFSET_Y);
        pollen = new Mount(s2, POLLEN_ANGLE, POLLEN_POS, POLLEN_POS_MIN, POLLEN_POS_MAX,
                POLLEN_OFFSET_X, POLLEN_OFFSET_Y);
    }

    /** Change the point both turrets face (inches). */
    public void setTarget(double x, double y) {
        targetX = x;
        targetY = y;
    }

    /** Call every loop with the robot pose (x, y in inches, heading in radians). */
    public void update(double x, double y, double headingRad) {
        nectar.aim(x, y, headingRad, targetX, targetY);
        pollen.aim(x, y, headingRad, targetX, targetY);
    }

    /** Fixed angle relative to the robot front (0 = forward, + = left), for both turrets. */
    public void setAngle(double deg) {
        nectar.write(Range.clip(deg, nectar.minDeg, nectar.maxDeg));
        pollen.write(Range.clip(deg, pollen.minDeg, pollen.maxDeg));
    }

    private static double angleWrap(double a) {
        while (a > Math.PI)  a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }

    public double getNectarWanted()      { return nectar.rawDeg; }
    public double getNectarAngle()       { return nectar.angleDeg; }
    public boolean isNectarOutOfReach()  { return nectar.outOfReach; }
    public double getNectarMin()         { return nectar.minDeg; }
    public double getNectarMax()         { return nectar.maxDeg; }

    public double getPollenWanted()      { return pollen.rawDeg; }
    public double getPollenAngle()       { return pollen.angleDeg; }
    public boolean isPollenOutOfReach()  { return pollen.outOfReach; }
    public double getPollenMin()         { return pollen.minDeg; }
    public double getPollenMax()         { return pollen.maxDeg; }
}