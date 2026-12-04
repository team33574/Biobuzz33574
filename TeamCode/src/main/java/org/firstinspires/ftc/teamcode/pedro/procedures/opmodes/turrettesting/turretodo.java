package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.turrettesting; // match your folder

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import com.qualcomm.robotcore.util.Range;

public class turretodo {
    // ---------- Shared ----------
    private static final double PWM_MIN_US = 500, PWM_MAX_US = 2500;
    private static final double START_ANGLE_DEG = 90; // turret angle at Init (90 = pointing left)

    // Smoothness (tune these)
    private static final double SMOOTH_TAU_SEC = 0.10;        // bigger = smoother but laggier
    private static final double MAX_SPEED_DEG_PER_SEC = 450;  // speed limit; lower = gentler
    private static final double WRITE_THRESHOLD = 0.001;      // ignore servo changes smaller than this
    private static final double GAP_HYSTERESIS_DEG = 8;       // stops flip-flopping when the target is out of reach
    private static final double AIM_TRIM_DEG = 0;             // constant aim bias; adjust a degree at a time

    // ---------- Nectar turret ("turret1") ----------
    // Turret angle (left = positive, increasing order) -> servo position.
    // PLACEHOLDERS copied from pollen: remeasure these with the calibrate OpMode.
    private static final double[] NECTAR_ANGLE = {  -90,     0,     90 };
    private static final double[] NECTAR_POS   = { 0.800, 0.518,  0.230 };
    private static final double NECTAR_POS_MIN = 0.0, NECTAR_POS_MAX = 1.0;
    private static final double NECTAR_OFFSET_X = 4.925551181, NECTAR_OFFSET_Y = 0; // forward = +X, left = +Y, inches
    private static final double NECTAR_CABLE_LIMIT_DEG = 90; // max twist from forward; use 90 to hold strictly to +/-90

    // ---------- Pollen turret ("turret2") ----------
    private static final double[] POLLEN_ANGLE = {  -90,     0,     90 };
    private static final double[] POLLEN_POS   = { 0.800, 0.518,  0.230 };
    private static final double POLLEN_POS_MIN = 0.0, POLLEN_POS_MAX = 1.0;
    private static final double POLLEN_OFFSET_X = -4.759488189, POLLEN_OFFSET_Y = 0;
    private static final double POLLEN_CABLE_LIMIT_DEG = 90;

    private static class Mount {
        private final ServoImplEx servo;
        private final double[] ang, pos;
        private final double posMin, posMax, offX, offY;
        final double minDeg, maxDeg; // reachable window: servo reach, limited by the cable limit
        double rawDeg = 0;
        double desired = START_ANGLE_DEG;
        double smooth = START_ANGLE_DEG;
        double cmd = START_ANGLE_DEG;   // what we last sent
        double lastPos = -1;
        boolean outOfReach = false;

        Mount(ServoImplEx servo, double[] ang, double[] pos, double posMin, double posMax,
              double offX, double offY, double cableLimitDeg) {
            this.servo = servo;
            this.ang = ang;
            this.pos = pos;
            this.posMin = posMin;
            this.posMax = posMax;
            this.offX = offX;
            this.offY = offY;

            double a = posToAngle(posMax), b = posToAngle(posMin);
            minDeg = Math.max(-cableLimitDeg, Math.min(a, b));
            maxDeg = Math.min(cableLimitDeg, Math.max(a, b));

            jumpTo(START_ANGLE_DEG);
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

        /** Turn the wanted angle into one inside the window. If none fits, park on the nearest end. */
        double fit(double raw) {
            double d = wrapDeg(raw);
            for (int k = -1; k <= 1; k++) {
                double c = d + 360.0 * k;
                if (c >= minDeg && c <= maxDeg) { outOfReach = false; return c; }
            }
            outOfReach = true;
            double toMax = Math.abs(wrapDeg(d - maxDeg));
            double toMin = Math.abs(wrapDeg(d - minDeg));
            if (Math.abs(toMax - toMin) < GAP_HYSTERESIS_DEG) {
                return (Math.abs(cmd - maxDeg) < Math.abs(cmd - minDeg)) ? maxDeg : minDeg;
            }
            return toMax < toMin ? maxDeg : minDeg;
        }

        void aim(double x, double y, double headingRad, double tx, double ty, double dt) {
            double px = x + offX * Math.cos(headingRad) - offY * Math.sin(headingRad);
            double py = y + offX * Math.sin(headingRad) + offY * Math.cos(headingRad);

            double toTarget = Math.atan2(ty - py, tx - px);
            goTo(Math.toDegrees(angleWrap(toTarget - headingRad)) + AIM_TRIM_DEG, dt); // same formula as the auto-rotate code
        }

        /** Move toward a wanted turret angle (0 = forward, + = left) with the same smoothing and speed limit. */
        void goTo(double wantedDeg, double dt) {
            rawDeg = wantedDeg;
            desired = fit(rawDeg);

            if (dt <= 0) { smooth = desired; cmd = desired; }
            else {
                smooth += (1 - Math.exp(-dt / SMOOTH_TAU_SEC)) * (desired - smooth);
                double maxStep = MAX_SPEED_DEG_PER_SEC * dt;
                cmd += Range.clip(smooth - cmd, -maxStep, maxStep);
            }
            write(cmd);
        }

        void jumpTo(double deg) {
            desired = smooth = cmd = deg;
            write(deg);
        }

        void write(double deg) {
            double p = Range.clip(angleToPos(deg), posMin, posMax);
            if (Math.abs(p - lastPos) < WRITE_THRESHOLD) return;
            servo.setPosition(p);
            lastPos = p;
        }
    }

    private final Mount nectar, pollen;
    private double targetX = 85, targetY = 58;
    private double lastTime = 0;
    private boolean hasTime = false;

    public turretodo(HardwareMap hw) {
        ServoImplEx s1 = hw.get(ServoImplEx.class, "turret1");
        ServoImplEx s2 = hw.get(ServoImplEx.class, "turret2");
        s1.setPwmRange(new PwmControl.PwmRange(PWM_MIN_US, PWM_MAX_US));
        s2.setPwmRange(new PwmControl.PwmRange(PWM_MIN_US, PWM_MAX_US));

        nectar = new Mount(s1, NECTAR_ANGLE, NECTAR_POS, NECTAR_POS_MIN, NECTAR_POS_MAX,
                NECTAR_OFFSET_X, NECTAR_OFFSET_Y, NECTAR_CABLE_LIMIT_DEG);
        pollen = new Mount(s2, POLLEN_ANGLE, POLLEN_POS, POLLEN_POS_MIN, POLLEN_POS_MAX,
                POLLEN_OFFSET_X, POLLEN_OFFSET_Y, POLLEN_CABLE_LIMIT_DEG);
    }

    /** Change the point both turrets face (inches). */
    public void setTarget(double x, double y) {
        targetX = x;
        targetY = y;
    }

    /** Call every loop with the robot pose (x, y in inches, heading in radians). */
    private double tickDt() {
        double now = System.nanoTime() / 1e9;
        double dt = hasTime ? Range.clip(now - lastTime, 0.0, 0.1) : 0;
        lastTime = now;
        hasTime = true;
        return dt;
    }

    /** Tracking: call every loop with the robot pose (x, y in inches, heading in radians). */
    public void update(double x, double y, double headingRad) {
        double dt = tickDt();
        nectar.aim(x, y, headingRad, targetX, targetY, dt);
        pollen.aim(x, y, headingRad, targetX, targetY, dt);
    }

    /** Not tracking: go to a set angle relative to the robot front (0 = forward, + = left). Call every loop instead of update(). */
    public void hold(double deg) {
        double dt = tickDt();
        nectar.goTo(deg, dt);
        pollen.goTo(deg, dt);
    }

    public double getTargetX() { return targetX; }
    public double getTargetY() { return targetY; }

    /** Fixed angle relative to the robot front (0 = forward, + = left), for both turrets. Jumps immediately. */
    public void setAngle(double deg) {
        nectar.jumpTo(nectar.fit(deg));
        pollen.jumpTo(pollen.fit(deg));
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

    public double getNectarWanted()      { return nectar.rawDeg; }
    public double getNectarAngle()       { return nectar.cmd; }
    public boolean isNectarOutOfReach()  { return nectar.outOfReach; }
    public double getNectarMin()         { return nectar.minDeg; }
    public double getNectarMax()         { return nectar.maxDeg; }

    public double getPollenWanted()      { return pollen.rawDeg; }
    public double getPollenAngle()       { return pollen.cmd; }
    public boolean isPollenOutOfReach()  { return pollen.outOfReach; }
    public double getPollenMin()         { return pollen.minDeg; }
    public double getPollenMax()         { return pollen.maxDeg; }
}