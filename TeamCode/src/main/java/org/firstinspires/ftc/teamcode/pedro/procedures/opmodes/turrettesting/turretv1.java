package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.turrettesting;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

public class turretv1 {
    private final Servo servoA, servoB;
    private final Limelight3A limelight;

    // ---------- Config (tune these) ----------
    private static final boolean REVERSE_SERVO_B = true; // true if the two servos fight each other
    private static final double SERVO_RANGE_DEG = 360;    // degrees that servo position 0..1 covers
    private static final double LIMIT_DEG = 180;          // +/-180 = 360 total travel
    private static final double SIGN = 1;                 // flip to -1 if it runs away from the target
    private static final double TRACK_GAIN = 0.6;         // fraction of tx corrected per new frame
    private static final double MAX_STEP_DEG = 8;         // max move per new frame
    private static final double DEADBAND_DEG = 0.5;       // locked when |error| is under this
    private static final double GOAL_TX = 0;              // aim offset if the shooter isn't centered

    private double centerPos = 0.5;   // servo position for turret straight forward
    private double angleDeg = 0;      // current commanded angle
    private double lastPos = -1;
    private double lastTimestamp = -1;
    private double lastError = 0;
    private boolean targetVisible = false;
    private boolean atLimit = false;

    public turretv1(HardwareMap hw) {
        servoA = hw.get(Servo.class, "turretA");
        servoB = hw.get(Servo.class, "turretB");
        if (REVERSE_SERVO_B) servoB.setDirection(Servo.Direction.REVERSE);

        limelight = hw.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);
        limelight.setPollRateHz(100);

        setAngle(0);
    }

    public void start() { limelight.start(); }
    public void stop()  { limelight.stop(); }

    /** Call every loop. Returns true when locked on. */
    public boolean track() {
        LLResult r = limelight.getLatestResult();
        targetVisible = r != null && r.isValid();
        if (!targetVisible) return false; // lost target: hold the last angle

        double error = r.getTx() - GOAL_TX;
        lastError = error;
        if (Math.abs(error) < DEADBAND_DEG) return true;

        // Only correct on a fresh frame so the same tx isn't applied repeatedly
        double ts = r.getTimestamp();
        if (ts != lastTimestamp) {
            lastTimestamp = ts;
            double step = Range.clip(error * TRACK_GAIN, -MAX_STEP_DEG, MAX_STEP_DEG);
            setAngle(angleDeg + SIGN * step);
        }
        return false;
    }

    /** Turret angle relative to forward, in degrees. Clamped to +/-LIMIT_DEG. */
    public void setAngle(double deg) {
        double clipped = Range.clip(deg, -LIMIT_DEG, LIMIT_DEG);
        atLimit = Math.abs(clipped - deg) > 1e-6;
        angleDeg = clipped;

        double pos = Range.clip(centerPos + angleDeg / SERVO_RANGE_DEG, 0.0, 1.0);
        if (Math.abs(pos - lastPos) < 0.001) return;
        servoA.setPosition(pos);
        servoB.setPosition(pos);
        lastPos = pos;
    }

    public void center() { setAngle(0); }

    public void trimCenter(double delta) {
        centerPos += delta;
        lastPos = -1; // force a write
        setAngle(angleDeg);
    }

    public double getAngle()      { return angleDeg; }
    public double getError()      { return lastError; }
    public boolean hasTarget()    { return targetVisible; }
    public boolean isAtLimit()    { return atLimit; }
    public double getCenterPos()  { return centerPos; }
}