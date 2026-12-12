package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.teleop.shooters;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

/**Usage:
   init:  shooter = new pollenshooterclass(hardwareMap);
   loop:  if (trigger) shooter.spinUp(); else shooter.stop();
          shooter.update();
 */
@Config
public class pollenshooterclass {

    // ----- Tuned values (still editable live from FTC Dashboard) -----
    public static double kP = 0.015;
    public static double kI = 0.00000;
    public static double kD = 0.00000;
    public static double kF = 0.0004125;
    public static double HIGH_GOAL_VELOCITY = 1390;
    public static double READY_TOL = 40;

    private final DcMotorEx motor;
    private final VoltageSensor batteryVoltageSensor;
    private final ElapsedTime loopTimer = new ElapsedTime();

    private double targetVelocity = 0.0;
    private double integralSum = 0.0;
    private double lastError = 0.0;

    public pollenshooterclass(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, "pollenshooter");
        batteryVoltageSensor = hardwareMap.voltageSensor.iterator().next();

        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        loopTimer.reset();
    }

    /*Spin to the default high goal velocity. */
    public void spinUp() {
        targetVelocity = HIGH_GOAL_VELOCITY;
    }

    /* Spin to a custom velocity (ticks/sec). */
    public void setTargetVelocity(double velocity) {
        targetVelocity = velocity;
    }

    /* Stop the shooter. */
    public void stop() {
        targetVelocity = 0.0;
    }

    /*  Runs the PIDF and sets motor power. */
    public void update() {
        if (targetVelocity == 0.0) {
            motor.setPower(0.0);
            integralSum = 0.0;
            lastError = 0.0;
            loopTimer.reset();
            return;
        }

        double currentVelocity = motor.getVelocity();
        double error = targetVelocity - currentVelocity;

        double deltaTime = loopTimer.seconds();
        loopTimer.reset();
        if (deltaTime <= 0.0001) deltaTime = 0.001;

        double p = kP * error;
        integralSum += error * deltaTime;
        double i = kI * integralSum;
        double derivative = (error - lastError) / deltaTime;
        double d = kD * derivative;
        double f = kF * targetVelocity;

        double voltage = batteryVoltageSensor.getVoltage();
        if (voltage <= 1.0) voltage = 12.0;

        double power = (p + i + d + f) * (12.0 / voltage);
        motor.setPower(power);
        lastError = error;
    }

    /* True when the flywheel is spinning and within READY_TOL of the target. */
    public boolean isAtSpeed() {
        return targetVelocity > 0 && Math.abs(targetVelocity - motor.getVelocity()) < READY_TOL;
    }

    public boolean isSpinning() { return targetVelocity > 0; }
    public double getVelocity() { return motor.getVelocity(); }
    public double getTargetVelocity() { return targetVelocity; }
    public double getPower() { return motor.getPower(); }
}