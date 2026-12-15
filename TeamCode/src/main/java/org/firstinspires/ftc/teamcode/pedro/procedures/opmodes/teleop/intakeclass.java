package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.teleop;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

@Config
public class intakeclass {

    public static double kP = 0;
    public static double kI = 0.00000;
    public static double kD = 0.00000;
    public static double kF = 0.005;
    public static double HIGH_GOAL_VELOCITY = -1500;
    public static double READY_TOL = 25;

    private final DcMotorEx motor;
    private final VoltageSensor batteryVoltageSensor;
    private final Telemetry telemetry;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime voltageTimer = new ElapsedTime();

    private double targetVelocity = 0.0;
    private double cachedVelocity = 0.0;
    private double cachedVoltage = 12.0;
    private double lastPower = Double.NaN;
    private double integralSum = 0.0;
    private double lastError = 0.0;

    // Constructor with Telemetry (automatically sends graphable data to Dashboard)
    public intakeclass(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        motor = hardwareMap.get(DcMotorEx.class, "intake");
        motor.setDirection(DcMotorSimple.Direction.REVERSE);
        batteryVoltageSensor = hardwareMap.voltageSensor.iterator().next();

        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        cachedVoltage = batteryVoltageSensor.getVoltage();
        loopTimer.reset();
        voltageTimer.reset();
    }

    // Fallback constructor if you don't pass telemetry
    public intakeclass(HardwareMap hardwareMap) {
        this(hardwareMap, null);
    }

    public void spinUp() { targetVelocity = HIGH_GOAL_VELOCITY; }
    public void reverse() { targetVelocity = -HIGH_GOAL_VELOCITY; }
    public void setTargetVelocity(double velocity) { targetVelocity = velocity; }
    public void stop() { targetVelocity = 0.0; }

    public void update() {
        // Refresh battery voltage 4 times/sec even while stopped
        if (voltageTimer.milliseconds() >= 250) {
            double v = batteryVoltageSensor.getVoltage();
            if (v > 1.0) cachedVoltage = v;
            voltageTimer.reset();
        }

        double error = 0.0;

        // 1. Only send 0.0 power once when stopping
        if (targetVelocity == 0.0) {
            setMotorPower(0.0);
            cachedVelocity = 0.0;
            integralSum = 0.0;
            lastError = 0.0;
            loopTimer.reset();
        } else {
            // 2. Read velocity once per loop and store it for isAtSpeed() & telemetry
            cachedVelocity = motor.getVelocity();
            error = targetVelocity - cachedVelocity;

            double deltaTime = loopTimer.seconds();
            loopTimer.reset();
            if (deltaTime <= 0.0001) deltaTime = 0.001;

            double p = kP * error;
            integralSum += error * deltaTime;
            double i = kI * integralSum;
            double derivative = (error - lastError) / deltaTime;
            double d = kD * derivative;
            double f = kF * targetVelocity;

            double power = Range.clip((p + i + d + f) * (12.0 / cachedVoltage), -1.0, 1.0);
            setMotorPower(power);
            lastError = error;
        }

        // 3. Log pure numbers for FTC Dashboard graphing
        if (telemetry != null) {
            telemetry.addData("Intake Target", targetVelocity);
            telemetry.addData("Intake Current", cachedVelocity);
            telemetry.addData("Intake Error", error);
            telemetry.addData("Intake Voltage", cachedVoltage);
            telemetry.addData("Intake Amps", motor.getCurrent(CurrentUnit.AMPS));
        }
    }

    public void setMotorPower(double power) {
        // Avoid redundant USB/RS485 writes if power hasn't meaningfully changed
        if (Double.isNaN(lastPower) || Math.abs(power - lastPower) > 1e-4) {
            motor.setPower(power);
            lastPower = power;
        }
    }

    public boolean isAtSpeed() {
        return targetVelocity > 0 && Math.abs(targetVelocity - cachedVelocity) < READY_TOL;
    }

    public boolean isSpinning() { return targetVelocity > 0; }
    public double getVelocity() { return cachedVelocity; }
    public double getTargetVelocity() { return targetVelocity; }
    public double getVoltage() { return cachedVoltage; }
    public double getCurrentAmps() { return motor.getCurrent(CurrentUnit.AMPS); }
    public double getPower() { return Double.isNaN(lastPower) ? 0.0 : lastPower; }
}
