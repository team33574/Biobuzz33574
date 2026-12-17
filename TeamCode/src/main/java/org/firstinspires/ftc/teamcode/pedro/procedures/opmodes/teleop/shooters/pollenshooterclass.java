package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.teleop.shooters;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

@Config
public class pollenshooterclass {

    // ---------- Flywheel ----------
    public static double kP = 0.02173;
    public static double kI = 0.00000;
    public static double kD = 0.00000;
    public static double kF = 0.00044365;
    public static double HIGH_GOAL_VELOCITY = 1390;
    public static double READY_TOL = 25;
    public double getVoltage() { return cachedVoltage; }

    // ---------- Gate ----------
    public static double GATE_OPEN_POS = 0.3;
    public static double GATE_CLOSED_POS = 0.06;
    public static double SPINUP_TIMEOUT_S = 2; // give up waiting for speed after this long

    private final DcMotorEx motor;
    private final Servo gate;
    private final VoltageSensor batteryVoltageSensor;
    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime voltageTimer = new ElapsedTime();
    private final ElapsedTime timeoutTimer = new ElapsedTime();

    private double targetVelocity = 0.0;
    private double cachedVelocity = 0.0;
    private double cachedVoltage = 12.0;
    private double lastPower = Double.NaN;
    private double integralSum = 0.0;
    private double lastError = 0.0;

    public pollenshooterclass(HardwareMap hardwareMap) {
        motor = hardwareMap.get(DcMotorEx.class, "pollenshooter");
        batteryVoltageSensor = hardwareMap.voltageSensor.iterator().next();

        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        gate = hardwareMap.get(Servo.class, "gate");
        gate.setPosition(GATE_CLOSED_POS);

        cachedVoltage = batteryVoltageSensor.getVoltage();
        loopTimer.reset();
        voltageTimer.reset();
    }

    public void spinUpNow() { targetVelocity = HIGH_GOAL_VELOCITY; }
    public void setTargetVelocity(double velocity) { targetVelocity = velocity; }
    public void stopNow() { targetVelocity = 0.0; }

    public void openGateNow()  { gate.setPosition(GATE_OPEN_POS); }
    public void closeGateNow() { gate.setPosition(GATE_CLOSED_POS); }

    public void update() {
        // 1. Only send 0.0 power once when stopping
        if (targetVelocity == 0.0) {
            setMotorPower(0.0);
            cachedVelocity = 0.0;
            integralSum = 0.0;
            lastError = 0.0;
            loopTimer.reset();
            return;
        }

        // 2. Read velocity once per loop and store it for isAtSpeed() & telemetry
        cachedVelocity = motor.getVelocity();
        double error = targetVelocity - cachedVelocity;

        double deltaTime = loopTimer.seconds();
        loopTimer.reset();
        if (deltaTime <= 0.0001) deltaTime = 0.001;

        double p = kP * error;
        integralSum += error * deltaTime;
        double i = kI * integralSum;
        double derivative = (error - lastError) / deltaTime;
        double d = kD * derivative;
        double f = kF * targetVelocity;

        // 3. Refresh battery voltage only 4 times/sec instead of every loop
        if (voltageTimer.milliseconds() >= 250) {
            double v = batteryVoltageSensor.getVoltage();
            if (v > 1.0) cachedVoltage = v;
            voltageTimer.reset();
        }

        double u = Range.clip(p + i + d + f, -1.0, 1.0);
        double power = Range.clip(u * (12.0 / cachedVoltage), -1.0, 1.0);
        setMotorPower(power);
        lastError = error;
    }

    private void setMotorPower(double power) {
        // Avoid redundant USB/RS485 writes if power hasn't meaningfully changed
        if (Double.isNaN(lastPower) || Math.abs(power - lastPower) > 1e-4) {
            motor.setPower(power);
            lastPower = power;
        }
    }

    public Command spinUp() {
        return instant(() -> spinUpNow());
    }

    public Command stopFlywheel() {
        return instant(() -> stopNow());
    }

    public Command openGate() {
        return instant(() -> openGateNow());
    }

    public Command closeGate() {
        return instant(() -> closeGateNow());
    }

    public Command stopShooter() {
        return sequential(closeGate(), stopFlywheel());
    }

    public Command waitForSpeed() {
        return Command.build()
                .setStart(() -> timeoutTimer.reset())
                .setDone(() -> isAtSpeed() || timeoutTimer.seconds() > SPINUP_TIMEOUT_S);
    }

    public Command shoot() {
        return sequential(
                spinUp(),
                waitForSpeed(),
                openGate()
        );
    }

    public boolean isAtSpeed() {
        return targetVelocity > 0 && Math.abs(targetVelocity - cachedVelocity) < READY_TOL;
    }

    public boolean isSpinning() { return targetVelocity > 0; }
    public double getVelocity() { return cachedVelocity; }
    public double getTargetVelocity() { return targetVelocity; }
    public double getPower() { return Double.isNaN(lastPower) ? 0.0 : lastPower; }
}