package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.teleop.shooters;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

@Config
@TeleOp(name = "pollen shooter pidf tuning")
public class pollenshooterpidftuning extends LinearOpMode {

    public static double kP = 0;
    public static double kI = 0.00000;
    public static double kD = 0.00000;
    public static double kF = 0.000406;

    public static double HIGH_GOAL_VELOCITY = 1379;

    private DcMotorEx pollenshooter;
    private VoltageSensor batteryVoltageSensor;
    private ElapsedTime loopTimer = new ElapsedTime();
    private ElapsedTime spinUpTimer = new ElapsedTime();

    private double targetVelocity = 0.0;
    private double integralSum = 0.0;
    private double lastError = 0.0;
    private boolean isSpinningUp = false;
    private double lastSpinUpTime = 0.0;

    private final double[] stepSizes = {0.001, 0.0001, 0.00001};
    private int stepIndex = 1; // Starts at 0.0001

    private boolean lastUp, lastDown, lastLeft, lastRight, lastA, lastB, lastRB, lastLB;

    @Override
    public void runOpMode() {
        FtcDashboard dashboard = FtcDashboard.getInstance();
        telemetry = new MultipleTelemetry(telemetry, dashboard.getTelemetry());

        pollenshooter = hardwareMap.get(DcMotorEx.class, "pollenshooter");
        batteryVoltageSensor = hardwareMap.voltageSensor.iterator().next();

        pollenshooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        pollenshooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        waitForStart();
        loopTimer.reset();

        while (opModeIsActive()) {
            // Change step size with Bumpers (RB = finer, LB = coarser)
            if (gamepad1.right_bumper && !lastRB) {
                stepIndex = (stepIndex + 1) % stepSizes.length;
            }
            if (gamepad1.left_bumper && !lastLB) {
                stepIndex = (stepIndex - 1 + stepSizes.length) % stepSizes.length;
            }
            double step = stepSizes[stepIndex];

            // Adjust gains by current step size
            if (gamepad1.dpad_up && !lastUp) kF += step;
            if (gamepad1.dpad_down && !lastDown) kF = Math.max(0.0, kF - step);
            if (gamepad1.dpad_right && !lastRight) kP += step;
            if (gamepad1.dpad_left && !lastLeft) kP = Math.max(0.0, kP - step);
            if (gamepad1.a && !lastA) kD += step;
            if (gamepad1.b && !lastB) kD = Math.max(0.0, kD - step);

            lastUp = gamepad1.dpad_up;
            lastDown = gamepad1.dpad_down;
            lastLeft = gamepad1.dpad_left;
            lastRight = gamepad1.dpad_right;
            lastA = gamepad1.a;
            lastB = gamepad1.b;
            lastRB = gamepad1.right_bumper;
            lastLB = gamepad1.left_bumper;

            double previousTarget = targetVelocity;
            targetVelocity = (gamepad1.right_trigger > 0.1) ? HIGH_GOAL_VELOCITY : 0.0;

            // Start timer the instant the trigger is pressed
            if (targetVelocity > 0 && previousTarget == 0) {
                spinUpTimer.reset();
                isSpinningUp = true;
            }

            double currentVel = pollenshooter.getVelocity();
            double error = targetVelocity - currentVel;

            // Stop timer once current velocity reaches target velocity
            if (isSpinningUp && targetVelocity > 0 && currentVel >= targetVelocity) {
                lastSpinUpTime = spinUpTimer.seconds();
                isSpinningUp = false;
            }

            if (targetVelocity == 0.0) {
                pollenshooter.setPower(0.0);
                integralSum = 0.0;
                lastError = 0.0;
                isSpinningUp = false;
                loopTimer.reset();
            } else {
                updateFlywheelPIDF(targetVelocity, currentVel, error);
            }

            // Pure numbers -> graphed in FTC Dashboard
            telemetry.addData("Target Velocity", Math.round(targetVelocity * 1000.0) / 1000.0);
            telemetry.addData("Current Velocity", Math.round(currentVel * 1000.0) / 1000.0);
            telemetry.addData("Error", Math.round(error * 1000.0) / 1000.0);
            telemetry.addData("Motor Power", Math.round(pollenshooter.getPower() * 1000.0) / 1000.0);

            // Formatted as String with " s" -> shown in Telemetry box ONLY (excluded from Graph!)
            double displaySpinUp = isSpinningUp ? spinUpTimer.seconds() : lastSpinUpTime;
            telemetry.addData("Spin-Up Time", "%.3f s", displaySpinUp);

            telemetry.addData("Step Size", step);
            telemetry.addData("Live kF", kF);
            telemetry.addData("Live kP", kP);
            telemetry.addData("Live kD", kD);
            telemetry.update();
        }
    }

    private void updateFlywheelPIDF(double target, double currentVelocity, double error) {
        double deltaTime = loopTimer.seconds();
        loopTimer.reset();
        if (deltaTime <= 0.0001) deltaTime = 0.001;

        double p = kP * error;
        integralSum += error * deltaTime;
        double i = kI * integralSum;
        double derivative = (error - lastError) / deltaTime;
        double d = kD * derivative;
        double f = kF * target;

        double voltage = batteryVoltageSensor.getVoltage();
        if (voltage <= 1.0) voltage = 12.0;

        double power = (p + i + d + f) * (12.0 / voltage);
        pollenshooter.setPower(power);
        lastError = error;
    }
}
