package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.teleop.shooters;

import static com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.FORWARD;
import static com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.REVERSE;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

@Config
@TeleOp(name = "nectar shooter pidf tuning")
public class nectarshooterpidftuning extends LinearOpMode {

    // ----- Tunable live from FTC Dashboard -----
    public static double kP = 0.00115;
    public static double kI = 0.00000;
    public static double kD = 0.00000;
    public static double kF = 0.000423365;
    public static double HIGH_GOAL_VELOCITY = 1750;
    public static double READY_TOL = 25;

    private DcMotor intake;
    private DcMotor transfer;
    private DcMotorEx nectarshooter;
    private VoltageSensor batteryVoltageSensor;

    private final ElapsedTime loopTimer = new ElapsedTime();
    private final ElapsedTime spinUpTimer = new ElapsedTime();

    private double targetVelocity = 0.0;
    private double integralSum = 0.0;
    private double lastError = 0.0;
    private boolean isSpinningUp = false;
    private double lastSpinUpTime = 0.0;

    @Override
    public void runOpMode() {
        FtcDashboard dashboard = FtcDashboard.getInstance();
        telemetry = new MultipleTelemetry(telemetry, dashboard.getTelemetry());

        nectarshooter = hardwareMap.get(DcMotorEx.class, "nectarshooter");
        nectarshooter.setDirection(FORWARD);
        batteryVoltageSensor = hardwareMap.voltageSensor.iterator().next();

        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setDirection(REVERSE);

        transfer = hardwareMap.get(DcMotor.class, "transfer");
        transfer.setDirection(REVERSE);

        nectarshooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        nectarshooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        waitForStart();
        loopTimer.reset();

        while (opModeIsActive()) {
            double loopTimeMs = loopTimer.milliseconds();
            loopTimer.reset();

            // ----- Intake / transfer (gamepad1) -----
            if (gamepad1.a) {
                intake.setPower(1.0);
                transfer.setPower(-1.0);
            } else {
                intake.setPower(gamepad1.left_trigger > 0.1 ? -1.0 : 0);
                transfer.setPower(gamepad1.left_bumper ? 1.0 : 0);
            }

            // ----- Shooter target: hold right trigger to shoot -----
            double previousTarget = targetVelocity;
            targetVelocity = (gamepad1.right_trigger > 0.1) ? HIGH_GOAL_VELOCITY : 0.0;

            // start of spin-up
            if (targetVelocity > 0 && previousTarget == 0) {
                spinUpTimer.reset();
                isSpinningUp = true;
            }

            double currentVel = nectarshooter.getVelocity();
            double error = targetVelocity - currentVel;

            // record spin-up time when target speed is reached
            if (isSpinningUp && targetVelocity > 0 && currentVel >= targetVelocity) {
                lastSpinUpTime = spinUpTimer.seconds();
                isSpinningUp = false;
            }

            if (targetVelocity == 0.0) {
                nectarshooter.setPower(0.0);
                integralSum = 0.0;
                lastError = 0.0;
                isSpinningUp = false;
                loopTimer.reset();
            } else {
                updateFlywheelPIDF(targetVelocity, currentVel, error);

                // open the gate once up to speed, stay open while trigger is held
                if (Math.abs(error) < READY_TOL) {
                    gamepad1.rumble(300); // buzz once when it opens
                }
            }

            // ----- Telemetry -----

            telemetry.addData("Loop Time (ms)", "%.2f", loopTimeMs);
            telemetry.addData("Loop Hz", "%.1f", 1000.0 / Math.max(loopTimeMs, 0.001));
            // Pure numbers -> graphed in FTC Dashboard
            telemetry.addData("Target Velocity", Math.round(targetVelocity * 1000.0) / 1000.0);
            telemetry.addData("Current Velocity", Math.round(currentVel * 1000.0) / 1000.0);
            telemetry.addData("Error", Math.round(error * 1000.0) / 1000.0);
            telemetry.addData("Motor Power", Math.round(nectarshooter.getPower() * 1000.0) / 1000.0);

            // Strings -> shown in the telemetry box only (not graphed)
            double displaySpinUp = isSpinningUp ? spinUpTimer.seconds() : lastSpinUpTime;
            telemetry.addData("Spin-Up Time", "%.3f s", displaySpinUp);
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
        nectarshooter.setPower(power);
        lastError = error;
    }
}