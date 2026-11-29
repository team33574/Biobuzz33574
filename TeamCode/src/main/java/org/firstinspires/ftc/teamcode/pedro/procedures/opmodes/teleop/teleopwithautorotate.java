package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.teleop;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "TeleOp Biobuzz 33574")
public class teleopwithautorotate extends OpMode {
    private Follower follower;

    private final Pose startPose = new Pose(83, 24, Math.toRadians(90));

    // Point to face (inches)
    private final double targetX = 85, targetY = 58;

    // Heading PD (radians in)
    private double kP = 2.0, kD = 0.15;                       // was 1.0 / 0.05
    private final double tolerance = Math.toRadians(2.5);     // was 1.5
    private final double maxTurn = 1.0;                       // was 0.5
    private final double minTurn = 0.10;                      // floor so it doesn't creep
    private double lastError = 0, lastTime = 0, filteredD = 0;

    private final double TURN_SIGN = 1;
    private final boolean fieldCentric = false;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        telemetry.addLine("Place robot at (83, 24) facing 90 deg, then press Start");
        telemetry.update();
    }

    @Override
    public void start() {
        follower.setPose(startPose);
        follower.update();
        lastTime = getRuntime();
    }

    @Override
    public void loop() {
        double forward = -gamepad1.left_stick_y;
        double lateral = -gamepad1.left_stick_x;
        double turn = gamepad1.right_stick_x;

        boolean autoAim = gamepad1.left_trigger > 0.3;
        if (autoAim) {
            turn = TURN_SIGN * turnToPoint(follower.pose(), targetX, targetY);
        } else {
            lastError = 0;
            filteredD = 0;
            lastTime = getRuntime();
        }

        if (fieldCentric) {
            DrivePowers powers = ManualDrive.fieldCentric(
                    forward, lateral, turn, follower.pose().heading());
            follower.manual(powers);
        } else {
            follower.manual(forward, lateral, turn);
        }

        if (gamepad1.startWasPressed()) {
            follower.setPose(startPose);
        }

        // Tuning: D-pad L/R = kP, U/D = kD
        if (gamepad1.dpadLeftWasPressed())  kP = Math.max(0, kP - 0.1);
        if (gamepad1.dpadRightWasPressed()) kP += 0.1;
        if (gamepad1.dpadUpWasPressed())    kD += 0.01;
        if (gamepad1.dpadDownWasPressed())  kD = Math.max(0, kD - 0.01);

        follower.update();

        Pose robotPose = follower.pose();
        double desiredDeg = Math.toDegrees(
                Math.atan2(targetY - robotPose.y(), targetX - robotPose.x()));

        telemetry.addData("Auto aim", autoAim);
        telemetry.addData("Robot X", "%.2f", robotPose.x());
        telemetry.addData("Robot Y", "%.2f", robotPose.y());
        telemetry.addData("Robot Heading (deg)", "%.1f", Math.toDegrees(robotPose.heading()));
        telemetry.addData("Desired Heading (deg)", "%.1f", desiredDeg);
        telemetry.addData("kP (D-pad L/R)", "%.2f", kP);
        telemetry.addData("kD (D-pad U/D)", "%.3f", kD);
        telemetry.update();
    }

    private double turnToPoint(Pose pose, double tx, double ty) {
        double desired = Math.atan2(ty - pose.y(), tx - pose.x());
        double error = angleWrap(desired - pose.heading());

        double now = getRuntime();
        double dT = now - lastTime;
        double rawD = (dT > 0.001) ? (error - lastError) / dT : 0;
        filteredD = 0.7 * filteredD + 0.3 * rawD; // smooths the derivative so a bigger kD doesn't jitter
        lastError = error;
        lastTime = now;

        if (Math.abs(error) < tolerance) return 0;

        double out = error * kP + filteredD * kD;
        if (Math.abs(out) < minTurn) out = Math.copySign(minTurn, error);
        return Range.clip(out, -maxTurn, maxTurn);
    }

    private double angleWrap(double a) {
        while (a > Math.PI)  a -= 2 * Math.PI;
        while (a < -Math.PI) a += 2 * Math.PI;
        return a;
    }
}