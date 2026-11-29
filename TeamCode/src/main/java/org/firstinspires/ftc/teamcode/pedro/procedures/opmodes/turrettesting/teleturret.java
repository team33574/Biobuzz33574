package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.turrettesting;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "turret tracking testing")
public class teleturret extends OpMode {
    private Follower follower;
    private turrettrackingpedro turret;

    private final Pose startPose = new Pose(83, 24, Math.toRadians(90));

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose); // set in init so a bump before Start doesn't matter as much
        turret = new turrettrackingpedro(hardwareMap);
        turret.setTarget(85, 58); // change this point any time with turret.setTarget(x, y)
    }

    @Override
    public void loop() {
        follower.manual(-gamepad1.left_stick_y, -gamepad1.left_stick_x, gamepad1.right_stick_x);

        if (gamepad1.startWasPressed()) follower.setPose(startPose);

        follower.update();
        Pose p = follower.pose();
        turret.update(p.x(), p.y(), p.heading());

        telemetry.addData("Robot X", "%.2f", p.x());
        telemetry.addData("Robot Y", "%.2f", p.y());
        telemetry.addData("Robot Heading (deg)", "%.1f", Math.toDegrees(p.heading()));
        telemetry.addData("Wanted angle (deg)", "%.1f", turret.getRawDeg());
        telemetry.addData("Reachable window", "%.0f to %.0f", turret.getMinDeg(), turret.getMaxDeg());
        telemetry.addData("Commanded angle", "%.1f", turret.getAngle());
        telemetry.addData("Servo pos", "%.3f", turret.getPos());

        telemetry.update();
    }
}