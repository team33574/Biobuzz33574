package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.turrettesting;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Turret Hive Test")
public class turretHiveTest extends OpMode {
    private Follower follower;
    private turretodo turret;

    // ---------- Pose ----------
    private static final double START_HEADING_DEG = -90; // 0 = +X, 90 = +Y, counterclockwise positive
    private final Pose startPose = new Pose(84, 130, Math.toRadians(START_HEADING_DEG));

    // ---------- Hives (blue) ----------
    private static final double HIVE1_X = 83, HIVE1_Y = 90; // tracked when y is above the split
    private static final double HIVE2_X = 83, HIVE2_Y = 51; // tracked when y is below the split
    private static final double SPLIT_Y = 72;
    private static final double SWITCH_BAND = 2;            // switch to hive 2 below 70, back to hive 1 above 74
    private boolean hive1 = true;

    private void selectHive(double robotY) {
        if (hive1 && robotY < SPLIT_Y - SWITCH_BAND) hive1 = false;
        else if (!hive1 && robotY > SPLIT_Y + SWITCH_BAND) hive1 = true;
        turret.setTarget(hive1 ? HIVE1_X : HIVE2_X, hive1 ? HIVE1_Y : HIVE2_Y);
    }

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();

        turret = new turretodo(hardwareMap);
        hive1 = startPose.y() > SPLIT_Y;
        selectHive(startPose.y());

        telemetry.setMsTransmissionInterval(100);
    }

    @Override
    public void init_loop() {
        // Keep the turrets aimed during Init. The robot must be still, on the start pose.
        follower.update();
        Pose p = follower.pose();
        selectHive(p.y());
        turret.update(p.x(), p.y(), p.heading());
        showTelemetry(p);
    }

    @Override
    public void loop() {
        ManualDrive.driveOrHold(
                follower,
                -gamepad1.left_stick_y,
                gamepad1.left_stick_x,
                gamepad1.right_stick_x
        );

        // Hold A with the robot on the start pose to reset the pose
        if (gamepad1.a) follower.setPose(startPose);

        follower.update();

        Pose p = follower.pose();
        selectHive(p.y());
        turret.update(p.x(), p.y(), p.heading());
        showTelemetry(p);
    }

    private void showTelemetry(Pose p) {
        telemetry.addData("Pose", "x=%.1f  y=%.1f  h=%.1f", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addData("Tracking hive", hive1 ? "1 (83, 90)" : "2 (83, 51)");
        telemetry.addData("Dist to hive", "%.1f",
                Math.hypot(turret.getTargetX() - p.x(), turret.getTargetY() - p.y()));
        telemetry.addData("Nectar wanted / angle", "%.1f / %.1f  (window %.0f to %.0f)  out=%b",
                turret.getNectarWanted(), turret.getNectarAngle(),
                turret.getNectarMin(), turret.getNectarMax(), turret.isNectarOutOfReach());
        telemetry.addData("Pollen wanted / angle", "%.1f / %.1f  (window %.0f to %.0f)  out=%b",
                turret.getPollenWanted(), turret.getPollenAngle(),
                turret.getPollenMin(), turret.getPollenMax(), turret.isPollenOutOfReach());
        telemetry.update();
    }
}