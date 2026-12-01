package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.turrettesting; // match your folder

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.turrettesting.turretodo;

@TeleOp(name = "TeleOp Turret Odo")
public class teleTurretOdo extends OpMode {
    private Follower follower;
    private turretodo turret;
    private DcMotor pollenshooter;
    private DcMotor nectarshooter;

    // Set this to the way the robot really faces at the start (0 = +X, 90 = +Y, counterclockwise positive)
    private static final double START_HEADING_DEG = -90;
    private final Pose startPose = new Pose(84, 130, Math.toRadians(START_HEADING_DEG));

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        pollenshooter = hardwareMap.get(DcMotor.class, "ps");
        nectarshooter = hardwareMap.get(DcMotor.class, "ns");
        pollenshooter.setDirection(DcMotor.Direction.FORWARD);
        nectarshooter.setDirection(DcMotor.Direction.FORWARD);

        turret = new turretodo(hardwareMap);
        turret.setTarget(84, 84);

        telemetry.setMsTransmissionInterval(100);
    }

    @Override
    public void loop() {
        follower.manual(-gamepad1.left_stick_y, -gamepad1.left_stick_x, gamepad1.right_stick_x);
        follower.update();

        if (gamepad1.right_trigger_pressed){
            pollenshooter.setPower(0.75);
            nectarshooter.setPower(0.75);
        } else {
            pollenshooter.setPower(0);
            nectarshooter.setPower(0);
        }

        Pose p = follower.pose();
        turret.update(p.x(), p.y(), p.heading());

        telemetry.addData("Robot X", "%.1f", p.x());
        telemetry.addData("Robot Y", "%.1f", p.y());
        telemetry.addData("Robot Heading (deg)", "%.1f", Math.toDegrees(p.heading()));
        telemetry.addData("Nectar wanted / angle", "%.1f / %.1f  (window %.0f to %.0f)  out=%b",
                turret.getNectarWanted(), turret.getNectarAngle(),
                turret.getNectarMin(), turret.getNectarMax(), turret.isNectarOutOfReach());
        telemetry.addData("Pollen wanted / angle", "%.1f / %.1f  (window %.0f to %.0f)  out=%b",
                turret.getPollenWanted(), turret.getPollenAngle(),
                turret.getPollenMin(), turret.getPollenMax(), turret.isPollenOutOfReach());
        telemetry.addData("Dist to target", "%.1f", Math.hypot(85 - p.x(), 58 - p.y()));
        telemetry.addData("Pose", "x=%.1f  y=%.1f  h=%.1f", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addData("Dist to target", "%.1f", Math.hypot(85 - p.x(), 58 - p.y()));
        telemetry.addData("Pose", "x=%.1f  y=%.1f  h=%.1f", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addData("Pollen wanted / angle", "%.1f / %.1f  out=%b",
                turret.getPollenWanted(), turret.getPollenAngle(), turret.isPollenOutOfReach());
        telemetry.addData("Nectar wanted / angle", "%.1f / %.1f  out=%b",
                turret.getNectarWanted(), turret.getNectarAngle(), turret.isNectarOutOfReach());
    }
}