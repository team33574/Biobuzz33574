package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.auto;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import static com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.REVERSE;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.auto.pedrocommands.PoseStorage;
import org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.auto.pedrocommands.flowerintakecommand;
import org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.auto.pedrocommands.shootandgatecommandnewpidf;
import org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.turrettesting.turretodo;

@Autonomous(name = "blue auto ryken", group = "Autonomous")
public class autoblueryken extends LinearOpMode {

    private Follower follower;
    private DcMotor intake;
    private DcMotor transfer;
    private final PoseFactory poseFactory = PoseFactory.degrees();
    private shootandgatecommandnewpidf shooter;
    private turretodo turret;
    private flowerintakecommand flowerintake;
    public autobluerykenposes autoposes = new autobluerykenposes();
    public Command autoRoutine() {
        return sequential(
                shooter.closeGate(),
                flowerintake.raiseRamp(),
                instant(() -> turret.setAngle(0)),

                follow(follower, autoposes.shoot1()),
                    shooter.shoot(),
                    transferOn(),
                    intakeOn(),
                    waitMs(2500),
                    shooter.stopShooter(),
                    transferOff(),
                    intakeOff(),
                follow(follower, autoposes.flowerpickup1()),
                    flowerintake.lowerRamp(),
                    waitMs(500),
                    transferOn(),
                    intakeOn(),
                follow(follower, autoposes.flowerintake1()),
                    waitMs(3500),
                    intakeOff(),
                    transferOff(),
                follow(follower, autoposes.shoot2()),
                    flowerintake.raiseRamp(),
                    shooter.shoot(),
                    transferOn(),
                    intakeOn(),
                    waitMs(2500),
                    shooter.stopShooter(),
                    intakeOff(),
                    transferOff(),
                follow(follower, autoposes.flower2()),
                    flowerintake.lowerRamp(),
                    waitMs(500),
                    transferOn(),
                    intakeOn(),
                follow(follower, autoposes.flowerintake2()),
                    waitMs(3500),
                follow(follower, autoposes.shoot3()),
                    flowerintake.raiseRamp(),
                    shooter.shoot(),
                    transferOn(),
                    intakeOn(),
                    waitMs(2500),
                    shooter.stopShooter(),
                    intakeOff(),
                    transferOff(),
                follow(follower, autoposes.park())
        );
    }
    private Command intakeOn() {
        return instant(() -> intake.setPower(-1));
    }
    private Command intakeOff() {
        return instant(() -> intake.setPower(0));
    }
    private Command transferOn() {
        return instant(() -> transfer.setPower(1));
    }
    private Command transferOff() {
        return instant(() -> transfer.setPower(0));
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(autoposes.bluestartpose);
        shooter = new shootandgatecommandnewpidf(hardwareMap);
        flowerintake = new flowerintakecommand(hardwareMap);
        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setDirection(REVERSE);
        transfer = hardwareMap.get(DcMotor.class,"transfer");
        transfer.setDirection(REVERSE);

        follower.update();
        PoseStorage.lastPose = follower.pose();

        shooter.closeGateNow();
        flowerintake.raiseNow();

        turret = new turretodo(hardwareMap);
        turret.setAngle(-90);

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            shooter.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }
}
