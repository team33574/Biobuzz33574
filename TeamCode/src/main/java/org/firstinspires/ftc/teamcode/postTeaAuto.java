/*package org.firstinspires.ftc.teamcode;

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
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.procedures.pedrocommands.shootandgatecommand;

@Autonomous(name = "postTeaAuto", group = "Autonomous")
public class AutoPath extends LinearOpMode {

    private Follower follower;

    private DcMotorEx pollenshooter;
    private DcMotorEx nectarshooter;
    private DcMotor transfer;
    private DcMotor intake;
    private shootandgatecommand shooters;
    private Servo pollengate;
    private Servo nectarturret;
    private Servo pollenturret;

    private Command intakeOn()    { return instant(() -> intake.setPower(1.0)); }
    private Command intakeOff()   { return instant(() -> intake.setPower(0)); }
    private Command transferOn()  { return instant(() -> transfer.setPower(1.0)); }
    private Command transferOff() { return instant(() -> transfer.setPower(0)); }

    private Command shoot() {
        return sequential(
                instant(() -> shooters.spinUp()),
                race(waitUntil(() -> shooters.isReady()), waitMs(2500)),  // spinup timke clip
                transferOn(),
                intakeOn(),
                waitMs(2000), //shoot time
                transferOff(),
                intakeOff(),
                instant(() -> shooters.spinDown())
        );
    }

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose shoot2 = poseFactory.of(55.332, 7.4095, 180);
    private final Pose start = poseFactory.of(8.4524, 7.0504, 90);
    private final Pose startControl1 = poseFactory.of(17.3024, 41.9511, 0);
    private final Pose shoot1Start = poseFactory.of(8.4524, 7.0504, 90);
    private final Pose shoot1 = poseFactory.of(58.635, 130.8375, 270);
    private final Pose shoot1Control1 = poseFactory.of(22.8186, 88.645, 0);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                shoot(),
                waitMs(1000),
                intakeOn(),
                transferOn(),
                follow(follower, start()),
                    waitMs(1000),
                    intakeOff(),
                    transferOff(),
                follow(follower, shoot1())
                    shoot()
        );
    }


    @Override
    public void init() {
        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        transfer = hardwareMap.get(DcMotor.class, "transfer");
        transfer.setDirection(DcMotorSimple.Direction.FORWARD);

    }


    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(shoot2);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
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

    public Path start() {
        return Paths.curve(shoot2, startControl1, start).linear(shoot2, start);
    }

    public Path shoot1() {
        return Paths.curve(shoot1Start, shoot1Control1, shoot1).linear(shoot1Start, shoot1);
    }
}*/
