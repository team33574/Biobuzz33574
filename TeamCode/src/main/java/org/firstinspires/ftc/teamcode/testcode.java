package org.firstinspires.ftc.teamcode;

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
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;
import static com.pedropathing.ivy.Scheduler.schedule;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.procedures.Runmotorfortime;

@Autonomous(name = "pedroivytest", group = "Autonomous")
public class testcode extends LinearOpMode {

    private Follower follower;
    private DcMotor pollenshooter;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(57.3606, 129.5449, 90);
    private final Pose shoot1 = poseFactory.of(69.6162, 31.9027, 90);
    private final Pose point2 = poseFactory.of(83.5465, 128.7468, 90);


    // Autonomous routine
/*
    public static Command runfortime(DcMotor motor, double targetpower, double durationSeconds){
        ElapsedTime timer = new ElapsedTime();;
        return Command.build()
                .setStart(() -> {
                    timer.reset();
                    motor.setPower(targetpower);
                })
                .setExecute(() -> {
                    motor.setPower(targetpower);
                })
                .setDone(() -> {
                    return timer.seconds() >= durationSeconds;
                })
                .setEnd(endCondition -> motor.setPower(0))
                .requiring(motor);
    }*/
    public Command autoRoutine() {
        return sequential(
                follow(follower, shoot1()),
                new Runmotorfortime(pollenshooter,0.8,3),
                follow(follower, path2())
        );
    }

    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        pollenshooter = hardwareMap.get(DcMotor.class, "s1");
        pollenshooter.setDirection(DcMotor.Direction.REVERSE);
        follower.setPose(start);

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

    public Path shoot1() {
        return Paths.line(start, shoot1).linear(start, shoot1);
    }

    public Path path2() {
        return Paths.line(shoot1, start).tangent();
    }
}
