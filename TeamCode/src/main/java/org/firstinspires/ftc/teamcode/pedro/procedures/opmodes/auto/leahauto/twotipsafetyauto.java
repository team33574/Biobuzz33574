package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.auto.leahauto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.teleop.shooters.shooterLUTs;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.auto.pedrocommands.PoseStorage;
import org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.auto.pedrocommands.flowerintakecommand;
import org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.teleop.intakeclass;
import org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.teleop.shooters.pollenshooterclass;
import org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.teleop.transferclass;
import org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.turrettesting.turretodo;

@Autonomous(name = "2 tip safety auto", group = "Autonomous")
public class twotipsafetyauto extends LinearOpMode {

    private Follower follower;
    private pollenshooterclass pollenshooter;
    private intakeclass intake;
    private transferclass transfer;
    private turretodo turret;
    private flowerintakecommand flowerintake;

    public twotipsafetyautopaths autoposes = new twotipsafetyautopaths();
    private static final int FEED_MS = 900;

    private Command intakeOn()    { return instant(() -> intake.spinUp()); }
    private Command intakeOff()   { return instant(() -> intake.stop()); }
    private Command transferOn()  { return instant(() -> transfer.spinUp()); }
    private Command transferOff() { return instant(() -> transfer.stop()); }

    private Command shooterOn(double pollenVel) {
        return instant(() -> {
            pollenshooter.setTargetVelocity(pollenVel);
        });
    }

    private Command shooterOff() {
        return sequential(
                pollenshooter.stopShooter());
    }
    private static final double HIVE1_X = 83, HIVE1_Y = 90;
    private static final double HIVE2_X = 83, HIVE2_Y = 51;
    private static final double SPLIT_Y = 72;

    private double distToHive() {
        double x = follower.pose().x();
        double y = follower.pose().y();
        boolean hive1 = y > SPLIT_Y;
        return Math.hypot((hive1 ? HIVE1_X : HIVE2_X) - x, (hive1 ? HIVE1_Y : HIVE2_Y) - y);
    }

    private Command shootLUT() {
        return sequential(
                instant(() -> {
                    double d = distToHive();
                    pollenshooter.setTargetVelocity(shooterLUTs.getPollenVelocity(d));
                }),
                pollenshooter.waitForSpeed(),
                pollenshooter.openGate(),
                transferOn(),
                intakeOn(),
                waitMs(FEED_MS),
                transferOff(),
                intakeOff(),
                shooterOff()
        );
    }
    private Command customShoot(double customVel) {
        return sequential(
                instant(() -> {
                    double d = distToHive();
                    pollenshooter.setTargetVelocity(customVel);
                }),
                pollenshooter.waitForSpeed(),
                pollenshooter.openGate(),
                transferOn(),
                intakeOn(),
                waitMs(FEED_MS),
                transferOff(),
                intakeOff(),
                shooterOff()
        );
    }
    private Command turretAngle(double deg) {
        return instant(() -> turret.setAngle(deg));
    }

    public Command autoRoutine() {
        return sequential(
                follow(follower, autoposes.shoot1()),
                    turretAngle(0),
                    shootLUT(),
                    //customShoot(1376),
                follow(follower, autoposes.intakepos1()),
                    intakeOn(),
                    transferOn(),
                follow(follower, autoposes.intake1()),
                    waitMs(500),
                    follow(follower, autoposes.shoot2()),
                    turretAngle(0),
                    shootLUT(),
                //customShoot(1368),
                follow(follower, autoposes.flowerpos1()),
                    flowerintake.lowerRamp(),
                    intakeOn(),
                    transferOn(),
                    waitMs(100),
                follow(follower, autoposes.flower2()),
                    waitMs(1200),
                follow(follower, autoposes.shoot3()),
                    flowerintake.raiseRamp(),
                    turretAngle(0),
                    shootLUT(),
                //customShoot(1381),
                follow(follower, autoposes.flowerpos2()),
                    flowerintake.lowerRamp(),
                    intakeOn(),
                    transferOn(),
                    waitMs(100),
                    follow(follower, autoposes.flower2_2()),
                    waitMs(1200),
                    follow(follower, autoposes.shoot4()),
                    turretAngle(0),
                    shootLUT(),
                //customShoot(1380),
                follow(follower, autoposes.park()),
                    flowerintake.raiseRamp(),
                    turretAngle(90)
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(autoposes.start);

        pollenshooter = new pollenshooterclass(hardwareMap);
        flowerintake = new flowerintakecommand(hardwareMap);
        intake = new intakeclass(hardwareMap);
        transfer = new transferclass(hardwareMap);

        follower.update();
        PoseStorage.lastPose = follower.pose();

        pollenshooter.closeGateNow();
        flowerintake.raiseNow();

        turret = new turretodo(hardwareMap);
        turret.setAngle(-90);

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            pollenshooter.update();
            intake.update();
            transfer.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            telemetry.addData("pollen vel", "%.0f", pollenshooter.getVelocity());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }
}