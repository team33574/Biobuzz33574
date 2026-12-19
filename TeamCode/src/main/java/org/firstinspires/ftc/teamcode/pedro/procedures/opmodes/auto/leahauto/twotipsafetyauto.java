package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.auto.leahauto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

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
import org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.teleop.shooters.shooterLUTs;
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

    private static final double STALL_MS = 300;      // how long the robot must be stuck before we leave
    private static final double STALL_SPEED = 1.5;   // slower than this counts as stuck
    private static final double MOVING_SPEED = 4;    // inches/sec: the robot must have gone faster than this at some point first

    private double sLastX, sLastY, sLastT, sStuckSince = -1, sSpeed = 0;
    private boolean sHasMoved = false;

    private double nowSec() { return System.nanoTime() / 1e9; }

    private Command stalled() {
        return Command.build()
                .setStart(() -> {
                    sLastX = follower.pose().x();
                    sLastY = follower.pose().y();
                    sLastT = nowSec();
                    sHasMoved = false;
                    sStuckSince = -1;
                })
                .setDone(() -> {
                    double t = nowSec();
                    double dt = t - sLastT;
                    if (dt >= 0.05) { // measure speed over at least 50 ms so pose noise doesn't fool it
                        double x = follower.pose().x();
                        double y = follower.pose().y();
                        sSpeed = Math.hypot(x - sLastX, y - sLastY) / dt;
                        sLastX = x;
                        sLastY = y;
                        sLastT = t;

                        if (sSpeed > MOVING_SPEED) sHasMoved = true;
                        if (sHasMoved && sSpeed < STALL_SPEED) {
                            if (sStuckSince < 0) sStuckSince = t;
                        } else {
                            sStuckSince = -1;
                        }
                    }
                    return sStuckSince >= 0 && (t - sStuckSince) * 1000.0 >= STALL_MS;
                });
    }

    private Command leaveIfStuck(Command followCommand) {
        return race(followCommand, stalled());
    }

    public Command autoRoutine() {
        return sequential(
                follow(follower, autoposes.shoot1()),
                turretAngle(0),
                customShoot(1356),
                follow(follower, autoposes.intakepos1()),
                intakeOn(),
                transferOn(),
                leaveIfStuck(follow(follower, autoposes.intake1())),
                waitMs(500),
                follow(follower, autoposes.shoot2()),
                turretAngle(0),
                customShoot(1350),
                follow(follower, autoposes.flowerpos1()),
                flowerintake.lowerRamp(),
                intakeOn(),
                transferOn(),
                waitMs(100),
                leaveIfStuck(follow(follower, autoposes.flower2())),
                waitMs(1050),
                follow(follower, autoposes.shoot3()),
                flowerintake.raiseRamp(),
                turretAngle(0),
                customShoot(1345),
                follow(follower, autoposes.flowerpos2()),
                flowerintake.lowerRamp(),
                intakeOn(),
                transferOn(),
                waitMs(100),
                leaveIfStuck(follow(follower, autoposes.flower2_2())),
                waitMs(1050),
                follow(follower, autoposes.shoot4()),
                turretAngle(0),
                customShoot(1356),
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
            telemetry.addData("speed (in/s)", "%.1f", sSpeed);

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }
}