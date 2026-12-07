/*package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import static com.pedropathing.ivy.commands.Commands.instant;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.procedures.limelight.llfunc;
import org.firstinspires.ftc.teamcode.pedro.procedures.limelight.turretlimelight;
import org.firstinspires.ftc.teamcode.pedro.procedures.pedrocommands.shootandgatecommand;

@Autonomous(name = "two tip auto blue")
public class twotipautoblue extends OpMode {
    private Follower follower;
    private Limelight3A limelight3A;
    private shootandgatecommand shooters;
    private llfunc lime;
    private autov1paths paths;
    private DcMotorEx pollenshooter;
    private DcMotorEx nectarshooter;
    private DcMotor transfer;
    private DcMotor intake;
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
                instant(() -> shooters.openGate()),
                transferOn(),
                intakeOn(),
                waitMs(1000), //shoot time
                transferOff(),
                intakeOn(),
                instant(() -> shooters.closeGate()),
                instant(() -> shooters.spinDown())
        );
    }

    private Command autoRoutine() {
        return sequential(
                follow(follower, paths.shoot1Pose()),
                    shoot(),
                    waitMs(1000),
                    intakeOn(),
                    transferOn(),

                follow(follower, paths.pickupwallPose()),
                    waitMs(3000),
                    intakeOff(),
                    transferOff(),
                    instant(() -> shooters.spinUp()),

                follow(follower, paths.shoot2Pose()),
                    shoot(),
                    intakeOn(),
                    transferOn(),

                follow(follower, paths.pickupflowerPose()),
                    waitMs(3000),
                    intakeOff(),
                    transferOff(),
                    instant(()-> shooters.spinUp()),

                follow(follower, paths.shoot3Pose()),
                    shoot(),

                follow(follower, paths.parkPose())
        );
    }

    @Override
    public void init() {
        Scheduler.reset();

        shooters = new shootandgatecommand(hardwareMap);
        follower = Constants.create(hardwareMap);
        paths = new autov1paths();
        follower.setPose(paths.getStartPose());


        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        transfer = hardwareMap.get(DcMotor.class, "transfer");
        transfer.setDirection(DcMotorSimple.Direction.FORWARD);

        follower.update();
    }

    @Override
    public void start() {
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        follower.update();
        Scheduler.execute();

        telemetry.addData("X", "%.1f", follower.pose().x());
        telemetry.addData("Y", "%.1f", follower.pose().y());
        telemetry.addData("Heading (deg)", "%.1f", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("ps vel", "%.0f", shooters.getVelocity1());
        telemetry.addData("ns vel", "%.0f", shooters.getVelocity2());
        telemetry.addData("Gate open", shooters.isGateOpen());
        telemetry.update();
    }
    @Override
    public void stop() {
        shooters.spinDown();
        shooters.closeGate();
        intake.setPower(0);
        transfer.setPower(0);
    }
}*/