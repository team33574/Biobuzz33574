/*package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.teleop; // match your folder

import static com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.FORWARD;
import static com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.REVERSE;

import com.acmerobotics.dashboard.FtcDashboard;
import com.qualcomm.hardware.lynx.LynxModule;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;


import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.auto.autobluerykenposes;
import org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.auto.pedrocommands.PoseStorage;
import org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.teleop.shooters.nectarshooterclass;
import org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.teleop.shooters.pollenshooterclass;
import org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.turrettesting.turretodo;

import java.util.List;

@TeleOp(name = "Blue Teleop Ryken")
public class rykenbluetele extends OpMode {
    private Follower follower;
    private turretodo turret;
    private DcMotor intake;
    private DcMotor transfer;
    private Servo pollengate;
    private Pose startPose;
    ElapsedTime loopTimer = new ElapsedTime();

    private pollenshooterclass pollenShooter;
    private nectarshooterclass nectarShooter;
    private boolean gateOpen = false;


    // ---------- Pose ----------
    private static final double START_HEADING_DEG = -90;

    //  Hives (blue)
    private static final double HIVE1_X = 83, HIVE1_Y = 90; // tracked when y is above the split
    private static final double HIVE2_X = 83, HIVE2_Y = 51; // tracked when y is below the split
    private static final double SPLIT_Y = 72;
    private static final double SWITCH_BAND = 2;            // switch to hive 2 below 70, back to hive 1 above 74
    private boolean hive1 = true;

    //  Turret mode (gamepad2 B toggles tracking)
    private boolean tracking = true;   // starts tracking
    private double holdAngle = 90;     // used while tracking is off; D-pad changes it

    private static final double INTAKE_ACTIVE_POS = 0.78;
    private static final double INTAKE_HOLD_POS = 0.4;
    private Servo flowerservo;

    private void selectHive(double robotY) {
        if (hive1 && robotY < SPLIT_Y - SWITCH_BAND) hive1 = false;
        else if (!hive1 && robotY > SPLIT_Y + SWITCH_BAND) hive1 = true;
        turret.setTarget(hive1 ? HIVE1_X : HIVE2_X, hive1 ? HIVE1_Y : HIVE2_Y);
    }

    @Override
    public void init() {

        List<LynxModule> allHubs = hardwareMap.getAll(LynxModule.class);

        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        if (PoseStorage.lastPose != null) {
            startPose = PoseStorage.lastPose;
        } else {
            startPose = new Pose(83, 130, Math.toRadians(START_HEADING_DEG));
        }

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();
        PoseStorage.lastPose = follower.pose();

        turret = new turretodo(hardwareMap);
        hive1 = startPose.y() > SPLIT_Y;
        selectHive(startPose.y());


        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setDirection(REVERSE);

        transfer = hardwareMap.get(DcMotor.class, "transfer");
        transfer.setDirection(REVERSE);
        pollengate = hardwareMap.get(Servo.class, "gate");
        pollengate.setPosition(1.0);

        // pollen shooter (class sets up its own motor)
        pollenShooter = new pollenshooterclass(hardwareMap);
        nectarShooter = new nectarshooterclass(hardwareMap);

        flowerservo = hardwareMap.get(Servo.class, "flower");
        flowerservo.setPosition(INTAKE_HOLD_POS);

        telemetry.setMsTransmissionInterval(100);
    }

    @Override
    public void init_loop() {
        // Keep the turrets at 90 (left) while waiting. They only start tracking after Start.
        follower.update();
        Pose p = follower.pose();
        selectHive(p.y());
        turret.hold(90);


        telemetry.addData("Pose", "x=%.1f  y=%.1f  h=%.1f", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addData("Turrets", "holding 90 until Start");
    }

    @Override
    public void start() {
        tracking = true;
        loopTimer.reset();

    }

    @Override
    public void loop() {
        double loopTimeMs = loopTimer.milliseconds();
        loopTimer.reset();
        pollenShooter.update();
        nectarShooter.update();

        double forward = -gamepad1.left_stick_y;
        double lateral = -gamepad1.left_stick_x;
        double turn = -gamepad1.right_stick_x;
        follower.manual(forward, lateral, turn);
        follower.update();

        // reloc: press X with the robot on the start pose
        if (gamepad1.x) {
            follower.setPose(new Pose(124, 90, Math.toRadians(-90)));
        }

        if (gamepad2.a) {
            intake.setPower(1.0);
            transfer.setPower(-1.0);
        } else {
            intake.setPower(gamepad2.left_trigger_pressed ? -1.0 : 0);
            transfer.setPower(gamepad2.left_bumper ? 1.0 : 0);
        }

        if (gamepad1.right_bumper) {
            flowerservo.setPosition(INTAKE_ACTIVE_POS);
        } else {
            flowerservo.setPosition(INTAKE_HOLD_POS);
        }

        // ----- Shooter and gate -----
        if (gamepad2.right_trigger_pressed) { // shoot
            pollenShooter.spinUp();
            nectarShooter.spinUp();
            // wait for pollen at speed, then stay open while the trigger is pressed
            if (pollenShooter.isAtSpeed()&&nectarShooter.isAtSpeed()) {
                if (!gateOpen) gamepad2.rumble(300); // buzz once when it first opens
                gateOpen = true;
            }
        } else {
            pollenShooter.stop();
            nectarShooter.stop();
            gateOpen = false;
        }

        pollengate.setPosition(gateOpen ? 0.3 : 0.06);

        // ----- Turrets: B toggles tracking; D-pad picks the angle while it's off -----
        if (gamepad2.bWasPressed()) tracking = !tracking;

        if (gamepad2.dpadRightWasPressed()) holdAngle = -90; // right
        if (gamepad2.dpadUpWasPressed())    holdAngle = 0;   // forward
        if (gamepad2.dpadLeftWasPressed())  holdAngle = 90;  // left

        Pose p = follower.pose();
        selectHive(p.y()); // hive 1 above y = 72, hive 2 below

        if (tracking) turret.update(p.x(), p.y(), p.heading());
        else          turret.hold(holdAngle);

        telemetry.addData("Loop Time (ms)", "%.2f", loopTimeMs);
        telemetry.addData("Loop Hz", "%.1f", 1000.0 / Math.max(loopTimeMs, 0.001));

        telemetry.addData("Pose", "x=%.1f  y=%.1f  h=%.1f", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addData("Tracking hive", hive1 ? "1 (83, 90)" : "2 (83, 51)");
        telemetry.addData("Dist to hive", "%.1f",
                Math.hypot(turret.getTargetX() - p.x(), turret.getTargetY() - p.y()));

        //turrets
        telemetry.addLine("turrets--------------------------");
        telemetry.addData("mode (B toggles)", tracking ? "TRACKING" : "HOLD " + holdAngle);
        telemetry.addData("Nectar wanted / angle", "%.1f / %.1f  (window %.0f to %.0f)  out=%b",
                turret.getNectarWanted(), turret.getNectarAngle(),
                turret.getNectarMin(), turret.getNectarMax(), turret.isNectarOutOfReach());
        telemetry.addData("Pollen wanted / angle", "%.1f / %.1f  (window %.0f to %.0f)  out=%b",
                turret.getPollenWanted(), turret.getPollenAngle(),
                turret.getPollenMin(), turret.getPollenMax(), turret.isPollenOutOfReach());

        //shooters
        telemetry.addLine("shooters------------------");
        telemetry.addData("Gate open", gateOpen);
        telemetry.addData("targ_vel pollen", pollenShooter.getTargetVelocity());
        telemetry.addData("cur_vel pollen", "%.1f", pollenShooter.getVelocity());
        telemetry.addData("targ_vel nectar", nectarShooter.getTargetVelocity());
        telemetry.addData("cur_vel nectar", "%.1f", nectarShooter.getVelocity());

        telemetry.update();


    }
}*/