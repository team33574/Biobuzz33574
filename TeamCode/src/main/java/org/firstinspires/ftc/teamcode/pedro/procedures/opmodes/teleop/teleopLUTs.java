package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.teleop;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.auto.pedrocommands.PoseStorage;
import org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.teleop.shooters.nectarshooterclass;
import org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.teleop.shooters.pollenshooterclass;
import org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.teleop.shooters.shooterLUTs;
import org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.turrettesting.turretodo;

import java.util.List;

@Config
@TeleOp(name = "Teleop w/ LUTs")
public class teleopLUTs extends OpMode {
    public static boolean TUNE_MODE = false; // toggle on in dash
    public static double TUNE_POLLEN_VEL = 1500.0;
    public static double TUNE_NECTAR_VEL = 1500.0;

    private Follower follower;
    private turretodo turret;
    private Servo pollengate;
    private Pose startPose;
    private ElapsedTime loopTimer = new ElapsedTime();

    private pollenshooterclass pollenShooter;
    private intakeclass intake;
    private transferclass transfer;
    private nectarshooterclass nectarShooter;
    private boolean gateOpen = false;

    private static final double START_HEADING_DEG = -90;

    private static final double HIVE1_X = 83, HIVE1_Y = 90; // tracked when y is above the split
    private static final double HIVE2_X = 83, HIVE2_Y = 51; // tracked when y is below the split
    private static final double SPLIT_Y = 72;
    private static final double SWITCH_BAND = 2; // switch to hive 2 below 70, back to hive 1 above 74
    private boolean hive1 = true;

    // Turret mode (gamepad2 B toggles tracking)
    private boolean tracking = true;
    private double holdAngle = 90;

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

        // Set up MultipleTelemetry FIRST so subsystem classes can use it
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        telemetry.setMsTransmissionInterval(100);

        // Always start at (83, 130, -90 deg) regardless of Auto
        startPose = new Pose(83, 130, Math.toRadians(START_HEADING_DEG));

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();
        PoseStorage.lastPose = follower.pose();

        turret = new turretodo(hardwareMap);
        hive1 = startPose.y() > SPLIT_Y;
        selectHive(startPose.y());

        pollengate = hardwareMap.get(Servo.class, "gate");
        pollengate.setPosition(1.0);

        intake = new intakeclass(hardwareMap, telemetry);
        transfer = new transferclass(hardwareMap, telemetry);
        pollenShooter = new pollenshooterclass(hardwareMap);
        nectarShooter = new nectarshooterclass(hardwareMap);
        shooterLUTs.init();

        flowerservo = hardwareMap.get(Servo.class, "flower");
        flowerservo.setPosition(INTAKE_HOLD_POS);
    }

    @Override
    public void init_loop() {
        follower.update();
        Pose p = follower.pose();
        selectHive(p.y());
        turret.hold(90);

        telemetry.addData("Pose", "X: %.1f | Y: %.1f | H: %.1f°", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addData("Turrets", "Holding 90° until Start");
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
        intake.update();
        transfer.update();

        double forward = -gamepad1.left_stick_y;
        double lateral = -gamepad1.left_stick_x;
        double turn = -gamepad1.right_stick_x;
        follower.manual(forward, lateral, turn);
        follower.update();

        // Reloc: press X with the robot on the reloc pose
        if (gamepad1.x) {
            follower.setPose(new Pose(133, 133, Math.toRadians(-90)));
        }

        // ----- Intake & Transfer -----
        if (gamepad2.a) {
            intake.setTargetVelocity(1750);
            transfer.setTargetVelocity(-1750);
        } else {
            if (gamepad2.left_trigger_pressed) intake.spinUp();
            else intake.stop();

            if (gamepad2.left_bumper) transfer.spinUp();
            else transfer.stop();
        }

        if (gamepad1.right_bumper) {
            flowerservo.setPosition(INTAKE_ACTIVE_POS);
        } else {
            flowerservo.setPosition(INTAKE_HOLD_POS);
        }

        // ----- Pose, Hive Selection & Distance -----
        Pose p = follower.pose();
        selectHive(p.y());
        double distToHive = Math.hypot(turret.getTargetX() - p.x(), turret.getTargetY() - p.y());

        double targetPollenVel = TUNE_MODE ? TUNE_POLLEN_VEL : shooterLUTs.getPollenVelocity(distToHive);
        double targetNectarVel = TUNE_MODE ? TUNE_NECTAR_VEL : shooterLUTs.getNectarVelocity(distToHive);

        if (gamepad2.right_trigger_pressed) {
            pollenShooter.setTargetVelocity(targetPollenVel);
            nectarShooter.setTargetVelocity(targetNectarVel);

            if (pollenShooter.isAtSpeed() && nectarShooter.isAtSpeed()) {
                if (!gateOpen) gamepad2.rumble(300);
                gateOpen = true;
            }
        } else {
            pollenShooter.stop();
            nectarShooter.stop();
            gateOpen = false;
        }

        pollengate.setPosition(gateOpen ? 0.3 : 0.06);

        // ----- Turrets -----
        if (gamepad2.bWasPressed()) tracking = !tracking;
        if (gamepad2.dpadRightWasPressed()) holdAngle = -90; // right
        if (gamepad2.dpadUpWasPressed()) holdAngle = 0;      // forward
        if (gamepad2.dpadLeftWasPressed()) holdAngle = 90;   // left

        if (tracking) turret.update(p.x(), p.y(), p.heading());
        else turret.hold(holdAngle);

        // ----- Telemetry -----
        telemetry.addData("Loop", "%.1f ms (%.0f Hz)", loopTimeMs, 1000.0 / Math.max(loopTimeMs, 0.001));
        telemetry.addData("Pose", "X: %.1f | Y: %.1f | H: %.1f°", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addData("Target", "Hive %d | Dist: %.1f in", hive1 ? 1 : 2, distToHive);

        telemetry.addLine("\n--- TURRETS ---");
        telemetry.addData("Mode [B]", tracking ? "TRACKING" : "HOLD (" + (int) holdAngle + "°)");
        telemetry.addData("Nectar", "%.1f° / %.1f° %s",
                turret.getNectarAngle(), turret.getNectarWanted(), turret.isNectarOutOfReach() ? "[OUT OF REACH!]" : "[OK]");
        telemetry.addData("Pollen", "%.1f° / %.1f° %s",
                turret.getPollenAngle(), turret.getPollenWanted(), turret.isPollenOutOfReach() ? "[OUT OF REACH!]" : "[OK]");

        telemetry.addLine("\n--- SHOOTERS (" + (TUNE_MODE ? "TUNE" : "LUT") + ") ---");
        telemetry.addData("Gate", gateOpen ? "OPEN" : "CLOSED");
        telemetry.addData("Pollen Vel", "%.0f / %.0f %s",
                pollenShooter.getVelocity(), targetPollenVel, pollenShooter.isAtSpeed() ? "[READY]" : "");
        // ----- Pollen Graph Telemetry -----
        telemetry.addData("Pollen LUT Target", shooterLUTs.getPollenVelocity(distToHive));

        telemetry.addData("Nectar Vel", "%.0f / %.0f %s",
                nectarShooter.getVelocity(), targetNectarVel, nectarShooter.isAtSpeed() ? "[READY]" : "");
        telemetry.addData("Nectar LUT Target", shooterLUTs.getNectarVelocity(distToHive));

        telemetry.update();
    }
}
