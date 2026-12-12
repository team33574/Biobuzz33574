package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.teleop; // match your folder

import static com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.FORWARD;
import static com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.REVERSE;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.auto.autobluerykenposes;
import org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.auto.pedrocommands.PoseStorage;
import org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.turrettesting.turretodo;

@TeleOp(name = "FINAL TELEOP BLUE")
public class teleopbotsnteaBLUE extends OpMode {
    private Follower follower;
    private turretodo turret;
    private DcMotor intake;
    private DcMotor transfer;
    private Servo pollengate;

    private DcMotorEx pollenshooter;
    private DcMotorEx nectarshooter;

    public double highVelocity = 1480;
    public double highVelocity2 = 1700;
    double curTargetVelocity = highVelocity;
    double curTargetVelocity2 = highVelocity2;

    double F = 13.4;
    double P = 79;
    double F2 = 13;
    double P2 = 96;

    private boolean gateOpen = false;
    private static final double READY_TOL = 40;

    // ---------- Pose ----------
    private static final double START_HEADING_DEG = -90; // 0 = +X, 90 = +Y, counterclockwise positive

    private Pose startPose;
    private final Pose relocPose = new Pose(83, 130, Math.toRadians(START_HEADING_DEG));
    // ---------- Hives (blue) ----------
    private static final double HIVE1_X = 83, HIVE1_Y = 90; // tracked when y is above the split
    private static final double HIVE2_X = 83, HIVE2_Y = 51; // tracked when y is below the split
    private static final double SPLIT_Y = 72;
    private static final double SWITCH_BAND = 2;            // switch to hive 2 below 70, back to hive 1 above 74
    private boolean hive1 = true;

    // ---------- Turret mode (gamepad2 B toggles tracking) ----------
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
        follower = Constants.create(hardwareMap);
        if (PoseStorage.lastPose != null) {
            startPose = PoseStorage.lastPose;      // where the auto ended
        } else {
            startPose = new Pose(83, 130, Math.toRadians(START_HEADING_DEG));   // fallback for practice
        }
        follower.setPose(startPose);
        follower.update();

        turret = new turretodo(hardwareMap);
        hive1 = startPose.y() > SPLIT_Y;
        selectHive(startPose.y());

        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setDirection(REVERSE);

        transfer = hardwareMap.get(DcMotor.class, "transfer");
        transfer.setDirection(REVERSE);
        pollengate = hardwareMap.get(Servo.class, "gate");
        pollengate.setPosition(1.0);

        pollenshooter = hardwareMap.get(DcMotorEx.class, "pollenshooter");
        pollenshooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        pollenshooter.setDirection(FORWARD);

        nectarshooter = hardwareMap.get(DcMotorEx.class, "nectarshooter");
        nectarshooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        nectarshooter.setDirection(FORWARD);
        flowerservo = hardwareMap.get(Servo.class, "flower");


        pollenshooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(P, 0, 0, F));
        nectarshooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(P2, 0, 0, F2));


        telemetry.setMsTransmissionInterval(100);
        flowerservo.setPosition(INTAKE_HOLD_POS);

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
        tracking = true; // tracking begins as soon as Start is pressed
    }

    @Override
    public void loop() {
        double forward = -gamepad1.left_stick_y;
        double lateral = gamepad1.left_stick_x;
        double turn = -gamepad1.right_stick_x;
        follower.manual(forward, lateral, turn);
        follower.update();
        // reloc: hold A with the robot on the start pose
        if (gamepad1.x) {
            follower.setPose(relocPose);
        }

        if (gamepad2.a) {//reverse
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
        double curVelocity = pollenshooter.getVelocity();
        double curVelocity2 = nectarshooter.getVelocity();

        if (gamepad2.right_trigger_pressed) { // shoot
            pollenshooter.setVelocity(curTargetVelocity);
            nectarshooter.setVelocity(curTargetVelocity2);

            // wait for target vel, then stay open while the trigger is pressed
            if (Math.abs(curTargetVelocity - curVelocity) < READY_TOL) {
                if (!gateOpen) gamepad2.rumble(300); // buzz once when it first opens
                gateOpen = true;
            }
        } else {
            pollenshooter.setVelocity(0);
            nectarshooter.setVelocity(0);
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

        // ----- Telemetry -----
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
        telemetry.addData("targ_vel pollen", curTargetVelocity);
        telemetry.addData("cur_vel pollen", "%.1f", curVelocity);
        telemetry.addData("targ_vel nectar", curTargetVelocity2);
        telemetry.addData("cur_vel nectar", "%.1f", curVelocity2);
    }
}