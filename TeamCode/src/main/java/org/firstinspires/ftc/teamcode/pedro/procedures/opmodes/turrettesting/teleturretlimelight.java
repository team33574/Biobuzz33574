package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.turrettesting;

import static com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.FORWARD;
import static com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.REVERSE;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.procedures.limelight.llfunc;
import org.firstinspires.ftc.teamcode.pedro.procedures.limelight.turretlimelight;

@TeleOp(name = "TeleOp Turret Limelight")
public class teleturretlimelight extends OpMode {
    private Follower follower;
    private Limelight3A limelight3A;
    private llfunc lime;
    private turretlimelight turret;

    private DcMotor intake;
    private DcMotor transfer;
    private DcMotorEx pollenshooter;
    private DcMotorEx nectarshooter;
    private Servo pollengate;

    public double highVelocity = 1580;
    public double highVelocity2 = 1700;

    double curTargetVelocity = highVelocity;
    double curTargetVelocity2 = highVelocity2;

    double F = 11.1;
    double P = 79.008;
    double F2 = 13;
    double P2 = 96;

    // Gate opens once both flywheels are within this many ticks/sec of their targets
    private static final double READY_TOL = 80;
    private boolean gateOpen = false;

    private final Pose startPose = new Pose(83, 24, Math.toRadians(90));
    private double holdAngle = 90; // default hold angle: left

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        limelight3A = hardwareMap.get(Limelight3A.class, "limelight");
        limelight3A.pipelineSwitch(0);
        limelight3A.setPollRateHz(100);
        lime = new llfunc(limelight3A);
        turret = new turretlimelight(hardwareMap, lime);

        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setDirection(REVERSE);

        transfer = hardwareMap.get(DcMotor.class, "transfer");
        transfer.setDirection(REVERSE);

        pollenshooter = hardwareMap.get(DcMotorEx.class, "ps");
        pollenshooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        pollenshooter.setDirection(FORWARD);

        nectarshooter = hardwareMap.get(DcMotorEx.class, "ns");
        nectarshooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        nectarshooter.setDirection(FORWARD);

        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P, 0, 0, F);
        PIDFCoefficients pidfCoefficients1 = new PIDFCoefficients(P2, 0, 0, F2);

        pollenshooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
        nectarshooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients1);

        pollengate = hardwareMap.get(Servo.class, "gate");

        telemetry.setMsTransmissionInterval(100);
    }

    @Override
    public void start() {
        limelight3A.start();
        turret.hold(holdAngle);
    }

    @Override
    public void loop() {
        // ----- Driving -----
        follower.manual(-gamepad1.left_stick_y, -gamepad1.left_stick_x, gamepad1.right_stick_x);
        follower.update();

    // ----- Turret: hold A to track, otherwise hold at 0 deg -----
// ----- Turret: hold A to track, otherwise hold the chosen angle -----
        if (gamepad2.dpadRightWasPressed()) {// right
            holdAngle = -90;
        }
        if (gamepad2.dpadUpWasPressed()){// forward
            holdAngle = 0;
        }
        if (gamepad2.dpadLeftWasPressed()){//left
            holdAngle = 90;
        }
        if (gamepad2.a){ //toggle track
            turret.track(follower.pose().heading());
        } else {
            turret.hold(holdAngle);
        }

        if (gamepad2.b){
            pollenshooter.setVelocity(5000);

        }else{
            pollenshooter.setVelocity(0);
        }

        // ----- Intake and transfer -----
        intake.setPower(gamepad2.right_trigger > 0.3 ? 1.0 : 0);
        transfer.setPower(gamepad2.left_trigger > 0.3 ? 1.0 : 0);
        if (gamepad2.left_bumper) {
            transfer.setDirection(FORWARD);
            transfer.setPower(1.0);
        }
        else {
            transfer.setDirection(REVERSE);
        }

        // ----- Shooter and gate -----
        double curVelocity = pollenshooter.getVelocity();
        double curVelocity2 = nectarshooter.getVelocity();

        if (gamepad2.right_bumper) { // shoot
            pollenshooter.setVelocity(curTargetVelocity);
            nectarshooter.setVelocity(curTargetVelocity2);

            // wait for target vel, then stay open while bumper is pressed
            if (Math.abs(curTargetVelocity - curVelocity) < READY_TOL
                    && Math.abs(curTargetVelocity2 - curVelocity2) < READY_TOL) {
                if (!gateOpen) gamepad2.rumble(300); // buzz once when it first opens
                gateOpen = true;
            }
        } else {
            pollenshooter.setVelocity(0);
            nectarshooter.setVelocity(0);
            gateOpen = false;
        }

        pollengate.setPosition(gateOpen ? 0.65 : 0);


        // ----- Telemetry -----
        telemetry.addData("Mode", gamepad2.a ? "TRACKING" : "HOLD " + holdAngle);        telemetry.addData("tx", "%.2f", lime.giveTx());
        telemetry.addData("Turret angle (deg)", "%.1f", turret.getAngle());
        telemetry.addData("Servo pos", "%.3f", turret.getPos());
        telemetry.addLine();
        telemetry.addData("Gate open", gateOpen);
        telemetry.addData("target vel", curTargetVelocity);
        telemetry.addData("current vel", "%.1f", curVelocity);
        telemetry.addData("target vel nectar", curTargetVelocity2);
        telemetry.addData("current vel nectar", "%.1f", curVelocity2);
        telemetry.update();
    }

    @Override
    public void stop() {
        limelight3A.stop();
    }
}