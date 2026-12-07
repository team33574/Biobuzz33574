/*
import static com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.FORWARD;
import static com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.REVERSE;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.procedures.limelight.llfunc;
import org.firstinspires.ftc.teamcode.pedro.procedures.limelight.turretlimelight;
import org.firstinspires.ftc.teamcode.pedro.procedures.pedrocommands.shootandgatecommand;
import org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.auto.autov1paths;

@TeleOp(name = "tele new post wolfpack new")
public class teleop_postwolfpack extends OpMode {
    private Follower follower;
    private Limelight3A limelight3A;
    private llfunc lime;
    private turretlimelight turret;
    private shootandgatecommand shooters;

    private DcMotor intake;
    private DcMotor transfer;

    private final autov1paths paths = new autov1paths();
    private final Pose startPose = paths.getParkPose();    private double holdAngle = 90; // default hold angle: left

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        limelight3A = hardwareMap.get(Limelight3A.class, "limelight");
        limelight3A.pipelineSwitch(0);
        limelight3A.setPollRateHz(100);
        lime = new llfunc(limelight3A);
        turret = new turretlimelight(hardwareMap, lime);

        shooters = new shootandgatecommand(hardwareMap);

        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setDirection(FORWARD);

        transfer = hardwareMap.get(DcMotor.class, "transfer");
        transfer.setDirection(REVERSE);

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

        // ----- Turret: hold A to track, otherwise hold the chosen angle -----
        if (gamepad2.dpadRightWasPressed()) holdAngle = -90; // right
        if (gamepad2.dpadUpWasPressed())    holdAngle = 0;   // forward
        if (gamepad2.dpadLeftWasPressed())  holdAngle = 90;  // left

        if (gamepad2.a) {
            turret.track(follower.pose().heading());
        } else {
            turret.hold(holdAngle);
        }

        // ----- Intake and transfer -----
        intake.setPower(gamepad2.right_trigger > 0.3 ? 1.0 : 0);
        transfer.setPower(gamepad2.left_trigger > 0.3 ? 1.0 : 0);
        if (gamepad2.left_bumper) {
            transfer.setDirection(FORWARD);
            transfer.setPower(1.0);
        } else {
            transfer.setDirection(REVERSE);
        }

        // ----- Shooter and gate: hold the right bumper to shoot -----
        if (shooters.update(gamepad2.right_bumper)) {
            gamepad2.rumble(300); // buzz once when the gate opens
        }

        // ----- Telemetry -----
        telemetry.addData("Mode", gamepad2.a ? "TRACKING" : "HOLD " + holdAngle);
        telemetry.addData("tx", "%.2f", lime.giveTx());
        telemetry.addData("Turret angle (deg)", "%.1f", turret.getAngle());
        telemetry.addData("Servo pos", "%.3f", turret.getPos());
        telemetry.addLine();
        telemetry.addData("Gate open", shooters.isGateOpen());
        telemetry.addData("target vel", shooters.getTarget1());
        telemetry.addData("current vel", "%.1f", shooters.getVelocity1());
        telemetry.addData("target vel nectar", shooters.getTarget2());
        telemetry.addData("current vel nectar", "%.1f", shooters.getVelocity2());
        telemetry.update();
    }

    @Override
    public void stop() {
        limelight3A.stop();
        shooters.spinDown();
        shooters.closeGate();
    }
}*/