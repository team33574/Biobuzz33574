package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.teleop;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "flower tele")
public class flowerintaketesting extends OpMode {

    private static final double INTAKE_ACTIVE_POS = 0.78;
    private static final double INTAKE_HOLD_POS = 0.5;
    private Servo flowerservo;
    private Follower follower;


    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        flowerservo = hardwareMap.get(Servo.class, "flower");
        follower.update();
        flowerservo.setPosition(INTAKE_HOLD_POS);
    }

    @Override
    public void loop() {

        follower.update();
        ManualDrive.driveOrHold(
                follower,
                -gamepad1.left_stick_y,
                gamepad1.left_stick_x,
                -gamepad1.right_stick_x
        );

        if (gamepad1.right_bumper) {
            flowerservo.setPosition(INTAKE_ACTIVE_POS);
        } else {
            flowerservo.setPosition(INTAKE_HOLD_POS);
        }

        telemetry.addData("Intake servo", flowerservo.getPosition());
        telemetry.update();
    }
}