package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.turrettesting;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "Servo Only Test")
public class test extends OpMode {
    private Servo servoA, servoB;

    @Override
    public void init() {
        servoA = hardwareMap.get(Servo.class, "turret1");
        //servoB = hardwareMap.get(Servo.class, "turret2");
        //servoB.setDirection(Servo.Direction.FORWARD);
        servoA.setDirection(Servo.Direction.REVERSE);

    }

    @Override
    public void loop() {
        double pos = gamepad1.a ? 0.3 : gamepad1.b ? 1.0 : 0.6;
        servoA.setPosition(pos);
        servoB.setPosition(pos);
        telemetry.addData("pos", pos);
        telemetry.update();
    }
}