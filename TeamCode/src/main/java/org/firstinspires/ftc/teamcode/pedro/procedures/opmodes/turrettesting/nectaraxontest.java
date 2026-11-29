package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.turrettesting;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;

@TeleOp(name = "Axon turret Test")
public class nectaraxontest extends OpMode {
    private CRServo servo;

    @Override
    public void init() {
        servo = hardwareMap.get(CRServo.class, "t2");

    }

    @Override
    public void loop() {
        if (gamepad1.a) {
            servo.setPower(1); // positive = one direction, negative = the other
        } else {
            servo.setPower(0);
        }

        if (gamepad1.b) {
            servo.setPower(-1);
        } else {
            servo.setPower(0);
        }



        telemetry.update();
    }
}