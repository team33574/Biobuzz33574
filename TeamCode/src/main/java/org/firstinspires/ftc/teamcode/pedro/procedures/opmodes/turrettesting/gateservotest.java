package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.turrettesting;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "gate servo test")
public class gateservotest extends OpMode {
    private Servo gateservo;
    private double pos = 0.5;

    @Override
    public void init() {
        gateservo = hardwareMap.get(Servo.class, "gate");
    }

    @Override
    public void loop() {
        if (gamepad1.dpadRightWasPressed())   pos += 0.01;
        if (gamepad1.dpadLeftWasPressed())    pos -= 0.01;

        pos = Range.clip(pos, 0.0, 1.0);

        gateservo.setPosition(pos);

        telemetry.addLine("D-pad = +- 0.01");
        telemetry.addData("gate pos", "%.3f", pos);
        telemetry.update();
    }
}