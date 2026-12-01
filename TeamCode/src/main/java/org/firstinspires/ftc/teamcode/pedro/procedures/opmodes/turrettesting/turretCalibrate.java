package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.turrettesting;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Turret1 Calibrate")
public class turretCalibrate extends OpMode {
    private Servo servo;
    private double pos = 0.5;

    @Override
    public void init() {
        servo = hardwareMap.get(Servo.class, "turret1" );
    }

    @Override
    public void loop() {
        if (gamepad1.dpadRightWasPressed())   pos += 0.002;
        if (gamepad1.dpadLeftWasPressed())    pos -= 0.002;
        if (gamepad1.rightBumperWasPressed()) pos += 0.02;
        if (gamepad1.leftBumperWasPressed())  pos -= 0.02;
        if (gamepad1.right_trigger_pressed) pos += 0.1;
        if (gamepad1.left_trigger_pressed) pos += 0.1;

        pos = Range.clip(pos, 0.0, 1.0);

        servo.setPosition(pos);

        telemetry.addLine("D-pad = fine (0.002), bumpers = coarse (0.02)");
        telemetry.addData("turret1 pos", "%.3f", pos);
        telemetry.update();
    }
}