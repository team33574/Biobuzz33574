package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.turrettesting;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Turret12 Calibrate")
public class turretCalibrate extends OpMode {
    private Servo servo;
    private Servo servo2;

    private double pos = 0;
    private double pos2 = 0;


    @Override
    public void init() {
        servo = hardwareMap.get(Servo.class, "turret1");

        servo2 = hardwareMap.get(Servo.class, "turret2");
    }


    @Override
    public void loop() {
        if (gamepad1.dpadRightWasPressed())   pos += 0.002;
        if (gamepad1.dpadLeftWasPressed())    pos -= 0.002;
        if (gamepad1.rightBumperWasPressed()) pos += 0.02;
        if (gamepad1.leftBumperWasPressed())  pos -= 0.02;
        if (gamepad1.right_trigger_pressed) pos += 0.1;
        if (gamepad1.left_trigger_pressed) pos += 0.1;

        pos = Range.clip(pos, 0, 1.0);

        servo.setPosition(pos);

        if (gamepad2.dpadRightWasPressed())   pos2 += 0.002;
        if (gamepad2.dpadLeftWasPressed())    pos2 -= 0.002;
        if (gamepad2.rightBumperWasPressed()) pos2 += 0.02;
        if (gamepad2.leftBumperWasPressed())  pos2 -= 0.02;
        if (gamepad2.right_trigger_pressed) pos2 += 0.1;
        if (gamepad2.left_trigger_pressed) pos2 += 0.1;

        pos2 = Range.clip(pos2, 0.0, 1.0);

        servo2.setPosition(pos2);

        telemetry.addLine("D-pad = fine (0.002), bumpers = coarse (0.02)");
        telemetry.addData("turret1 pos", "%.3f", pos);
        telemetry.addData("turret2 pos", "%.3f", pos2);

        telemetry.update();
    }
}