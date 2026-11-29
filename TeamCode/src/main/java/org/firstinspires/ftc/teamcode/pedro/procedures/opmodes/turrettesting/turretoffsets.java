package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.turrettesting;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

@TeleOp(name = "Meshed Offset Test")
public class turretoffsets extends OpMode {
    private Servo s1, s2;
    private double base = 0.5, offset = 0;

    @Override
    public void init() {
        s1 = hardwareMap.get(Servo.class, "turret1");
        s2 = hardwareMap.get(Servo.class, "turret2");
        // s2.setDirection(Servo.Direction.REVERSE); // match REVERSE_SERVO_2 in Turret
    }

    @Override
    public void loop() {
        if (gamepad1.rightBumperWasPressed()) base += 0.01;
        if (gamepad1.leftBumperWasPressed())  base -= 0.01;
        if (gamepad1.dpadRightWasPressed()) offset += 0.002;
        if (gamepad1.dpadLeftWasPressed())  offset -= 0.002;
        base = Range.clip(base, 0.3, 0.7);
        offset = Range.clip(offset, -0.03, 0.03); // small window so it can't force the gears hard

        s1.setPosition(base);
        s2.setPosition(Range.clip(base + offset, 0, 1));

        telemetry.addLine("D-pad L/R = nudge servo 2 offset (0.002). Bumpers = move both (0.01).");
        telemetry.addData("Base", "%.3f", base);
        telemetry.addData("Offset", "%.3f", offset);
        telemetry.update();
    }
}