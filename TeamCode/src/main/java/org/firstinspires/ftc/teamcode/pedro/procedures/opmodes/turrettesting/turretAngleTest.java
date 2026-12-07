package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.turrettesting;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Turret Angle Test")
public class turretAngleTest extends OpMode {
    private turretodo turret;
    private double angle = 90; // requested angle, starts at the Init position (left)


    @Override
    public void init() {
        turret = new turretodo(hardwareMap); // holds 90 deg (left) on Init
        telemetry.setMsTransmissionInterval(100);
        telemetry.addLine("A = 0 (forward), B = +90 (left), X = -90 (right), Y = 180 (back)");
        telemetry.addLine("D-pad up = +45, D-pad down = -45, bumpers = nudge 1 deg");
        telemetry.update();
    }

    @Override
    public void loop() {
        if (gamepad1.aWasPressed()) angle = 0;
        if (gamepad1.bWasPressed()) angle = 90;
        if (gamepad1.xWasPressed()) angle = -90;
        if (gamepad1.yWasPressed()) angle = 180;
        if (gamepad1.dpadUpWasPressed())   angle = 45;
        if (gamepad1.dpadDownWasPressed()) angle = -45;
        if (gamepad1.rightBumperWasPressed()) angle += 1;
        if (gamepad1.leftBumperWasPressed())  angle -= 1;

        turret.setAngle(angle); // both turrets get the same requested angle

        telemetry.addData("Requested angle (deg)", "%.1f", angle);
        telemetry.addData("Nectar", "angle %.1f  window %.0f to %.0f  out=%b  servo %.3f",
                turret.getNectarAngle(), turret.getNectarMin(), turret.getNectarMax(),
                turret.isNectarOutOfReach(), turret.getNectarServoPos());
        telemetry.addData("Pollen", "angle %.1f  window %.0f to %.0f  out=%b  servo %.3f",
                turret.getPollenAngle(), turret.getPollenMin(), turret.getPollenMax(),
                turret.isPollenOutOfReach(), turret.getPollenServoPos());
        telemetry.update();
    }
}