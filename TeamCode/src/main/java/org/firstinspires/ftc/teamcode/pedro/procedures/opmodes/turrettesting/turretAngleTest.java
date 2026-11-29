package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.turrettesting;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Turret Angle Test")
public class turretAngleTest extends OpMode {
    private turrettrackingpedro turret;

    @Override
    public void init() {
        turret = new turrettrackingpedro(hardwareMap); // holds 90 deg (left) on Init
        telemetry.addLine("A = 0 (forward), B = 90 (left), X = -90 (right), Y = 180 (back)");
        telemetry.update();
    }

    @Override
    public void loop() {
        if (gamepad1.a) turret.setAngle(0);
        if (gamepad1.b) turret.setAngle(90);
        if (gamepad1.x) turret.setAngle(-90);
        if (gamepad1.y) turret.setAngle(180);

        telemetry.addData("Commanded angle (deg)", "%.1f", turret.getAngle());
        telemetry.addData("Reachable window", "%.0f to %.0f", turret.getMinDeg(), turret.getMaxDeg());
        telemetry.addData("A/B/X/Y", "%b %b %b %b",
                gamepad1.a, gamepad1.b, gamepad1.x, gamepad1.y);
        telemetry.update();
    }
}