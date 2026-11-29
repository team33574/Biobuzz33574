package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.turrettesting;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Turret Tracking Test")
public class turretTrackingTest extends OpMode {
    private turretv1 turret;
    private boolean tracking = true;

    @Override
    public void init() {
        turret = new turretv1(hardwareMap);
        telemetry.addLine("A = toggle tracking, B = center, D-pad L/R = trim center");
        telemetry.update();
    }

    @Override
    public void start() { turret.start(); }

    @Override
    public void loop() {
        if (gamepad1.aWasPressed()) tracking = !tracking;
        if (gamepad1.bWasPressed()) turret.center();
        if (gamepad1.dpadLeftWasPressed())  turret.trimCenter(-0.005);
        if (gamepad1.dpadRightWasPressed()) turret.trimCenter(0.005);

        boolean locked = tracking && turret.track();

        telemetry.addData("Tracking", tracking);
        telemetry.addData("Target visible", turret.hasTarget());
        telemetry.addData("Locked", locked);
        telemetry.addData("tx error (deg)", "%.2f", turret.getError());
        telemetry.addData("Turret angle (deg)", "%.1f", turret.getAngle());
        telemetry.addData("At limit", turret.isAtLimit());
        telemetry.addData("centerPos", "%.3f", turret.getCenterPos());
        telemetry.update();
    }

    @Override
    public void stop() { turret.stop(); }
}