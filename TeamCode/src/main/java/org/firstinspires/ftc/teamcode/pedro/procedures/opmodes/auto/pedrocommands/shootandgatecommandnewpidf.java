package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.auto.pedrocommands;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.teleop.shooters.pollenshooterclass;

/**
 * Ivy commands for the pollen shooter. Wraps pollenshooterclass (flywheel PIDF) and the gate servo.
 *
 * IMPORTANT: call shooter.update() EVERY loop in your OpMode, outside of any command.
 * The flywheel PIDF has to keep running even when no shooter command is active.
 *
 *   init:  shooter = new pollenshootercommands(hardwareMap);
 *   loop:  follower.update();
 *          shooter.update();
 *          Scheduler.execute();
 */
@Config
public class shootandgatecommandnewpidf {

    public static double GATE_OPEN_POS = 0.3;
    public static double GATE_CLOSED_POS = 0.06;
    public static double SPINUP_TIMEOUT_S = 2; // give up waiting for speed after this long

    private final pollenshooterclass flywheel;
    private final Servo gate;
    private final ElapsedTime timeoutTimer = new ElapsedTime();

    public void closeGateNow() { gate.setPosition(GATE_CLOSED_POS); }
    public void openGateNow()  { gate.setPosition(GATE_OPEN_POS); }

    public shootandgatecommandnewpidf(HardwareMap hardwareMap) {
        flywheel = new pollenshooterclass(hardwareMap);
        gate = hardwareMap.get(Servo.class, "gate");
        gate.setPosition(GATE_CLOSED_POS);
    }

    /* update pidf, call per loop */
    public void update() {
        flywheel.update();
    }

    public Command spinUp() {
        return instant(flywheel::spinUp);
    }

    public Command stopFlywheel() {
        return instant(flywheel::stop);
    }

    public Command openGate() {
        return instant(() -> gate.setPosition(GATE_OPEN_POS));
    }

    public Command closeGate() {
        return instant(() -> gate.setPosition(GATE_CLOSED_POS));
    }
    public Command stopShooter() {
        return sequential(closeGate(), stopFlywheel());
    }

    // ---------------- Waiting ----------------
    public Command waitForSpeed() {
        return Command.build()
                .setStart(timeoutTimer::reset)
                .setDone(() -> flywheel.isAtSpeed() || timeoutTimer.seconds() > SPINUP_TIMEOUT_S);
    }

    public Command shoot() {
        return sequential(
                spinUp(),
                waitForSpeed(),
                openGate()
        );
    }

    public boolean isAtSpeed() { return flywheel.isAtSpeed(); }
    public double getVelocity() { return flywheel.getVelocity(); }
    public double getTargetVelocity() { return flywheel.getTargetVelocity(); }
}