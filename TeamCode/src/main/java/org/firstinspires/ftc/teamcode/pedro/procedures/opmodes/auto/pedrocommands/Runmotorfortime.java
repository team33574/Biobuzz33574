package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.auto.pedrocommands;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.*;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.Set;

public class Runmotorfortime implements Command {
    private final DcMotor motor;
    private final double power;
    private final double durationSeconds;
    private final ElapsedTime timer;

    public Runmotorfortime(DcMotor motor, double targetpower, double durationSeconds){
        this.motor = motor;
        this.power = targetpower;
        this.durationSeconds = durationSeconds;
        this.timer = new ElapsedTime();
    }

    @Override
    public void start() {
        timer.reset();
    }

    @Override
    public void execute() {
        motor.setPower(power);
    }

    @Override
    public boolean done() {
        return timer.seconds() >= durationSeconds;
    }

    @Override
    public void end(EndCondition endCondition) {
        motor.setPower(0);
    }

    @Override
    public Set<Object> requirements() {
        return Set.of(motor);
    }

    @Override
    public int priority() {
        return 0;
    }

    @Override
    public InterruptedBehavior interruptedBehavior() {
        return InterruptedBehavior.END;
    }

    @Override
    public BlockedBehavior blockedBehavior() {
        return BlockedBehavior.CANCEL;
    }

    @Override
    public ConflictBehavior conflictBehavior() {
        return ConflictBehavior.OVERRIDE;
    }
}