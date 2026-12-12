package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.auto.pedrocommands;

import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.*;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.Set;

public class shooterfortimepf implements Command {
    public DcMotorEx shooter1;
    public double targetVel;
    public double highVelocity = 1675;
    public double curTargetVelocity;
    double P=50;
    double F=12.7350;

    private final double durationSeconds;
    private final ElapsedTime timer;

    public shooterfortimepf(DcMotorEx shooter1, double curTargetVelocity, double durationSeconds){
        this.durationSeconds = durationSeconds;
        this.curTargetVelocity = curTargetVelocity;
        this.shooter1 = shooter1;
        this.timer = new ElapsedTime();
    }

    @Override
    public void start() {
        timer.reset();
        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P,0,0,F);
        shooter1.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
    }

    @Override
    public void execute() {
        shooter1.setVelocity(curTargetVelocity);
        double curVelocity = shooter1.getVelocity();
        double error = curTargetVelocity - curVelocity;

    }
    @Override
    public boolean done() {
        return timer.seconds() >= durationSeconds;
    }

    @Override
    public void end(EndCondition endCondition) {
        shooter1.setVelocity(0);
    }

    @Override
    public Set<Object> requirements() {
        return Set.of(shooter1);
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