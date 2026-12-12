package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.auto.pedrocommands;

import static com.qualcomm.robotcore.hardware.DcMotorSimple.Direction.FORWARD;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

public class shootandgatecommand {
    private final DcMotorEx pollenshooter, nectarshooter;
    private final Servo gate;

    // ---------- Config ----------
    private double targetVel1 = 1580;  // ps
    private double targetVel2 = 1700;  // ns

    private static final double P1 = 79.008, F1 = 11.1;  // ps
    private static final double P2 = 96,     F2 = 13;    // ns

    private static final double READY_TOL = 80;          // ticks/sec from target to count as ready
    private static final double GATE_OPEN = 0.65;
    private static final double GATE_CLOSED = 0;

    private boolean gateOpen = false;

    public shootandgatecommand(HardwareMap hw) {
        pollenshooter = hw.get(DcMotorEx.class, "ps");
        pollenshooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        pollenshooter.setDirection(FORWARD);

        nectarshooter = hw.get(DcMotorEx.class, "ns");
        nectarshooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        nectarshooter.setDirection(FORWARD);

        pollenshooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(P1, 0, 0, F1));
        nectarshooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(P2, 0, 0, F2));

        gate = hw.get(Servo.class, "gate");
        closeGate();
    }

    // ---------- Flywheels ----------
    public void spinUp() {
        pollenshooter.setVelocity(targetVel1);
        nectarshooter.setVelocity(targetVel2);
    }

    public void spinDown() {
        pollenshooter.setVelocity(0);
        nectarshooter.setVelocity(0);
    }

    public void setTargets(double vel1, double vel2) {//change speed dont use for auto
        targetVel1 = vel1;
        targetVel2 = vel2;
    }

    //when its ready to shoot
    public boolean isReady() {
        return Math.abs(targetVel1 - pollenshooter.getVelocity()) < READY_TOL
                && Math.abs(targetVel2 - nectarshooter.getVelocity()) < READY_TOL;
    }

    //gate bool
    public void openGate() {
        gate.setPosition(GATE_OPEN);
        gateOpen = true;
    }

    public void closeGate() {
        gate.setPosition(GATE_CLOSED);
        gateOpen = false;
    }

    // TeleOp

    public boolean update(boolean shootHeld) {//mshooting in tele
        boolean justOpened = false;
        if (shootHeld) {
            spinUp();
            if (!gateOpen && isReady()) {
                openGate();
                justOpened = true;
            }
        } else {
            spinDown();
            if (gateOpen) closeGate();
        }
        return justOpened;
    }

    // Telemetry
    public double getVelocity1() { return pollenshooter.getVelocity(); }
    public double getVelocity2() { return nectarshooter.getVelocity(); }
    public double getTarget1()   { return targetVel1; }
    public double getTarget2()   { return targetVel2; }
    public boolean isGateOpen()  { return gateOpen; }
}