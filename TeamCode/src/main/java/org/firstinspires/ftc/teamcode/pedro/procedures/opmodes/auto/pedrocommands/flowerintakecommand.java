package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.auto.pedrocommands;

import static com.pedropathing.ivy.commands.Commands.instant;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/*
   init:  flowerGate = new flowergatecommands(hardwareMap);
   auto:  flowerGate.lowerRamp(), flowerGate.raiseRamp()
 */
@Config
public class flowerintakecommand {

    public static double LOWER_POS = 0.78;
    public static double RAISE_POS = 0.4;

    private final Servo servo;

    public flowerintakecommand(HardwareMap hardwareMap) {
        servo = hardwareMap.get(Servo.class, "flower");
        servo.setPosition(RAISE_POS);
    }
    public void raiseNow() { servo.setPosition(RAISE_POS); }
    public void lowerNow() { servo.setPosition(LOWER_POS); }

    public Command lowerRamp() {
        return instant(() -> servo.setPosition(LOWER_POS));
    }

    public Command raiseRamp() {
        return instant(() -> servo.setPosition(RAISE_POS));
    }
}