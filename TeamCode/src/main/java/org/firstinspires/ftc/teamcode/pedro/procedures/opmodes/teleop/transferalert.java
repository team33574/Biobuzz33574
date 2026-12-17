package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.teleop;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.util.ElapsedTime;

@Config
public class transferalert {
    public static double ERROR_LIMIT = 600;     // ticks/sec of velocity error threshold
    public static double SPINUP_GRACE_S = 0.5;  // ignore the error right after starting
    public static double DEBOUNCE_S = 0.15;     // error must stay under the limit this long
    public static double COOLDOWN_S = 0.8;      // minimum time between rumbles
    public static int RUMBLE_MS = 250;

    private final intakeclass transfer;
    private final ElapsedTime runTimer = new ElapsedTime();
    private final ElapsedTime underTimer = new ElapsedTime();
    private final ElapsedTime cooldown = new ElapsedTime();
    private boolean wasRunning = false;

    public transferalert(intakeclass transfer) {
        this.transfer = transfer;
    }

    public boolean update(Gamepad pad) {
        double target = transfer.getTargetVelocity();
        boolean running = target != 0.0;

        if (running && !wasRunning) runTimer.reset();
        wasRunning = running;

        // Changed > to < so it triggers when error is UNDER ERROR_LIMIT
        boolean under = running
                && runTimer.seconds() > SPINUP_GRACE_S
                && Math.abs(target - transfer.getVelocity()) < ERROR_LIMIT;

        if (!under) {
            underTimer.reset();
            return false;
        }

        if (underTimer.seconds() > DEBOUNCE_S && cooldown.seconds() > COOLDOWN_S) {
            pad.rumble(RUMBLE_MS);
            cooldown.reset();
            return true;
        }
        return false;
    }

    public double getError() {
        return Math.abs(transfer.getTargetVelocity() - transfer.getVelocity());
    }
}
