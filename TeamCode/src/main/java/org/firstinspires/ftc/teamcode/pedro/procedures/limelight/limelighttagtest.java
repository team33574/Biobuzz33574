package org.firstinspires.ftc.teamcode.pedro.procedures.limelight;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "Limelight Raw Test")
public class limelighttagtest extends OpMode {
    private Limelight3A limelight3A;

    @Override
    public void init() {
        limelight3A = hardwareMap.get(Limelight3A.class, "limelight");
        limelight3A.pipelineSwitch(0);
        telemetry.addLine("Press Start, then hold the tag in view");
        telemetry.update();
    }

    @Override
    public void start() { limelight3A.start(); }

    @Override
    public void loop() {
        LLResult r = limelight3A.getLatestResult();
        telemetry.addData("result is null", r == null);
        if (r != null) {
            telemetry.addData("valid", r.isValid());
            telemetry.addData("pipeline index", r.getPipelineIndex());
            telemetry.addData("staleness (ms)", r.getStaleness());
            telemetry.addData("tx", "%.2f", r.getTx());
            telemetry.addData("tags seen", r.getFiducialResults().size());
        }
        telemetry.update();
    }

    @Override
    public void stop() { limelight3A.stop(); }
}