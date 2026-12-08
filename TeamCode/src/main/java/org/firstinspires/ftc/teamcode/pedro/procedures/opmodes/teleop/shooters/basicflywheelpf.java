package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.teleop.shooters;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp
public class basicflywheelpf extends OpMode {

    public DcMotorEx shooter1;
    public DcMotorEx shooter2;

    //public DcMotorEx shooter2;
    public double lowVelocity = 1300;
    public double highVelocity = 1480;
    public double highVelocity2 = 1500;
    private Servo pollengate;

    double curTargetVelocity = highVelocity;
    double curTargetVelocity2 = highVelocity2;

    double[] stepSizes = {10.0, 1.0, 0.1, 0.001, 000.1};
    int stepIndex = 1;

    double F = 0;//13.486;
    double P = 0;//74.073;
    double F2 = 0;
    double P2 = 0;
    public DcMotor intake;
    public DcMotor transfer;
    private boolean gateOpen = false;
    private static final double READY_TOL = 40;


    @Override
    public void init(){
        shooter1 = hardwareMap.get(DcMotorEx.class, "pollenshooter");
        shooter2 = hardwareMap.get(DcMotorEx.class, "nectarshooter");
        intake = hardwareMap.get(DcMotor.class, "intake");
        transfer = hardwareMap.get(DcMotor.class, "transfer");


        //shooter2 = hardwareMap.get(DcMotorEx.class,"s2");

        shooter1.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        //shooter2.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        shooter1.setDirection(DcMotorSimple.Direction.FORWARD);
        shooter2.setDirection(DcMotorSimple.Direction.FORWARD);
        intake.setDirection(DcMotorSimple.Direction.FORWARD);
        transfer.setDirection(DcMotorSimple.Direction.FORWARD);

        //shooter2.setDirection(DcMotorSimple.Direction.FORWARD);

        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P,0,0,F);
        PIDFCoefficients pidfCoefficients1 = new PIDFCoefficients(P2,0,0,F2);

        shooter1.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
        shooter2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients1);
        pollengate = hardwareMap.get(Servo.class, "gate");
        pollengate.setPosition(1.0);

        telemetry.addLine("Init done");


    }

    @Override
    public void loop(){

        if (gamepad2.right_trigger_pressed){
            //intake.setPower(-1);
            transfer.setPower(-1);
        } else{
            //intake.setPower(0);
            transfer.setPower(0);
        }

        if (gamepad1.left_trigger_pressed){
            intake.setPower(-1);
        }else{
            intake.setPower(0);
        }

        if (gamepad1.a){
            gateOpen=true;
        }else{
            gateOpen =false;
        }

        pollengate.setPosition(gateOpen ? 0.3 : 0.06);

        /*

        if (gamepad1.yWasPressed()){
            if (curTargetVelocity == highVelocity){
                curTargetVelocity = lowVelocity;

            }else {
                curTargetVelocity = highVelocity;
                curTargetVelocity2 = highVelocity2;
        }*/

        if (gamepad1.bWasPressed()){
            stepIndex = (stepIndex + 1) % stepSizes.length;

        }

        if (gamepad1.dpadLeftWasPressed()){
            F += stepSizes[stepIndex];
        }
        if (gamepad1.dpadRightWasPressed()){
            F -= stepSizes[stepIndex];
        }
        if (gamepad1.dpadUpWasPressed()) {
            P += stepSizes[stepIndex];
        }
        if (gamepad1.dpadDownWasPressed()) {
            P -= stepSizes[stepIndex];
        }
//controller 2
        if (gamepad2.dpadLeftWasPressed()){
                F2 += stepSizes[stepIndex];
            }
        if (gamepad2.dpadRightWasPressed()){
                F2 -= stepSizes[stepIndex];
            }
        if (gamepad2.dpadUpWasPressed()) {
                P2 += stepSizes[stepIndex];
            }
        if (gamepad2.dpadDownWasPressed()) {
                P2 -= stepSizes[stepIndex];
            }

        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(P,0,0,F);
        PIDFCoefficients pidfCoefficients1 = new PIDFCoefficients(P2,0,0,F2);

        shooter1.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
        shooter2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients1);

        //shooter2.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);


        shooter1.setVelocity(curTargetVelocity);
        shooter2.setVelocity(curTargetVelocity2);

        //shooter2.setVelocity(curTargetVelocity);

        double curVelocity = shooter1.getVelocity();
        double curVelocity2 = shooter2.getVelocity();
        double error = curTargetVelocity - curVelocity;
        double error2 = curTargetVelocity2 - curVelocity2;


            //telemetry
        telemetry.addData("target vel", curTargetVelocity);
        telemetry.addData("current vel", "%.4f", curVelocity);
        telemetry.addData("error", "%.4f", error);
        telemetry.addData("tuning P", "%.4f (DPad Up/Down)", P);
        telemetry.addData("tuning F", "%.4f (DPad Left/Right", F);

            telemetry.addData("target vel nectar", curTargetVelocity2);
            telemetry.addData("current vel nectar", "%.4f", curVelocity2);
            telemetry.addData("error nectar", "%.4f", error2);
            telemetry.addData("tuning P nectar", "%.4f (DPad2 Up/Down)", P2);
            telemetry.addData("tuning F nectar", "%.4f (DPad2 Left/Right", F2);

        telemetry.addData("Step Size", "%.4f (B Button)", stepSizes[stepIndex]);
    }
}
