package org.firstinspires.ftc.teamcode.pedro.procedures.limelight;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

import java.util.List;

public class llfunc{

    private Limelight3A limelight3A;
    public llfunc(Limelight3A limelight3A){
        this.limelight3A = limelight3A;
    }    private double CAMERA_HEIGHT_CM = 26.5;

    private double CAMERA_ANGLE = 4;

    private double GOAL_HEIGHT = 74.95;
    private double distance = 0;

    /*@Override
    public void init(){//define limeligght
        limelight3A = hardwareMap.get(Limelight3A.class, "limelight");
        limelight3A.pipelineSwitch(0);
    }

    public void start(){
        limelight3A.start();

    }*/
    public double getDistance(){
        LLResult llResult = limelight3A.getLatestResult();
        if (llResult == null || !llResult.isValid()){
            return -1;
        }
        double ty = llResult.getTy();
        double angleToTarget = CAMERA_ANGLE + ty;
        double heightDifference = GOAL_HEIGHT - CAMERA_HEIGHT_CM;
        return heightDifference/Math.tan(Math.toRadians(angleToTarget));

    }

    public double giveTy(){
        LLResult llResult = limelight3A.getLatestResult();
        if (llResult == null || !llResult.isValid()){
            return -1;
        }
        return llResult.getTy();
    }

    public double giveTx(){
        LLResult llResult = limelight3A.getLatestResult();
        if (llResult == null || !llResult.isValid()){
            return Double.NaN;
        }
        return llResult.getTx();
    }
    public Pose3D getBotPose(){
        LLResult llResult = limelight3A.getLatestResult();

        if (llResult == null || !llResult.isValid()){
            return null;
        }
        Pose3D botpose = llResult.getBotpose();
        return botpose;
    }

    public int getId(){
        LLResult llResult = limelight3A.getLatestResult();
        if (llResult != null && llResult.isValid()){
            List<LLResultTypes.FiducialResult> fiducialResults = llResult.getFiducialResults();
            for (LLResultTypes.FiducialResult fr: fiducialResults){
                int tagId = fr.getFiducialId();
                return tagId;
            }
            return -1;
        }
        else{
            return -1;
        }
    }


}


