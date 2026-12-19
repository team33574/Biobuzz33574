package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.auto.leahauto;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.paths.interpolator.Interpolator;

import static com.pedropathing.ivy.Scheduler.schedule;

public class twotipsafetyautopaths {

    private final PoseFactory poseFactory = PoseFactory.degrees();
    public final Pose start = poseFactory.of(58.8819, 8.8646, 90);
    private final Pose shoot1 = poseFactory.of(58.7632, 23.4417, 90);
    private final Pose intakepos1Start = poseFactory.of(58.7632, 23.4417, 90);
    private final Pose intakepos1 = poseFactory.of(9.968, 16.2858, 270);
    private final Pose intakepos1Control1 = poseFactory.of(21.7221, 35.7139, 0);
    private final Pose intake1 = poseFactory.of(7.5, 10.3, 270);
    private final Pose shoot2 = poseFactory.of(59, 118, -90);
    private final Pose shoot2Control1 = poseFactory.of(10.5716, 21.8575, 0);
    private final Pose shoot2Control2 = poseFactory.of(22, 113, 0);
    private final Pose flowerpos1Start = poseFactory.of(35.3955, 130.0409, 270);
    private final Pose flowerpos1 = poseFactory.of(46.9844, 118.283, 90);
    private final Pose flowerpos1Control1 = poseFactory.of(41.3686, 115.9318, 0);
    private final Pose flower2 = poseFactory.of(47.7908, 128.1663, 90);
    private final Pose shoot3Start = poseFactory.of(46.7908, 129.1663, 90);
    private final Pose shoot3 = poseFactory.of(58.9489, 118.1915, 270);
    private final Pose shoot3Control1 = poseFactory.of(44.7868, 93.0901, 0);
    private final Pose shoot3Segment1Heading = poseFactory.of(58.9489, 118.1915, 90);
    private final Pose shoot3Segment2Start = poseFactory.of(58.9489, 118.1915, 90);
    private final Pose shoot3Segment2End = poseFactory.of(58.9489, 118.1915, 270);
    //private final Pose shoot3 = poseFactory.of(59, 118, -90);
    //private final Pose shoot3Control1 = poseFactory.of(49.3978, 111.5341, 0);
    private final Pose flowerpos2Start = poseFactory.of(35.3175, 130.0071, 270);
    private final Pose flowerpos2 = poseFactory.of(23.1823, 46.7579, 180);
    private final Pose flowerpos2Control1 = poseFactory.of(9, 75, 0);
    private final Pose flower2_2 = poseFactory.of(12.5, 46.8478, 180);
    private final Pose shoot4Start = poseFactory.of(12.8118, 46.8478, 180);
    private final Pose shoot4 = poseFactory.of(59.0587, 118.9433, 270);
    private final Pose shoot4Control1 = poseFactory.of(44.7047, 36.1786, 0);
    private final Pose shoot4Control2 = poseFactory.of(0, 86.1451, 0);

    private final Pose park = poseFactory.of(16, 92, 0);
    private final Pose parkControl1 = poseFactory.of(9.8381, 56.3989, 0);

    public Path shoot1() {
        return Paths.line(start, shoot1).linear(start, shoot1);
    }

    public Path intakepos1() {
        return Paths.curve(intakepos1Start, intakepos1Control1, intakepos1).linear(intakepos1Start, intakepos1);
    }

    public Path intake1() {
        return Paths.line(intakepos1, intake1).constant(intake1);
    }

    public Path shoot2() {
        return Paths.curve(intake1, shoot2Control1, shoot2Control2, shoot2).linear(intake1, shoot2);
    }

    public Path flowerpos1() {
        return Paths.curve(shoot2, flowerpos1Control1, flowerpos1).linear(flowerpos1Start, flowerpos1);
    }

    public Path flower2() {
        return Paths.line(flowerpos1, flower2).constant(flower2);
    }

    public Path shoot3() {
        //return Paths.curve(shoot3Start, shoot3Control1, shoot3).linear(shoot3Start, shoot3);
        return Paths.curve(flower2, shoot3Control1, shoot3).heading(Interpolator.piecewise().until(0.9999, Interpolator.constant(shoot3Segment1Heading)).until(1, Interpolator.linear(shoot3Segment2Start, shoot3Segment2End)));

    }

    public Path flowerpos2() {
        return Paths.curve(shoot3Segment2End, flowerpos2Control1, flowerpos2).linear(flowerpos2Start, flowerpos2);
    }

    public Path flower2_2() {
        return Paths.line(flowerpos2, flower2_2).constant(flower2_2);
    }

    public Path shoot4() {
        return Paths.curve(shoot4Start, shoot4Control1, shoot4Control2, shoot4).linear(shoot4Start, shoot4);
    }

    public Path park() {
        return Paths.line(shoot4, park).constant(park);
    }
}
