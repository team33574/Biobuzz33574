package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.auto;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import org.firstinspires.ftc.teamcode.pedro.Constants;


public class autov1paths {
    private final PoseFactory poseFactory = PoseFactory.degrees();
    //private final Pose start = PoseFactory.of()

//    private final PoseFactory poseFactory = PoseFactory.degrees();
//
//    private final Pose shoot2 = poseFactory.of(82.3999, 133.6356, 90);
//    private final Pose shoot1 = poseFactory.of(82.2284, 125.4955, -90);
//    private final Pose pickupwall = poseFactory.of(133.9325, 135.9355, -90);
//    private final Pose pickupwallControl1 = poseFactory.of(123.8675, 61.2335, 0);
//    private final Pose shoot2_2Start = poseFactory.of(133.9325, 135.9355, -90);
//    private final Pose shoot2_2 = poseFactory.of(82.9694, 15.8241, 90);
//    private final Pose shoot2_2Control1 = poseFactory.of(110.5486, 20.0805, 0);
//    private final Pose pickupflower = poseFactory.of(94.8009, 10.0155, 90);
//    private final Pose pickupflowerControl1 = poseFactory.of(98.8328, 56.9541, 0);
//    private final Pose shoot3 = poseFactory.of(83.1009, 17.0749, 90);
//    private final Pose park = poseFactory.of(131.7016, 25.9369, 0);
//    public Pose getParkPose() { return park; }
//
//
//    public Pose getStartPose() { return shoot2; }
//
//    public Path shoot1Pose() {
//        return Paths.line(shoot2, shoot1).constant(shoot1);
//    }
//
//    public Path pickupwallPose() {
//        return Paths.curve(shoot1, pickupwallControl1, pickupwall).constant(pickupwall);
//    }
//
//    public Path shoot2Pose() {
//        return Paths.curve(shoot2_2Start, shoot2_2Control1, shoot2_2).linear(shoot2_2Start, shoot2_2);
//    }
//
//    public Path pickupflowerPose() {
//        return Paths.curve(shoot2_2, pickupflowerControl1, pickupflower).constant(pickupflower);
//    }
//
//    public Path shoot3Pose() {
//        return Paths.line(pickupflower, shoot3).constant(shoot3);
//    }
//    public Path parkPose() {
//        return Paths.line(shoot3, park).constant(park);
//    }


}

