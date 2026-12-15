package org.firstinspires.ftc.teamcode.pedro.procedures.opmodes.auto;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

public class autobluerykenposes {
    private final PoseFactory poseFactory = PoseFactory.degrees();

    public final Pose bluestartpose = poseFactory.of(83.0896, 133.0733, -90);
    private final Pose shoot1 = poseFactory.of(82.5132, 116.8347, -90);
    private final Pose flowerpickup1Start = poseFactory.of(82.5132, 116.8347, -90);
    private final Pose flowerpickup1 = poseFactory.of(111.2525, 94.7609, 0);
    private final Pose flowerpickup1Control1 = poseFactory.of(106.9369, 133.4479, 0);
    private final Pose flowerintake1Start = poseFactory.of(111.2525, 94.7609, 0);
    private final Pose flowerintake1 = poseFactory.of(127.3811, 94.5382, 0);
    private final Pose shoot2Start = poseFactory.of(127.3811, 94.5382, 0);
    private final Pose shoot2 = poseFactory.of(83.7364, 20.6372, 90);
    private final Pose shoot2Control1 = poseFactory.of(90.0188, 107.1848, 0);
    private final Pose shoot2Control2 = poseFactory.of(124.7851, 63.113, 0);
    private final Pose shoot2Control3 = poseFactory.of(126.8024, 21.0071, 0);
    private final Pose shoot2Control4 = poseFactory.of(112.8108, 7.0149, 0);
    private final Pose flower2Start = poseFactory.of(83.7364, 20.6372, 90);
    private final Pose flower2 = poseFactory.of(94.467, 11.9352, -90);
    private final Pose flower2Control1 = poseFactory.of(100.2536, 55.5755, 0);
    private final Pose flowerintake2Start = poseFactory.of(94.467, 11.9352, -90);
    private final Pose flowerintake2 = poseFactory.of(94.088, 10.2138, -90);
    private final Pose flowerintake2Control1 = poseFactory.of(95.3157, 50.9131, 0);
    private final Pose shoot3Start = poseFactory.of(94.088, 10.2138, -90);
    private final Pose shoot3 = poseFactory.of(83.8365, 20.1959, 90);
    private final Pose shoot3Control1 = poseFactory.of(100.5643, 52.9874, 0);
    private final Pose parkStart = poseFactory.of(83.8365, 20.1959, 0);
    public final Pose blueparkpos = poseFactory.of(128.864, 25.857, -90);
    public Path shoot1() {
        return Paths.line(bluestartpose, shoot1).linear(bluestartpose, shoot1);
    }

    public Path flowerpickup1() {
        return Paths.curve(flowerpickup1Start, flowerpickup1Control1, flowerpickup1).linear(flowerpickup1Start, flowerpickup1);
    }

    public Path flowerintake1() {
        return Paths.line(flowerintake1Start, flowerintake1).linear(flowerintake1Start, flowerintake1);
    }

    public Path shoot2() {
        return Paths.curve(shoot2Start, shoot2Control1, shoot2Control2, shoot2Control3, shoot2Control4, shoot2).linear(shoot2Start, shoot2);
    }

    public Path flower2() {
        return Paths.curve(flower2Start, flower2Control1, flower2).linear(flower2Start, flower2);
    }

    public Path flowerintake2() {
        return Paths.curve(flowerintake2Start, flowerintake2Control1, flowerintake2).linear(flowerintake2Start, flowerintake2);
    }

    public Path shoot3() {
        return Paths.curve(shoot3Start, shoot3Control1, shoot3).linear(shoot3Start, shoot3);
    }

    public Path park() {
        return Paths.line(parkStart,  blueparkpos).linear(parkStart, blueparkpos);
    }

}

