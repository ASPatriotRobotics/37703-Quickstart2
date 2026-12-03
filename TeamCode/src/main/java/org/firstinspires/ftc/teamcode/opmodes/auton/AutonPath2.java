package org.firstinspires.ftc.teamcode;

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
import com.pedropathing.paths.interpolator.Interpolator;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Auton Path TEST", group = "Autonomous")
public class AutonPath2 extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose begin = poseFactory.of(55.7828, 7.6623, -90);
    private final Pose startToGarden = poseFactory.of(9, 8, 180);
    private final Pose gardenToLeftSide = poseFactory.of(58, 136, 69.0525);
    private final Pose gardenToLeftSideSegment1Start = poseFactory.of(58, 136, 69.0525);
    private final Pose gardenToLeftSideSegment1End = poseFactory.of(36, 78, 69.0525);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, startToGarden()),
                follow(follower, gardenToLeftSide())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(begin);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path startToGarden() {
        return Paths.line(begin, startToGarden).linear(begin, startToGarden);
    }

    public Path gardenToLeftSide() {
        return Paths.line(startToGarden, gardenToLeftSide).heading(Interpolator.piecewise().until(0.455, Interpolator.linear(gardenToLeftSideSegment1Start, gardenToLeftSideSegment1End)).until(1, Interpolator.tangent));
    }
}
