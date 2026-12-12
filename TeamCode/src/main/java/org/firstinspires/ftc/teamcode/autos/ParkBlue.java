package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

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

import org.firstinspires.ftc.teamcode.autos.constants.AutoPoses;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "ParkBlue", group = "Autonomous")
public class ParkBlue extends LinearOpMode {

    private Follower follower;

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(AutoPoses.PARK_BLUE_START);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            savePoseToBlackboard();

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

    public Path path1() {
        return Paths.curve(AutoPoses.PARK_BLUE_START, AutoPoses.PARK_BLUE_CONTROL, AutoPoses.PARK_BLUE_END).linear(AutoPoses.PARK_BLUE_START, AutoPoses.PARK_BLUE_END);
    }

    private void savePoseToBlackboard() {
        Pose pose = follower.pose();

        blackboard.put("x", pose.x());
        blackboard.put("y", pose.y());
        blackboard.put("heading", Math.toDegrees(pose.heading()));
        blackboard.put("yawPos", 0.0);
    }
}
