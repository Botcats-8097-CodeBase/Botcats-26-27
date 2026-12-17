package org.firstinspires.ftc.teamcode.autos;

import android.os.ParcelFileDescriptor;

import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.autos.constants.AutoPoses;
import org.firstinspires.ftc.teamcode.autos.utils.Actions;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Alliance Auto", group = "Autonomous")
public class Alliance extends LinearOpMode {
    private final Actions actions = new Actions();

    private static final double velA = 2160;
    private static final double velB = 2130;
    private static final double gardenSpeed = 0.4;


    private static final double PARK_DEADLINE = 23.0;
    private static final double FLOWER_START_DEADLINE = 16.0;
    private static final double AUTO_DEADLINE = 29.0;
    private static final double FEED_TIME = 3.0;

    private boolean isRed = false;
    private boolean isClose = true;

    private int tagA;
    private int tagB;


    @Override
    public void runOpMode() {
        actions.init(this, AutoPoses.Start_Pose_Far, isRed);

        try {
            while (opModeInInit() && !isStopRequested()) {
                if (gamepad1.aWasPressed()) {
                    isRed = !isRed;
                    actions.setAlliance(isRed);
                }
                if (gamepad1.bWasPressed()) {
                    isClose = !isClose;
                }

                telemetry.addLine("ALLIANCE PLS WORK WITH US!");
                telemetry.addData("Alliance", isRed ? "RED" : "BLUE");
                telemetry.addData("Position", isClose ? "CLOSE" : "FAR");
                telemetry.addData("Tag A", isRed ? 32 : 43);
                telemetry.addData("Tag B", isRed ? 35 : 40);
                telemetry.addLine("A: Switch alliance");
                telemetry.addLine("B: Switch starting pos");
                telemetry.update();

                idle();
            }

            if (opModeIsActive()) {
                actions.setPose(
                        isClose
                        ? AutoPoses.Start_Pose_Close
                        : AutoPoses.Start_Pose_Far
                );
                tagA = isRed ? 32 : 43;
                tagB = isRed ? 35 : 40;

                actions.resetAutoTimer();

                runAuto();
            }
        }
        finally {
            actions.stop();
        }
    }

    private void runAuto() {
        if (!isClose) {
            actions.setStep("SHOOT PRELOAD");
            actions.driveTo(AutoPoses.BLUE_SHOT_A);
            actions.shoot(velA, tagA);

            actions.setStep("GARDEN COLLECT");
            actions.driveTo(AutoPoses.BLUE_GARDEN_START);
            actions.intakeOn();

            actions.drive(actions.line(
                    AutoPoses.BLUE_GARDEN_START,
                    AutoPoses.BLUE_GARDEN_END
            ).with(Constants.foresightConfig.maxPathSpeed.at(gardenSpeed)));

            actions.drive(actions.line(
                    AutoPoses.BLUE_GARDEN_END,
                    AutoPoses.BLUE_GARDEN_END1
            ).with(Constants.foresightConfig.maxPathSpeed.at(gardenSpeed)));

            actions.hold(0.5);

            actions.driveThrough(
                    actions.getPose(),
                    AutoPoses.BLUE_FAR_SHOT_A_APPROACH,
                    AutoPoses.BLUE_SHOT_A
            );

            actions.intakeOff();


            boolean flowerCollected = false;

            while (actions.before(PARK_DEADLINE - FEED_TIME)) {

                actions.setStep("WAIT FOR ALLIANCE");
                if (!actions.waitForTag(tagA)) {
                    continue;
                }

                if (!actions.before(PARK_DEADLINE - FEED_TIME)) {
                    break;
                }

                actions.setStep("SHOOTING");
                actions.shoot(velA, tagA);

                if (flowerCollected || !actions.before(FLOWER_START_DEADLINE)) {
                    break;
                }

                actions.setStep("COLLECT FLOWER");
                actions.driveThrough(
                        actions.getPose(),
                        AutoPoses.BLUE_FAR_SHOT_A_APPROACH,
                        AutoPoses.BLUE_GARDEN_TO_B_VIA_1,
                        AutoPoses.BLUE_EAST_FLOWER_APPROACH
                );

                actions.collectFlower(AutoPoses.BLUE_EAST_FLOWER_PICKUP, AutoPoses.BLUE_EAST_FLOWER_APPROACH);

                flowerCollected = true;
                actions.driveThrough(
                        actions.getPose(),
                        AutoPoses.BLUE_GARDEN_TO_B_VIA_1,
                        AutoPoses.BLUE_FAR_SHOT_A_APPROACH,
                        AutoPoses.BLUE_SHOT_A
                );
            }

            actions.setStep("PARK");
            if (actions.before(AUTO_DEADLINE)) {
                actions.driveThrough(
                        actions.getPose(),
                        AutoPoses.BLUE_FAR_SHOT_A_APPROACH,
                        AutoPoses.BLUE_LOADING_VIA,
                        AutoPoses.BLUE_FAR_LOADING_ZONE
                );
            }
        }
        else {

            actions.setStep("WAIT FOR TAG");
            actions.driveTo(AutoPoses.BLUE_SHOT_B);

            boolean flowerCollected = false;
            while (actions.before(PARK_DEADLINE - FEED_TIME)) {

                actions.setStep("WAIT FOR TAG");
                if (!actions.waitForTag(tagB)) {
                    continue;
                }

                if (!actions.before(PARK_DEADLINE - FEED_TIME)) {
                    break;
                }

                actions.setStep("SHOOTING");
                actions.shoot(velB, tagB);

                if (flowerCollected || !actions.before(FLOWER_START_DEADLINE)) {
                    break;
                }

                actions.setStep("COLLECT FLOWER");
                actions.driveThrough(
                        actions.getPose(),
                        AutoPoses.BLUE_BOTTOM_FLOWER_TURN,
                        AutoPoses.BLUE_BOTTOM_FLOWER_APPROACH
                );

                actions.collectFlower(AutoPoses.BLUE_BOTTOM_FLOWER_PICKUP, AutoPoses.BLUE_BOTTOM_FLOWER_RETREAT);

                flowerCollected = true;
                actions.driveThrough(
                        actions.getPose(),
                        AutoPoses.BLUE_SHOT_B
                );
            }

            actions.setStep("PARK");
            if (actions.before(AUTO_DEADLINE)) {
                actions.driveThrough(
                        actions.getPose(),
                        AutoPoses.BLUE_LOADING_ZONE
                );
            }
        }
    }
}
