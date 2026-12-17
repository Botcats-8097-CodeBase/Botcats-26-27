package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.autos.constants.AutoPoses;
import org.firstinspires.ftc.teamcode.autos.utils.Actions;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "Two Tip Auto", group = "Autonomous")
public class TwoTip extends LinearOpMode {
    private final Actions actions = new Actions();

    private static final double velA = 2160;
    private static final double velB = 2130;
    private static final double gardenSpeed = 0.4;

    private boolean isRed = false;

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

                telemetry.addLine("TWOTIPSSSSS");
                telemetry.addData("Alliance", isRed ? "RED" : "BLUE");
                telemetry.addData("Tag A", isRed ? 32 : 43);
                telemetry.addData("Tag B", isRed ? 35 : 40);
                telemetry.addLine("A: Switch alliance");
                telemetry.update();

                idle();
            }

            if (opModeIsActive()) {
                tagA = isRed ? 32 : 43;
                tagB = isRed ? 35 : 40;

                runAuto();
            }
        }
        finally {
            actions.stop();
        }
    }

    private void runAuto() {
        actions.setStep("SHOOT PRELOAD");

        actions.driveTo(AutoPoses.BLUE_SHOT_A);
        actions.shoot(velA, tagA);


        actions.setStep("GARDEN");

        actions.driveTo(AutoPoses.BLUE_GARDEN_START);
        actions.intakeOn();

        actions.drive(
                actions.line(AutoPoses.BLUE_GARDEN_START, AutoPoses.BLUE_GARDEN_END)
                        .with(Constants.foresightConfig
                                .maxPathSpeed.at(gardenSpeed))
        );

        actions.drive(
                actions.line(AutoPoses.BLUE_GARDEN_END, AutoPoses.BLUE_GARDEN_END1)
                        .with(Constants.foresightConfig
                                .maxPathSpeed.at(gardenSpeed))
        );

        actions.hold(0.5);


        actions.setStep("CHECK SHOT A");

        actions.driveThrough(
                actions.getPose(),
                AutoPoses.BLUE_LIMELIGHT_SHOT_A_APPROACH,
                AutoPoses.BLUE_SHOT_A
        );

        actions.intakeOff();

        boolean tagVisible = actions.waitForTag(tagA);

        if (!opModeIsActive()) return;

        if (tagVisible) {
            actions.setStep("SHOOT GARDEN AT A");
            actions.shoot(velA, tagA);
        }


        actions.setStep("CROSS FIELD");

        actions.driveTo(AutoPoses.BLUE_HIVE_CROSSING);

        if (tagVisible) {

            actions.driveTo(AutoPoses.BLUE_BOTTOM_FLOWER_APPROACH);

        } else {

            actions.setStep("SHOOT GARDEN AT B");

            actions.driveTo(AutoPoses.BLUE_SHOT_B);
            actions.shoot(velB, tagB);

            actions.driveThrough(
                    actions.getPose(),
                    AutoPoses.BLUE_BOTTOM_FLOWER_TURN,
                    AutoPoses.BLUE_BOTTOM_FLOWER_APPROACH
            );
        }


        actions.setStep("COLLECT FLOWER");

        actions.collectFlower(
                AutoPoses.BLUE_BOTTOM_FLOWER_PICKUP,
                AutoPoses.BLUE_BOTTOM_FLOWER_RETREAT
        );


        actions.setStep("SHOOT B");

        actions.driveThrough(
                actions.getPose(),
                AutoPoses.BLUE_BOTTOM_FLOWER_APPROACH,
                AutoPoses.BLUE_BOTTOM_FLOWER_TURN,
                AutoPoses.BLUE_SHOT_B
        );

        actions.shoot(velB, tagB);


        actions.setStep("PARK");

        actions.driveThrough(
                actions.getPose(),
                AutoPoses.BLUE_LOADING_VIA,
                AutoPoses.BLUE_LOADING_ZONE
        );

        actions.setStep("DONE");
    }
}
