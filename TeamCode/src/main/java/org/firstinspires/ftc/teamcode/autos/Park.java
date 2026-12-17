package org.firstinspires.ftc.teamcode.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.autos.constants.AutoPoses;
import org.firstinspires.ftc.teamcode.autos.utils.Actions;

@Autonomous(name = "Park Auto", group = "Autonomous")
public class Park extends LinearOpMode {
    private final Actions actions = new Actions();

    private boolean isRed = false;

    @Override
    public void runOpMode() {
        actions.init(this, AutoPoses.Start_Pose_Far, isRed);

        try {
            while (opModeInInit() && !isStopRequested()) {
                if (gamepad1.aWasPressed()) {
                    isRed = !isRed;
                    actions.setAlliance(isRed);
                }

                telemetry.addLine("lets js park :(");
                telemetry.addData("Alliance", isRed ? "RED" : "BLUE");
                telemetry.addLine("A: Switch alliance");
                telemetry.update();

                idle();
            }

            if (isStopRequested()) return;

            runAuto();
        } finally {
            actions.stop();
        }
    }

    private void runAuto() {
        actions.setStep("Parking");

        actions.driveThrough(
                actions.getPose(),
                AutoPoses.PARK_BLUE_START,
                AutoPoses.PARK_BLUE_CONTROL,
                AutoPoses.PARK_BLUE_END
        );

        actions.setStep("Done");
    }
}
