package org.firstinspires.ftc.teamcode.testing;

import com.bylazar.telemetry.JoinedTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subcomponents.FlowerIntake;
import org.firstinspires.ftc.teamcode.utils.TylerMath;

import java.util.List;

@TeleOp (name = "Flower Test", group = "Testing")
public class FlowerTest extends LinearOpMode {
    FlowerIntake flowerIntake = new FlowerIntake();

    List<LynxModule> allHubs;

    ElapsedTime elapsedTime = new ElapsedTime();
    JoinedTelemetry pTelemetry = new JoinedTelemetry(telemetry,
            PanelsTelemetry.INSTANCE.getFtcTelemetry());

    double position = 0;

    @Override
    public void runOpMode() {

        allHubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : allHubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        flowerIntake.init(hardwareMap);

        flowerIntake.setPosition(position);

        waitForStart();
        elapsedTime.reset();

        while (opModeIsActive()) {
            flowerIntake.setPosition(position);

            if (gamepad1.aWasPressed()) {
                position += 0.025;
            }

            if (gamepad1.bWasPressed()) {
                position -= 0.025;
            }

            TylerMath.clamp(position, 0, 1);

            pTelemetry.addData("pos", position);
            pTelemetry.update();
        }
    }
}
