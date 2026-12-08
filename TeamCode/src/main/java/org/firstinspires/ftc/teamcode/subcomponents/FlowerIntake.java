package org.firstinspires.ftc.teamcode.subcomponents;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.utils.RobotConstants;

public class FlowerIntake {
    private Servo FlowerIntake;

    public void init(HardwareMap hardwareMap) {
        FlowerIntake = hardwareMap.get(Servo.class, RobotConstants.FlowerName);
    }

    public void setPosition(double position) {
        FlowerIntake.setPosition(position);
    }

    public double getPosition() {
        return FlowerIntake.getPosition();
    }
}
