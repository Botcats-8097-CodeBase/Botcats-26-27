package org.firstinspires.ftc.teamcode.subcomponents;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.utils.RobotConstants;

public class FlowerIntake {
    private Servo Flower;

    public void init(HardwareMap hardwareMap) {
        Flower = hardwareMap.get(Servo.class, RobotConstants.FlowerName);
    }

    public void setPosition(double position) {
        Flower.setPosition(position);
    }

    public double getPosition() {
        return Flower.getPosition();
    }
}
