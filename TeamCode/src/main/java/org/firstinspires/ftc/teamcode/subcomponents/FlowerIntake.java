package org.firstinspires.ftc.teamcode.subcomponents;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.utils.RobotConstants;

public class FlowerIntake {
    private Servo FlowerIntake1;
    private Servo FlowerIntake2;

    public void init(HardwareMap hardwareMap) {
        FlowerIntake1 = hardwareMap.get(Servo.class, RobotConstants.FlowerName1);
        FlowerIntake2 = hardwareMap.get(Servo.class, RobotConstants.FlowerName2);
    }

    public void setPosition(double position) {
        FlowerIntake1.setPosition(position);
        FlowerIntake2.setPosition(1 - position);
    }

    public double getPosition() {
        return FlowerIntake1.getPosition();
    }
}
