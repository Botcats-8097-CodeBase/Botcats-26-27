package org.firstinspires.ftc.teamcode.autos.utils;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.utils.PIDController;
import org.firstinspires.ftc.teamcode.utils.RobotConstants;
import org.firstinspires.ftc.teamcode.utils.TylerMath;

public class LimelightAim {
    private final PIDController turnController = RobotConstants.turnToGoalController;
    private final ElapsedTime timer = new ElapsedTime();

    public double update(double horizontalError) {
        if (!Double.isFinite(horizontalError)) {
            reset();
            return 0;
        }

        double elapsed = Math.max(timer.seconds(), 0.001);
        timer.reset();
        return TylerMath.clamp(turnController.update(horizontalError, elapsed), -1, 1);
    }

    public void reset() {
        turnController.reset();
        timer.reset();
    }
}
