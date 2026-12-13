package org.firstinspires.ftc.teamcode.utils;

import org.firstinspires.ftc.teamcode.utils.Limelight;

public class VelocityTuner {
    private final double baseVelocity;
    private final double rate;

    public VelocityTuner(double baseVelocity, double rate) {
        this.baseVelocity = baseVelocity;
        this.rate = rate;
    }

    public double getVelocity(Limelight limelight, int tagID){
        return getVelocity(limelight.tagDistance(tagID));
    }

    public double getVelocity(double distance){
        if (!Double.isFinite(distance)) return 2450;
        return baseVelocity + rate*distance;
        // basevel = -400
        // distance @ reg shoot pos = 700
    }



}
