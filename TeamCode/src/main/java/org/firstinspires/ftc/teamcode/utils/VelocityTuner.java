package org.firstinspires.ftc.teamcode.utils;

public class VelocityTuner {
    private final double a, b, c;

    public VelocityTuner(double a, double b, double c) {
        this.a = a;
        this.b = b;
        this.c = c;
    }

    public double getVelocity(double distance){
        if (!Double.isFinite(distance)) return 2450;
        return c + a*distance*distance + b*distance;
        // basevel = -400
        // distance @ reg shoot pos = 700
    }



}
