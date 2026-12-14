package org.firstinspires.ftc.teamcode.DragonsPathing.Controllers;

import org.firstinspires.ftc.teamcode.DragonsPathing.Math.PathMath;

public class PIDF {
    private double kp;
    private double ki;
    private double kd;
    private double kS;
    private double integral = 0;
    private double previousError = 0;
    private long previousTime;
    private boolean firstRun = true;
    private double minIntegral = Double.NEGATIVE_INFINITY;
    private double maxIntegral = Double.POSITIVE_INFINITY;
    private double minOutput = -1;
    private double maxOutput = 1;
    private double tolerance = 0;
    public PIDF(double kp, double ki, double kd, double kS) {
        this.kp = kp;
        this.ki = ki;
        this.kd = kd;
        this.kS = kS;
    }

    public double calculate(double setPoint, double actual) {
        double error = setPoint - actual;
        return calculateFromError(error, false);
    }

    public double calculateAngle(double setPoint, double actual) {
        double error = PathMath.normalizeAngle(setPoint - actual);
        return calculateFromError(error, true);
    }

    private double calculateFromError(double error, boolean circular) {

        long currentTime = System.nanoTime();

        if (firstRun) {
            previousError = error;
            previousTime = currentTime;
            firstRun = false;
            return clamp(kp * error + feedforward(error));
        }

        double dt = (currentTime - previousTime) / 1e9;

        if (dt <= 0) {
            return clamp(kp * error + feedforward(error));
        }

        double proportional = kp * error;

        integral += error * dt;

        integral = Math.max(minIntegral, Math.min(maxIntegral, integral));

        double integralOutput = ki * integral;

        double errorDifference = error - previousError;

        if (circular) {
            errorDifference = PathMath.normalizeAngle(errorDifference);
        }

        double derivative = errorDifference / dt;

        double derivativeOutput = kd * derivative;

        double feedforwardOutput = feedforward(error);

        previousError = error;
        previousTime = currentTime;

        return clamp(proportional + integralOutput + derivativeOutput + feedforwardOutput);
    }

    private double feedforward(double error) {

        if (Math.abs(error) <= tolerance) {
            return 0;
        }

        return Math.copySign(kS, error);
    }

    private double clamp(double value) {
        return Math.max(minOutput, Math.min(maxOutput, value));
    }

    public void reset() {
        integral = 0;
        previousError = 0;

        previousTime = 0;
        firstRun = true;
    }

    public void setTolerance(double tolerance) {
        this.tolerance = tolerance;
    }

    public void setIntegralLimits(double min, double max) {
        minIntegral = min;
        maxIntegral = max;
    }

    public void setOutputLimits(double min, double max) {minOutput = min;maxOutput = max;}

    public void setPIDF(double kp, double ki, double kd, double kS) {
        this.kp = kp;
        this.ki = ki;
        this.kd = kd;
        this.kS = kS;
    }
}