package org.firstinspires.ftc.teamcode.DragonsPathing.Math;


import org.firstinspires.ftc.teamcode.DragonsPathing.Config.FollowerConstants;
import org.firstinspires.ftc.teamcode.DragonsPathing.Pathing.Point;

public final class PathMath {
    public PathMath(){}

    public static double normalizeAngle(double angle) {
        while (angle > 180) {angle -= 360;}
        while (angle < -180) {angle += 360;}
        return angle;
    }
    public Point normalizeVector(Point vector){
        double x = vector.getX();
        double y = vector.getY();
        double lenght = Math.hypot(x, y);
        double xn = x/lenght;
        double yn = y/lenght;

        return new Point(xn, yn, 0);
    }

    public Point getNormal(Point vector){
        double x = -vector.getY();
        double y = vector.getX();

        return new Point(x, y, 0);
    }

    public double getMaxSpeed(double heading){
        double hRad = Math.toRadians(heading);
        double cos2 = Math.pow(Math.cos(hRad), 2);
        double sin2 = Math.pow(Math.sin(hRad), 2);

        double value1 = cos2 / Math.pow(FollowerConstants.maxVx, 2);
        double value2 = sin2 / Math.pow(FollowerConstants.maxVy, 2);

        double denominator = Math.sqrt(value1 + value2);

        double maxSpeed = 1 / denominator;

        return maxSpeed;
    }

    public double getMaxBreak(double heading){
        double hRad = Math.toRadians(heading);
        double cos2 = Math.pow(Math.cos(hRad), 2);
        double sin2 = Math.pow(Math.sin(hRad), 2);

        double value1 = cos2 / Math.pow(FollowerConstants.maxBx, 2);
        double value2 = sin2 / Math.pow(FollowerConstants.maxBy, 2);

        double denominator = Math.sqrt(value1 + value2);

        double maxBreakCapacity = 1 / denominator;

        return maxBreakCapacity;
    }

    public double getNormalError(Point normal, Point curve, Point robot){
        double xError = curve.getX() - robot.getX();
        double yError = curve.getY() - robot.getY();

        double error = (xError * normal.getX()) + (yError * normal.getY());
        return error;
    }
}
