package org.firstinspires.ftc.teamcode.DragonsPathing.Config;

public final class FollowerConstants {

    public FollowerConstants() {}

    //----TUNABLE---FOLLOWER-----\\
    public static double conversorX = 0.0;
    public static double conversorY = 0.0;
    public static double tBlend = 0.0;
    //---------------------------\\

    //----TUNABLE---ACCEL & DT----\\
    public static double dt = 0.0;
    public static double maxAx = 0.0;
    public static double maxAy = 0.0;
    public static double maxBx = 0.0;
    public static double maxBy = 0.0;
    public static double maxVx = 0.0;
    public static double maxVy = 0.0;
    //----------------------------\\

    //-------TUNABLE---LQR--------\\
    public static double qXpos = 0.0;
    public static double qXvel = 0.0;
    public static double qYpos = 0.0;
    public static double qYvel = 0.0;
    public static double rX = 0.0;
    public static double rY = 0.0;
    //----------------------------\\

    //----TUNABLE---HEADING-----\\
    public static double kpH = 0.0;
    public static double kdH = 0.0;
    public static double kiH = 0.0;
    public static double ksH = 0.0;
    //---------------------------\\

    //---TRUE IF YOU WANT TELEMETRY SHOWN---\\
    public static boolean telemetry = true;
    //---------------------------------------\\

}