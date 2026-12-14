package org.firstinspires.ftc.teamcode.DragonsPathing.Localizer;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

public final class Localizer {
    public static double xOffset = -2.5;
    public static double yOffset = -6.8;
    GoBildaPinpointDriver.EncoderDirection directionX = GoBildaPinpointDriver.EncoderDirection.FORWARD;
    GoBildaPinpointDriver.EncoderDirection directionY = GoBildaPinpointDriver.EncoderDirection.REVERSED;
    public GoBildaPinpointDriver pinpoint;
    public double x;
    public double y;
    public double heading;
    private Pose2D initialPose;
    private boolean initialPoseApplied = false;


    public Localizer(HardwareMap hardwareMap, double x, double y, double heading, double conversorX, double conversorY) {
        configurePinpoint(hardwareMap, x * conversorX, y * conversorY, heading);
    }

    public void configurePinpoint(HardwareMap hardwareMap, double x, double y, double heading) {

        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, "pinpoint");

        pinpoint.setOffsets(xOffset, yOffset, DistanceUnit.CM);

        pinpoint.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);

        pinpoint.setEncoderDirections(directionX, directionY);

        initialPose = new Pose2D(DistanceUnit.CM, x, y, AngleUnit.DEGREES, heading);

        initialPoseApplied = false;

        pinpoint.resetPosAndIMU();
    }

    public Pose2D getPose() {

        pinpoint.update();

        if (!initialPoseApplied && pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY) {

            pinpoint.setPosition(initialPose);

            initialPoseApplied = true;

            pinpoint.update();
        }

        x = pinpoint.getPosX(DistanceUnit.CM);
        y = pinpoint.getPosY(DistanceUnit.CM);
        heading = pinpoint.getHeading(AngleUnit.DEGREES);

        return new Pose2D(DistanceUnit.CM, x, y, AngleUnit.DEGREES, heading);
    }


    public double getX(){return x;}

    public double getY(){return y;}

    public double getHeading(){return heading;}

    public double getVelocityXVector(){return pinpoint.getVelX(DistanceUnit.CM);}

    public double getVelocityYVector(){return pinpoint.getVelY(DistanceUnit.CM);}

    public double getAngularVelocity(){return pinpoint.getHeadingVelocity(UnnormalizedAngleUnit.DEGREES);}

}



