package org.firstinspires.ftc.teamcode.DragonsPathing.OpMode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.DragonsPathing.Pathing.Follower;
import org.firstinspires.ftc.teamcode.DragonsPathing.Pathing.Point;

@TeleOp(name = "ARENA TUNER")
public class ArenaTuner extends LinearOpMode {
    DcMotorEx lf, rf, rr, lr;
    Point robot;
    Follower follower;
    @Override
    public void runOpMode() {

        follower = new Follower(hardwareMap, 0, 0, 0);

        waitForStart();

        while (opModeIsActive()) {

            follower.update();


            double x = follower.localizer.pinpoint.getPosX(DistanceUnit.CM);
            double y = follower.localizer.pinpoint.getPosY(DistanceUnit.CM);
            double heading = follower.localizer.pinpoint.getHeading(AngleUnit.DEGREES);


            telemetry.addData("X:", x);
            telemetry.addData("Y:", y);
            telemetry.addData("HEADING:", heading);
            telemetry.addLine();
            telemetry.addData("X CONVERSOR:", x / 100);
            telemetry.addData("Y CONVERSOR:", y / 100);
            telemetry.update();
        }
    }
}