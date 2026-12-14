package org.firstinspires.ftc.teamcode.DragonsPathing.OpMode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.DragonsPathing.Pathing.Follower;
import org.firstinspires.ftc.teamcode.DragonsPathing.Pathing.HeadingMode;
import org.firstinspires.ftc.teamcode.DragonsPathing.Pathing.Path;
import org.firstinspires.ftc.teamcode.DragonsPathing.Pathing.PathType;
import org.firstinspires.ftc.teamcode.DragonsPathing.Pathing.Point;

@TeleOp(name = "LQR TUNER")
public class LQRTuner extends OpMode {
    private int caso;
    ElapsedTime time;
    Follower follower;
    Point p0, p1;
    Path path1;

    public void init() {

        p0 = new Point(0, 0,  0);
        p1 = new Point(30, 30, 0);

        path1 = new Path(PathType.P2P, HeadingMode.CONSTANT, p0, p1);

        time = new ElapsedTime();

        follower = new Follower(hardwareMap, p0.getX(), p0.getY(), p0.getHeading());

        telemetry.addLine("init feito");
    }

    public void start() {
        resetRuntime();
        caso = 1;
        time.reset();
        time.startTime();
    }

    public void loop() {

        follower.update();

        follower.update();
        if (caso == 1) {
            follower.followPath(path1, telemetry);
            if (!follower.followerIsBusy()) {
                caso = 1;
            }
        }



        telemetry.addData("Tempo", time);
        telemetry.addData("Caso:", caso);
        telemetry.update();
    }

    public void stop() {
    }
}