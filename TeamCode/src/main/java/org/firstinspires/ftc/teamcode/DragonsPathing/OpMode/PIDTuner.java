package org.firstinspires.ftc.teamcode.DragonsPathing.OpMode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.DragonsPathing.Pathing.Follower;
import org.firstinspires.ftc.teamcode.DragonsPathing.Pathing.Point;
import org.firstinspires.ftc.teamcode.DragonsPathing.Tuning.dtTuning;

@TeleOp(name = "PID TUNER")
public class PIDTuner extends OpMode {
    private int caso;
    ElapsedTime time;
    dtTuning dt;
    Follower follower;
    Point p0, p1;

    public void init() {

        p0 = new Point(0, 0,  0);
        p1 = new Point(0, 0, 90);

        time = new ElapsedTime();

        follower = new Follower(hardwareMap, p0.getX(), p0.getY(), p0.getHeading());

        dt = new dtTuning();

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

        if (caso == 1) {
            follower.turnToHeading(p1.getHeading(), telemetry);
            if (!follower.followerIsBusy()) {
                caso = 1;
            }
        }

        if(time.milliseconds() < 1000){
            dt.addCycle();
        }

        telemetry.addData("Hz:", dt.countCycle());
        telemetry.addData("Delta Time:", dt.getDt());
        telemetry.addData("Tempo", time);
        telemetry.addData("Caso:", caso);
        telemetry.update();
    }

    public void stop() {
    }
}