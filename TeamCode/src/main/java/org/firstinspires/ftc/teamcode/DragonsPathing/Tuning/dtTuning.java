package org.firstinspires.ftc.teamcode.DragonsPathing.Tuning;

public class dtTuning {
    double cycle = 0;
    double dt = 0;
    public dtTuning(){}

    public void addCycle(){
        cycle += 1;
    }
    public double countCycle(){
        return cycle;
    }
    public double getDt(){
        return 1/cycle;
    }
}
