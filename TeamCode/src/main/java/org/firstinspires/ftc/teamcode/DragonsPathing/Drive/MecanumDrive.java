package org.firstinspires.ftc.teamcode.DragonsPathing.Drive;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class MecanumDrive {
    private final DcMotorEx lf;
    private final DcMotorEx lr;
    private final DcMotorEx rf;
    private final DcMotorEx rr;

    public MecanumDrive(HardwareMap hardwareMap) {

        lf = hardwareMap.get(DcMotorEx.class, "lf");
        lr = hardwareMap.get(DcMotorEx.class, "lr");
        rf = hardwareMap.get(DcMotorEx.class, "rf");
        rr = hardwareMap.get(DcMotorEx.class, "rr");

        lf.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        lr.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        rf.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);
        rr.setZeroPowerBehavior(DcMotorEx.ZeroPowerBehavior.BRAKE);

        lf.setDirection(DcMotorEx.Direction.REVERSE);
        lr.setDirection(DcMotorEx.Direction.FORWARD);
        rf.setDirection(DcMotorEx.Direction.REVERSE);
        rr.setDirection(DcMotorEx.Direction.REVERSE);
    }

    public void setPower(double fieldX, double fieldY, double turn, double heading) {

        double rad = Math.toRadians(heading);

        double cos = Math.cos(rad);
        double sin = Math.sin(rad);

        double x = fieldX * cos + fieldY * sin;
        double y = -fieldX * sin + fieldY * cos;

        double lfT = x - y;
        double lrT = x + y;
        double rfT = x + y;
        double rrT = x - y;

        double lfH = -turn;
        double lrH = -turn;
        double rfH = turn;
        double rrH = turn;

        double alpha = 1;

        alpha = Math.min(alpha, maxTranslationScale(lfT, lfH));
        alpha = Math.min(alpha, maxTranslationScale(lrT, lrH));
        alpha = Math.min(alpha, maxTranslationScale(rfT, rfH));
        alpha = Math.min(alpha, maxTranslationScale(rrT, rrH));

        lf.setPower(alpha * lfT + lfH);
        lr.setPower(alpha * lrT + lrH);
        rf.setPower(alpha * rfT + rfH);
        rr.setPower(alpha * rrT + rrH);
    }

    public void stop() {
        lf.setPower(0);
        lr.setPower(0);
        rf.setPower(0);
        rr.setPower(0);
    }

    private double maxTranslationScale(double translation, double heading) {

        if (Math.abs(translation) < 1e-9) {
            return 1;
        }

        double limit;

        if (translation > 0) {
            limit = (1 - heading) / translation;
        }
        else {
            limit = (-1 - heading) / translation;
        }

        return Math.max(0, Math.min(1, limit));
    }
}