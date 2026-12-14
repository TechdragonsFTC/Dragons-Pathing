package org.firstinspires.ftc.teamcode.DragonsPathing.Pathing;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.DragonsPathing.Config.FollowerConstants;
import org.firstinspires.ftc.teamcode.DragonsPathing.Controllers.LQR;
import org.firstinspires.ftc.teamcode.DragonsPathing.Controllers.PIDF;
import org.firstinspires.ftc.teamcode.DragonsPathing.Drive.MecanumDrive;
import org.firstinspires.ftc.teamcode.DragonsPathing.Localizer.Localizer;
import org.firstinspires.ftc.teamcode.DragonsPathing.Math.LineGeometry;
import org.firstinspires.ftc.teamcode.DragonsPathing.Math.PathMath;

public class Follower {
    boolean isBusy = true;
    MecanumDrive drive;
    public Localizer localizer;
    ElapsedTime timer;
    PIDF pidH;
    LQR controllerLQR;
    FollowerConstants constants;
    PathMath pathMath;
    double conversorX;
    double conversorY;
    public double t;
    double transitionT;

    public Follower(HardwareMap hardwareMap, double x, double y, double heading){

        this.transitionT = FollowerConstants.tBlend;
        this.conversorX = FollowerConstants.conversorX;
        this.conversorY = FollowerConstants.conversorY;

        drive = new MecanumDrive(hardwareMap);

        localizer = new Localizer(hardwareMap, x, y, heading, FollowerConstants.conversorX, FollowerConstants.conversorY);

        timer = new ElapsedTime();

        constants = new FollowerConstants();
        pathMath = new PathMath();

        configControllers();
    }

    private void configControllers() {

        double dt = FollowerConstants.dt;
        double b = 0.5 * dt * dt;

        double[][] A = {
                {1, dt, 0, 0},
                {0, 0.90, 0, 0},
                {0, 0, 1, dt},
                {0, 0, 0, 0.90},
        };

        double[][] B = {
                {constants.maxAx * b, 0},
                {constants.maxAx * dt, 0},
                {0, constants.maxAy * b},
                {0, constants.maxAy * dt},
        };

        double[][] Q = {
                {constants.qXpos, 0, 0, 0},
                {0, constants.qXvel, 0, 0},
                {0, 0, constants.qYpos, 0},
                {0, 0, 0, constants.qYvel},
        };

        double[][] R = {
                {constants.rX, 0},
                {0, constants.rY},
        };

        controllerLQR = new LQR(A, B, Q, R);

        pidH = new PIDF(constants.kpH, constants.kiH, constants.kdH, constants.ksH);
        pidH.setTolerance(1);
    }

    public void followPath(Path path, Telemetry telemetry) {

        HeadingMode heading = path.getHeadingMode();

        switch (path.getType()) {

            case P2P:

                switch (heading) {

                    case CONSTANT:
                        followPointConstant(path.getPoint(0), path.getPoint(1), telemetry);
                        break;

                    case LINEAR:
                        followPointLinear(path.getPoint(0), path.getPoint(1), telemetry);
                        break;

                    case TANGENTIAL:
                        followPointTangencial(path.getPoint(0), path.getPoint(1), telemetry);
                        break;
                }

                break;
        }
    }
    public void turnToHeading(double target, Telemetry telemetry) {

        double current = localizer.getHeading();
        double omega = localizer.getAngularVelocity();

        if (localizer.pinpoint.getDeviceStatus()
                != com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus.READY
                || !Double.isFinite(current)
                || !Double.isFinite(omega)
                || !Double.isFinite(target)) {

            drive.stop();
            pidH.reset();
            isBusy = true;
            return;
        }

        double error = PathMath.normalizeAngle(target - current);

        double h = pidH.calculateAngle(target, current);

        if (!Double.isFinite(h)) {
            drive.stop();
            pidH.reset();
            isBusy = true;
            return;
        }

        // Limitação temporária para diagnóstico.
        h = Math.max(-1, Math.min(1, h));

        if (Math.abs(error) < 2
                && Math.abs(omega) < 3) {

            isBusy = false;
            drive.stop();
            pidH.reset();

        } else {

            isBusy = true;
            drive.setPower(0, 0, h, current);
        }

        telemetry.addData("HEADING TARGET", target);
        telemetry.addData("HEADING CURRENT", current);
        telemetry.addData("HEADING ERROR", error);
        telemetry.addData("ANGULAR VELOCITY", omega);
        telemetry.addData("H POWER", h);

        telemetry.addData("X", localizer.getX());
        telemetry.addData("Y", localizer.getY());
    }

    private void followPointConstant(Point start, Point target, Telemetry telemetry) {

        double xstart = start.getX() * conversorX;
        double ystart = start.getY() * conversorY;
        double xend = target.getX() * conversorX;
        double yend = target.getY() * conversorY;

        double xCurrentpos = localizer.getX();
        double yCurrentpos = localizer.getY();
        double hCurrentpos = localizer.getHeading();

        double xCurrentvel = localizer.getVelocityXVector();
        double yCurrentvel = localizer.getVelocityYVector();

        if (!Double.isFinite(xCurrentpos) || !Double.isFinite(yCurrentpos)
                || !Double.isFinite(hCurrentpos) || !Double.isFinite(xCurrentvel)
                || !Double.isFinite(yCurrentvel) || !Double.isFinite(xstart)
                || !Double.isFinite(ystart) || !Double.isFinite(xend)
                || !Double.isFinite(yend) || !Double.isFinite(start.getHeading())
                || !Double.isFinite(target.getHeading())) {
            drive.stop();
            isBusy = true;
            if (telemetry != null) telemetry.addLine("P2P: invalid state or target");
            return;
        }

        double xTarget = xend;
        double yTarget = yend;
        double hTarget = target.getHeading();

        double XVector = xTarget - xCurrentpos;
        double YVector = yTarget - yCurrentpos;

        double distance = Math.abs(Math.hypot(YVector, XVector));

        double headingError = PathMath.normalizeAngle(hTarget - hCurrentpos);

        LineGeometry line = new LineGeometry(xstart, ystart, xend, yend);

        double s = line.getS(xCurrentpos, yCurrentpos);
        t = line.getT(s);

        double en = line.getNormalError(xCurrentpos, yCurrentpos);
        double vt = line.getTangentialVelocity(xCurrentvel, yCurrentvel);
        double vn = line.getNormalVelocity(xCurrentvel, yCurrentvel);
        double remaining = line.getLength() - s;
        double breakRemaining = Math.max(0, remaining);

        double relativeAngle = PathMath.normalizeAngle(line.getAngle() - hCurrentpos);
        double maxSpeed = pathMath.getMaxSpeed(relativeAngle);
        double maxBreak = pathMath.getMaxBreak(relativeAngle);

        double desiredSpeed = line.isDegenerate() ? 0.0 : Math.sqrt(2 * breakRemaining * maxBreak);

        double desiredSpeedx = desiredSpeed * line.getTx();
        double desiredSpeedy = desiredSpeed * line.getTy();

        double realSpeedx = Math.signum(remaining) * Math.min(desiredSpeedx, FollowerConstants.maxVx);
        double realSpeedy = Math.signum(remaining) * Math.min(desiredSpeedy, FollowerConstants.maxVy);

        double[] currentState = {xCurrentpos, xCurrentvel, yCurrentpos, yCurrentvel};
        double[] referenceState = {xTarget, realSpeedx, yTarget, realSpeedy};

        double[] control = controllerLQR.calculate(referenceState, currentState);

        double x = control[0];
        double y = control[1];
        double h = pidH.calculateAngle(hTarget, hCurrentpos);

        if (!Double.isFinite(x)
                || !Double.isFinite(y)
                || !Double.isFinite(h)) {

            drive.stop();
            isBusy = true;

            if (telemetry != null) {

                telemetry.addLine("===== INVALID CONTROL OUTPUT =====");

                telemetry.addData("X OUTPUT", x);
                telemetry.addData("Y OUTPUT", y);
                telemetry.addData("H OUTPUT", h);

                telemetry.addData("X CURRENT", xCurrentpos);
                telemetry.addData("Y CURRENT", yCurrentpos);
                telemetry.addData("H CURRENT", hCurrentpos);

                telemetry.addData("VX CURRENT", xCurrentvel);
                telemetry.addData("VY CURRENT", yCurrentvel);

                telemetry.addData("X TARGET", xTarget);
                telemetry.addData("Y TARGET", yTarget);
                telemetry.addData("H TARGET", hTarget);

                telemetry.addData("T", t);
                telemetry.addData("PATH LENGTH", line.getLength());

                telemetry.addData("TANGENT X", line.getTx());
                telemetry.addData("TANGENT Y", line.getTy());

                telemetry.addData("RELATIVE ANGLE", relativeAngle);
                telemetry.addData("MAX SPEED", maxSpeed);

                telemetry.addData("DESIRED VX", desiredSpeedx);
                telemetry.addData("DESIRED VY", desiredSpeedy);

                telemetry.addData("MAX VX", FollowerConstants.maxVx);
                telemetry.addData("MAX VY", FollowerConstants.maxVy);

                telemetry.addData(
                        "LQR K",
                        java.util.Arrays.deepToString(
                                controllerLQR.getK()
                        )
                );
            }

            return;
        }

        if (Math.abs(localizer.getAngularVelocity()) < 0.5 && Math.abs(xCurrentvel) < 0.5 && Math.abs(yCurrentvel) < 0.5 && distance < 5 && Math.abs(headingError) < 1) {
            isBusy = false;
            drive.stop();
        } else {
            timer.reset();
            isBusy = true;
            drive.setPower(x, y, h, hCurrentpos);
        }

        if(constants.telemetry && telemetry != null){
            telemetry.addData("PATH LENGTH (cm)", line.getLength());
            telemetry.addData("TANGENT X", line.getTx());
            telemetry.addData("TANGENT Y", line.getTy());
            telemetry.addData("NORMAL X", line.getNx());
            telemetry.addData("NORMAL Y", line.getNy());
            telemetry.addData("S (cm)", s);
            telemetry.addData("SIGNED REMAINING (cm)", remaining);
            telemetry.addData("NORMAL ERROR (cm)", en);
            telemetry.addData("TANGENTIAL VELOCITY (cm/s)", vt);
            telemetry.addData("NORMAL VELOCITY (cm/s)", vn);
            telemetry.addData("RELATIVE ANGLE (deg)", relativeAngle);
            telemetry.addData("MAX SPEED (cm/s)", maxSpeed);
            telemetry.addData("DESIRED VX (cm/s)", desiredSpeedx);
            telemetry.addData("DESIRED VY (cm/s)", desiredSpeedy);
            telemetria(telemetry, xstart, ystart, start.getHeading(),
                    xTarget, yTarget, hTarget,
                    xCurrentpos, yCurrentpos, hCurrentpos,
                    distance, xCurrentvel, yCurrentvel,
                    localizer.getAngularVelocity(), t, isBusy, x, y, h);
        }
    }

    private void followPointLinear(Point start, Point target, Telemetry telemetry) {

        double xstart = start.getX() * conversorX;
        double ystart = start.getY() * conversorY;
        double xend = target.getX() * conversorX;
        double yend = target.getY() * conversorY;

        double xCurrentpos = localizer.getX();
        double yCurrentpos = localizer.getY();
        double hCurrentpos = localizer.getHeading();

        double xCurrentvel = localizer.getVelocityXVector();
        double yCurrentvel = localizer.getVelocityYVector();

        if (!Double.isFinite(xCurrentpos) || !Double.isFinite(yCurrentpos)
                || !Double.isFinite(hCurrentpos) || !Double.isFinite(xCurrentvel)
                || !Double.isFinite(yCurrentvel) || !Double.isFinite(xstart)
                || !Double.isFinite(ystart) || !Double.isFinite(xend)
                || !Double.isFinite(yend) || !Double.isFinite(start.getHeading())
                || !Double.isFinite(target.getHeading())) {
            drive.stop();
            isBusy = true;
            if (telemetry != null) telemetry.addLine("P2P: invalid state or target");
            return;
        }

        LineGeometry line = new LineGeometry(xstart, ystart, xend, yend);

        double s = line.getS(xCurrentpos, yCurrentpos);
        t = line.getT(s);

        double en = line.getNormalError(xCurrentpos, yCurrentpos);
        double vt = line.getTangentialVelocity(xCurrentvel, yCurrentvel);
        double vn = line.getNormalVelocity(xCurrentvel, yCurrentvel);
        double remaining = line.getLength() - s;
        double breakRemaining = Math.max(remaining, 0);

        double xTarget = xend;
        double yTarget = yend;
        double hTarget = start.getHeading() + t*(target.getHeading() - start.getHeading());

        double XVector = xTarget - xCurrentpos;
        double YVector = yTarget - yCurrentpos;

        double distance = Math.abs(Math.hypot(YVector, XVector));

        double headingError = PathMath.normalizeAngle(hTarget - hCurrentpos);

        double relativeAngle = PathMath.normalizeAngle(line.getAngle() - hCurrentpos);
        double maxSpeed = pathMath.getMaxSpeed(relativeAngle);
        double maxBreak = pathMath.getMaxBreak(relativeAngle);

        double desiredSpeed = line.isDegenerate() ? 0.0 : Math.sqrt(2 * breakRemaining * maxBreak);

        double desiredSpeedx = desiredSpeed * line.getTx();
        double desiredSpeedy = desiredSpeed * line.getTy();

        double realSpeedx = Math.signum(remaining) * Math.min(desiredSpeedx, FollowerConstants.maxVx);
        double realSpeedy = Math.signum(remaining) * Math.min(desiredSpeedy, FollowerConstants.maxVy);

        double[] currentState = {xCurrentpos, xCurrentvel, yCurrentpos, yCurrentvel};
        double[] referenceState = {xTarget, realSpeedx, yTarget, realSpeedy};
        double[] control = controllerLQR.calculate(referenceState, currentState);

        double x = control[0];
        double y = control[1];
        double h = pidH.calculateAngle(hTarget, hCurrentpos);

        if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(h)) {
            drive.stop();
            isBusy = true;
            if (telemetry != null) telemetry.addLine("P2P: invalid control output");
            return;
        }

        if (Math.abs(localizer.getAngularVelocity()) < 1 && Math.abs(xCurrentvel) < 1 && Math.abs(yCurrentvel) < 1 && distance < 5 && Math.abs(headingError) < 30) {
            isBusy = false;
            drive.stop();
        } else {
            timer.reset();
            isBusy = true;
            drive.setPower(x, y, h, hCurrentpos);
        }

        if(constants.telemetry && telemetry != null){
            telemetry.addData("PATH LENGTH (cm)", line.getLength());
            telemetry.addData("TANGENT X", line.getTx());
            telemetry.addData("TANGENT Y", line.getTy());
            telemetry.addData("NORMAL X", line.getNx());
            telemetry.addData("NORMAL Y", line.getNy());
            telemetry.addData("S (cm)", s);
            telemetry.addData("SIGNED REMAINING (cm)", remaining);
            telemetry.addData("NORMAL ERROR (cm)", en);
            telemetry.addData("TANGENTIAL VELOCITY (cm/s)", vt);
            telemetry.addData("NORMAL VELOCITY (cm/s)", vn);
            telemetry.addData("RELATIVE ANGLE (deg)", relativeAngle);
            telemetry.addData("MAX SPEED (cm/s)", maxSpeed);
            telemetry.addData("DESIRED VX (cm/s)", desiredSpeedx);
            telemetry.addData("DESIRED VY (cm/s)", desiredSpeedy);
            telemetria(telemetry, xstart, ystart, start.getHeading(),
                    xTarget, yTarget, hTarget,
                    xCurrentpos, yCurrentpos, hCurrentpos,
                    distance, xCurrentvel, yCurrentvel,
                    localizer.getAngularVelocity(), t, isBusy, x, y, h);
        }
    }

    private void followPointTangencial(Point start, Point target, Telemetry telemetry) {

        double xstart = start.getX() * conversorX;
        double ystart = start.getY() * conversorY;
        double xend = target.getX() * conversorX;
        double yend = target.getY() * conversorY;

        double xCurrentpos = localizer.getX();
        double yCurrentpos = localizer.getY();
        double hCurrentpos = localizer.getHeading();

        double xCurrentvel = localizer.getVelocityXVector();
        double yCurrentvel = localizer.getVelocityYVector();

        if (!Double.isFinite(xCurrentpos) || !Double.isFinite(yCurrentpos)
                || !Double.isFinite(hCurrentpos) || !Double.isFinite(xCurrentvel)
                || !Double.isFinite(yCurrentvel) || !Double.isFinite(xstart)
                || !Double.isFinite(ystart) || !Double.isFinite(xend)
                || !Double.isFinite(yend) || !Double.isFinite(start.getHeading())
                || !Double.isFinite(target.getHeading())) {
            drive.stop();
            isBusy = true;
            if (telemetry != null) telemetry.addLine("P2P: invalid state or target");
            return;
        }

        LineGeometry line = new LineGeometry(xstart, ystart, xend, yend);

        double s = line.getS(xCurrentpos, yCurrentpos);
        t = line.getT(s);

        double en = line.getNormalError(xCurrentpos, yCurrentpos);
        double vt = line.getTangentialVelocity(xCurrentvel, yCurrentvel);
        double vn = line.getNormalVelocity(xCurrentvel, yCurrentvel);
        double remaining = line.getLength() - s;
        double breakRemaining = Math.abs(remaining);

        double xTarget = xend;
        double yTarget = yend;

        double hTarget = line.isDegenerate() ? target.getHeading() : line.getAngle();

        double XVector = xTarget - xCurrentpos;
        double YVector = yTarget - yCurrentpos;

        double distance = Math.abs(Math.hypot(YVector, XVector));

        double headingError = PathMath.normalizeAngle(hTarget - hCurrentpos);

        double relativeAngle = PathMath.normalizeAngle(line.getAngle() - hCurrentpos);
        double maxSpeed = pathMath.getMaxSpeed(relativeAngle);
        double maxBreak = pathMath.getMaxBreak(relativeAngle);

        double desiredSpeed = line.isDegenerate() ? 0.0 : Math.sqrt(2 * breakRemaining * maxBreak);

        double desiredSpeedx = desiredSpeed * line.getTx();
        double desiredSpeedy = desiredSpeed * line.getTy();

        double realSpeedx = Math.signum(remaining) * Math.min(desiredSpeedx, FollowerConstants.maxVx);
        double realSpeedy = Math.signum(remaining) * Math.min(desiredSpeedy, FollowerConstants.maxVy);

        double[] currentState = {xCurrentpos, xCurrentvel, yCurrentpos, yCurrentvel};
        double[] referenceState = {xTarget, realSpeedx, yTarget, realSpeedy};

        double[] control = controllerLQR.calculate(referenceState, currentState);

        double x = control[0];
        double y = control[1];
        double h = pidH.calculateAngle(hTarget, hCurrentpos);

        if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(h)) {
            drive.stop();
            isBusy = true;
            if (telemetry != null) telemetry.addLine("P2P: invalid control output");
            return;
        }

        if (Math.abs(localizer.getAngularVelocity()) < 1 && Math.abs(xCurrentvel) < 1 && Math.abs(yCurrentvel) < 1 && distance < 5 && Math.abs(headingError) < 30) {
            isBusy = false;
            drive.stop();
        } else {
            timer.reset();
            isBusy = true;
            drive.setPower(x, y, h, hCurrentpos);
        }

        if(constants.telemetry && telemetry != null){
            telemetry.addData("PATH LENGTH (cm)", line.getLength());
            telemetry.addData("TANGENT X", line.getTx());
            telemetry.addData("TANGENT Y", line.getTy());
            telemetry.addData("NORMAL X", line.getNx());
            telemetry.addData("NORMAL Y", line.getNy());
            telemetry.addData("S (cm)", s);
            telemetry.addData("SIGNED REMAINING (cm)", remaining);
            telemetry.addData("NORMAL ERROR (cm)", en);
            telemetry.addData("TANGENTIAL VELOCITY (cm/s)", vt);
            telemetry.addData("NORMAL VELOCITY (cm/s)", vn);
            telemetry.addData("RELATIVE ANGLE (deg)", relativeAngle);
            telemetry.addData("MAX SPEED (cm/s)", maxSpeed);
            telemetry.addData("DESIRED VX (cm/s)", desiredSpeedx);
            telemetry.addData("DESIRED VY (cm/s)", desiredSpeedy);
            telemetria(telemetry, xstart, ystart, start.getHeading(),
                    xTarget, yTarget, hTarget,
                    xCurrentpos, yCurrentpos, hCurrentpos,
                    distance, xCurrentvel, yCurrentvel,
                    localizer.getAngularVelocity(), t, isBusy, x, y, h);
        }
    }

    public void update() {
        localizer.getPose();
    }

    public boolean followerIsBusy() {
        return isBusy;
    }
    private void telemetria(Telemetry telemetry, double xstart, double ystart, double hstart, double xtarget, double ytarget, double hTarget, double xrobot, double yrobot, double hrobot, double distance, double xvel, double yvel, double hvel, double t, boolean busy, double x, double y, double  h){
        telemetry.addData("X START:", xstart);
        telemetry.addData("Y START:", ystart);
        telemetry.addData("H START:", hstart);
        telemetry.addData("IS BUSY?:", busy);
        telemetry.addLine();
        telemetry.addLine();
        telemetry.addData("X TARGET:", xtarget);
        telemetry.addData("X CURRENT:", xrobot);
        telemetry.addData("X VEL:", xvel);
        telemetry.addData("X POWER:", x);
        telemetry.addLine();
        telemetry.addLine();
        telemetry.addData("Y TARGET:", ytarget);
        telemetry.addData("Y CURRENT:", yrobot);
        telemetry.addData("Y VEL:", yvel);
        telemetry.addData("Y POWER:", y);
        telemetry.addLine();
        telemetry.addLine();
        telemetry.addData("H TARGET:", hTarget);
        telemetry.addData("H CURRENT:", hrobot);
        telemetry.addData("H VEL:", hvel);
        telemetry.addData("H POWER:", h);
        telemetry.addLine();
        telemetry.addData("DISTANCE REMAINING:", distance);
        telemetry.addData("T:", t);
    }
}
