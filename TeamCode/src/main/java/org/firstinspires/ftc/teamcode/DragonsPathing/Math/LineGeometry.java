package org.firstinspires.ftc.teamcode.DragonsPathing.Math;

public final class LineGeometry {
    private static final double EPSILON = 1e-9;
    private final double startX;
    private final double startY;
    private final double length;
    private final double tx;
    private final double ty;
    private final double nx;
    private final double ny;
    private final double dx;
    private final double dy;

    public LineGeometry(double startX, double startY, double endX, double endY) {
        this.startX = startX;
        this.startY = startY;

        dx = endX - startX;
        dy = endY - startY;

        length = Math.hypot(dx, dy);

        if (length > EPSILON) {

            tx = dx / length;
            ty = dy / length;

        } else {

            tx = 1;
            ty = 0;
        }

        nx = -ty;
        ny = tx;
    }

    public double getS(double x, double y) {
        return (x - startX) * tx + (y - startY) * ty;
    }

    public double getT(double s) {
        if (isDegenerate()) {
            return 1;
        }

        return Math.max(0, Math.min(1, s / length));
    }

    public double getNormalError(double x, double y) {
        return (x - startX) * nx + (y - startY) * ny;
    }

    public double getTangentialVelocity(double vx, double vy) {
        return vx * tx + vy * ty;
    }

    public double getNormalVelocity(double vx, double vy) {
        return vx * nx + vy * ny;
    }

    public double toFieldX(double tangential, double normal) {
        return tangential * tx + normal * nx;
    }

    public double toFieldY(double tangential, double normal) {
        return tangential * ty + normal * ny;
    }

    public double getAngle() {
        return Math.toDegrees(Math.atan2(ty, tx));
    }

    public double getNormalAngle() {
        return Math.toDegrees(Math.atan2(ny, nx));
    }

    public double getLength() {
        return length;
    }

    public double getTx() {
        return tx;
    }

    public double getTy() {
        return ty;
    }

    public double getNx() {
        return nx;
    }

    public double getNy() {
        return ny;
    }

    public boolean isDegenerate() {
        return length <= EPSILON;
    }
}