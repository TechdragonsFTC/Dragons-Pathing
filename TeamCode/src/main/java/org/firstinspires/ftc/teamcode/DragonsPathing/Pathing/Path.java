package org.firstinspires.ftc.teamcode.DragonsPathing.Pathing;

public final class Path {
    private final PathType type;
    private final HeadingMode headingMode;
    private final Point[] points;

    public Path(PathType type, HeadingMode headingMode, Point... points) {

        if (type == null || headingMode == null
                || points == null) {
            throw new IllegalArgumentException("Invalid path configuration.");
        }

        this.type = type;
        this.headingMode = headingMode;

        validatePoints(points);

        this.points = points.clone();
    }

    private void validatePoints(Point[] points) {

        int expectedPoints;

        switch (type) {

            case P2P:
                expectedPoints = 2;
                break;

            default:
                throw new IllegalArgumentException("Invalid PathType.");
        }

        if (points.length != expectedPoints) {
            throw new IllegalArgumentException(type + " requires " + expectedPoints + " points.");
        }

        for (Point point : points) {
            if (point == null || !Double.isFinite(point.getX()) || !Double.isFinite(point.getY()) || !Double.isFinite(point.getHeading())) {
                throw new IllegalArgumentException("Invalid path point.");
            }
        }
    }

    public PathType getType() {
        return type;
    }

    public HeadingMode getHeadingMode() {
        return headingMode;
    }

    public Point getPoint(int index) {
        return points[index];
    }

    public Point getStart() {
        return points[0];
    }

    public Point getEnd() {
        return points[points.length - 1];
    }

    public int getPointCount() {
        return points.length;
    }
}