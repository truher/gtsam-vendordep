package gtsam;

public interface PinholeCamera<T extends Cal3> {
    public Point2 project(Point3 pw);
}