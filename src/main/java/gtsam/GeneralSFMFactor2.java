package gtsam;

public interface GeneralSFMFactor2<T extends Cal3> {
    Vector2 evaluateError(
            Pose3 pose3,
            Point3 point,
            T calib,
            Matrix H1,
            Matrix H2,
            Matrix H3);
}
