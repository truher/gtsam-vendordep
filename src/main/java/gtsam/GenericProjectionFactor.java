package gtsam;

/**
 * A projection factor uxing pixel measurements and fixed calibration,
 * and with variable pose and landmarks.
 * 
 * The purpose of this factor is determining the "map" of landmarks while
 * "localizing" the camera within it: Simultaneous Localization and Mapping
 * ("SLAM").
 * 
 * @param <T> camera calibration type
 */
public interface GenericProjectionFactor<T extends Cal3> {
    Vector2 evaluateError(Pose3 pose3, Point3 point, Matrix H1, Matrix H2);
}
