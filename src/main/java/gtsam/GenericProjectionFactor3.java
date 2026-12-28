package gtsam;

/**
 * A projection factor using pixel measurements and fixed landmarks, fixed
 * calibration, fixed camera offset, and variable pose.
 * 
 * This factor can be used to measure the body offset, using a tag in a known
 * position relative to the robot center.
 * 
 * This factor can also be used for 3d localization.
 * 
 * @param <T> camera calibration type
 */
public interface GenericProjectionFactor3<T extends Cal3> {
    Vector2 evaluateError(Pose3 wTb, Matrix HwTb);
}
