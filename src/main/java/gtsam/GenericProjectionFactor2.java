package gtsam;

/**
 * A projection factor using pixel measurements and fixed landmarks
 * (apriltags), and with variable pose (so you can move the target around), and
 * variable calibration (the thing to be solved).
 * 
 * The purpose of this factor is camera calibration: you use a target with
 * many landmarks (tags), and allow the relative pose of target and camera
 * to vary (i.e. the "chessboard dance"). Each camera frame uses a different
 * pose variable. All frames use the same calibration variable.
 * 
 * @param <T> camera calibration type
 */
public interface GenericProjectionFactor2<T extends Cal3> {
    Vector2 evaluateError(Pose3 pose3, T calib, Matrix Dpose, Matrix Dcal);
}
