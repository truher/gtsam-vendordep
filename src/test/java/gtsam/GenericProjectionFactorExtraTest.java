package gtsam;

import static gtsam.Testable.assert_equal;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import gtsam.noiseModel.Diagonal;

public class GenericProjectionFactorExtraTest {

    @Test
    void test4() {
        // landmark is ahead, left, up
        Point3 landmark = new Point3(1, 1, 1);
        // measured is upper left
        Point2 measured = new Point2(-1, -1);
        Pose3 offset = new Pose3(
                new Rot3(0, 0, 1, //
                        -1, 0, 0, //
                        0, -1, 0),
                new Point3(0, 0, 0));
        shared_ptr<Diagonal> model = Diagonal.Sigmas(new Vector2(1e-3, 1e-3));
        shared_ptr<GenericProjectionFactor4> factor = GenericProjectionFactor4.newGenericProjectionFactor4(
                Key.X(0), landmark, measured, offset, model, false);
        Pose3 pose = new Pose3();
        // for pose3 H is 2x6 (unlike pose2 case which is 2x3)
        Matrix Hpose = new Matrix();
        Vector2 err = factor.get().evaluateError(pose, Hpose);

        assertTrue(assert_equal(
                new Vector2(0.0, 0.0),
                err, 1e-6));

        assertTrue(assert_equal(
                new Matrix(new double[][] { //
                        { -1, -1, 2, -1, 1, 0 }, //
                        { 1, -2, 1, -1, 0, 1 } }),
                Hpose, 1e-6));
    }

    @Test
    void test5() {
        // landmark is ahead, left, up
        Point3 landmark = new Point3(1, 1, 1);
        // measured is upper left
        Point2 measured = new Point2(-1, -1);
        Pose3 offset = new Pose3(
                new Rot3(0, 0, 1, //
                        -1, 0, 0, //
                        0, -1, 0),
                new Point3(0, 0, 0));
        shared_ptr<Diagonal> model = Diagonal.Sigmas(new Vector2(1e-3, 1e-3));
        shared_ptr<GenericProjectionFactor5> factor = GenericProjectionFactor5.newGenericProjectionFactor5(
                Key.X(0), Key.X(1), 0.5, landmark, measured, offset, model, false);
        // these bracket the correct pose
        Pose3 pose_a = new Pose3(new Rot3(), new Point3(0, 1, 0));
        Pose3 pose_b = new Pose3(new Rot3(), new Point3(0, -1, 0));
        // for pose3 H is 2x6 (unlike pose2 case which is 2x3)
        Matrix Hpose_a = new Matrix();
        Matrix Hpose_b = new Matrix();
        Vector2 err = factor.get().evaluateError(pose_a, pose_b, Hpose_a, Hpose_b);

        assertTrue(assert_equal(
                new Vector2(0.0, 0.0),
                err, 1e-6));

        assertTrue(assert_equal(
                new Matrix(new double[][] { //
                        { -0.5, -0.5, 0.75, -0.5, 0.5, 0 }, //
                        { 0.25, -1, 0.25, -0.5, 0, 0.5 } }),
                Hpose_a, 1e-6));

        assertTrue(assert_equal(
                new Matrix(new double[][] { //
                        { -0.5, -0.5, 1.25, -0.5, 0.5, 0 }, //
                        { 0.75, -1, 0.75, -0.5, 0, 0.5 } }),
                Hpose_b, 1e-6));
    }

}
