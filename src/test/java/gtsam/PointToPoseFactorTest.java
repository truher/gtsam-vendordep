package gtsam;

import static gtsam.Testable.assert_equal;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import gtsam.NumericalDerivative.ThrowingFunction2;
import gtsam.noiseModel.Diagonal;
import gtsam.noiseModel.Isotropic;

/**
 * See gtsam_unstable/slam/testa/testPoseToPointFactor.cpp
 */
public class PointToPoseFactorTest {

    /** Verify zero error when there is no noise */
    @Test
    void testerrorNoiseless_2D() {
        Pose2 pose = new Pose2();
        Point2 point = new Point2(1.0, 2.0);
        Point2 noise = new Point2(0.0, 0.0);
        Point2 measured = point.plus(noise);

        Key pose_key = new Key(1);
        Key point_key = new Key(2);
        shared_ptr<PoseToPointFactorPose2Point2> factor = PoseToPointFactorPose2Point2.newPoseToPointFactorPose2Point2(
                pose_key, point_key, measured,
                Isotropic.Sigma(2, 0.05));
        Vector2 expectedError = new Vector2(0.0, 0.0);
        Vector2 actualError = factor.get().evaluateError(pose, point, new Matrix(), new Matrix());
        assertTrue(assert_equal(expectedError, actualError, 1E-5));
    }

    /** Verify expected error in test scenario */
    @Test
    void testerrorNoise_2D() {
        Pose2 pose = new Pose2();
        Point2 point = new Point2(1.0, 2.0);
        Point2 noise = new Point2(-1.0, 0.5);
        Point2 measured = point.plus(noise);

        Key pose_key = new Key(1);
        Key point_key = new Key(2);
        shared_ptr<PoseToPointFactorPose2Point2> factor = PoseToPointFactorPose2Point2.newPoseToPointFactorPose2Point2(
                pose_key, point_key, measured,
                Isotropic.Sigma(2, 0.05));
        Vector2 expectedError = new Vector2(-noise.x(), -noise.y());
        Vector2 actualError = factor.get().evaluateError(pose, point, new Matrix(), new Matrix());
        assertTrue(assert_equal(expectedError, actualError, 1E-5));
    }

    /** Check Jacobians are correct */
    @Test
    void testjacobian_2D() {
        // Measurement
        Point2 l_meas = new Point2(1, 2);

        // Linearisation point
        Point2 p_t = new Point2(-5, 12);
        Rot2 p_R = new Rot2(1.5 * Math.PI);
        Pose2 p = new Pose2(p_R, p_t);

        Point2 l = new Point2(3, 0);

        // Factor
        Key pose_key = new Key(1);
        Key point_key = new Key(2);
        shared_ptr<Diagonal> noise = Diagonal.Sigmas(new Vector2(0.1, 0.1));
        shared_ptr<PoseToPointFactorPose2Point2> factor = PoseToPointFactorPose2Point2.newPoseToPointFactorPose2Point2(
                pose_key, point_key, l_meas, noise);

        // Calculate numerical derivatives
        ThrowingFunction2<Pose2, Point2, Vector2> f = //
                (pose, pt) -> factor.get().evaluateError(pose, pt, new Matrix(), new Matrix());

        Matrix numerical_H1 = NumericalDerivative.<//
                Vector2, Vector2, //
                Pose2, Vector3, //
                Point2, Vector2>numericalDerivative21(f, p, l, 1e-5);
        Matrix numerical_H2 = NumericalDerivative.<//
                Vector2, Vector2, //
                Pose2, Vector3, //
                Point2, Vector2>numericalDerivative22(f, p, l, 1e-5);

        // Use the factor to calculate the derivative
        Matrix actual_H1 = new Matrix();
        Matrix actual_H2 = new Matrix();
        factor.get().evaluateError(p, l, actual_H1, actual_H2);

        // Verify we get the expected error
        assertTrue(assert_equal(numerical_H1, actual_H1, 1e-8));
        assertTrue(assert_equal(numerical_H2, actual_H2, 1e-8));
    }

    /** Verify zero error when there is no noise */
    @Test
    void testerrorNoiseless_3D() {
        Pose3 pose = new Pose3();
        Point3 point = new Point3(1.0, 2.0, 3.0);
        Point3 noise = new Point3(0.0, 0.0, 0.0);
        Point3 measured = point.plus(noise);

        Key pose_key = new Key(1);
        Key point_key = new Key(2);
        shared_ptr<PoseToPointFactorPose3Point3> factor = PoseToPointFactorPose3Point3.newPoseToPointFactorPose3Point3(
                pose_key, point_key, measured,
                Isotropic.Sigma(3, 0.05));
        Vector3 expectedError = new Vector3(0.0, 0.0, 0.0);
        Vector3 actualError = factor.get().evaluateError(pose, point, new Matrix(), new Matrix());
        assertTrue(assert_equal(expectedError, actualError, 1E-5));
    }

    /** Verify expected error in test scenario */
    @Test
    void testerrorNoise_3D() {
        Pose3 pose = new Pose3();
        Point3 point = new Point3(1.0, 2.0, 3.0);
        Point3 noise = new Point3(-1.0, 0.5, 0.3);
        Point3 measured = point.plus(noise);

        Key pose_key = new Key(1);
        Key point_key = new Key(2);
        shared_ptr<PoseToPointFactorPose3Point3> factor = PoseToPointFactorPose3Point3.newPoseToPointFactorPose3Point3(
                pose_key,
                point_key, measured,
                Isotropic.Sigma(3, 0.05));
        Vector3 expectedError = new Vector3(-noise.x(), -noise.y(), -noise.z());
        Vector3 actualError = factor.get().evaluateError(pose, point, new Matrix(), new Matrix());
        assertTrue(assert_equal(expectedError, actualError, 1E-5));
    }

    /** Check Jacobians are correct */
    @Test
    void testjacobian_3D() {
        // Measurement
        Point3 l_meas = new Point3(1, 2, 3);

        // Linearisation point
        Point3 p_t = new Point3(-5, 12, 2);
        Rot3 p_R = Rot3.RzRyRx(1.5 * Math.PI, -0.3 * Math.PI, 0.4 * Math.PI);
        Pose3 p = new Pose3(p_R, p_t);

        Point3 l = new Point3(3, 0, 5);

        // Factor
        Key pose_key = new Key(1);
        Key point_key = new Key(2);
        shared_ptr<Diagonal> noise = Diagonal.Sigmas(new Vector3(0.1, 0.1, 0.1));
        shared_ptr<PoseToPointFactorPose3Point3> factor = PoseToPointFactorPose3Point3.newPoseToPointFactorPose3Point3(
                pose_key, point_key, l_meas, noise);

        // Calculate numerical derivatives
        ThrowingFunction2<Pose3, Point3, Vector3> f = (pose, pt) -> factor.get().evaluateError(pose, pt, new Matrix(),
                new Matrix());

        Matrix numerical_H1 = NumericalDerivative.<//
                Vector3, Vector3, //
                Pose3, Vector6, //
                Point3, Vector3>numericalDerivative21(f, p, l, 1e-5);
        Matrix numerical_H2 = NumericalDerivative.<//
                Vector3, Vector3, //
                Pose3, Vector6, //
                Point3, Vector3>numericalDerivative22(f, p, l, 1e-5);

        // Use the factor to calculate the derivative
        Matrix actual_H1 = new Matrix();
        Matrix actual_H2 = new Matrix();
        factor.get().evaluateError(p, l, actual_H1, actual_H2);

        // Verify we get the expected error
        assertTrue(assert_equal(numerical_H1, actual_H1, 1e-8));
        assertTrue(assert_equal(numerical_H2, actual_H2, 1e-8));
    }

}
