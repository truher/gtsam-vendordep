package gtsam;

import static gtsam.Testable.assert_equal;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

public class AHRSPose3FactorTest {

    Matrix3 kMeasuredOmegaCovariance = Matrix3.identity().times(0.01);

    @Test
    void testFactorErrorJacobians() {
        Vector3 bias = new Vector3(0.1, 0, 0);
        Pose3 pose_i = new Pose3(
                Rot3.RzRyRx(
                        Math.PI / 12.0,
                        Math.PI / 6.0,
                        Math.PI / 4.0),
                new Point3(0, 0, 0));
        Pose3 pose_j = new Pose3(
                Rot3.RzRyRx(
                        Math.PI / 12.0 + Math.PI / 100.0,
                        Math.PI / 6.0,
                        Math.PI / 4.0),
                new Point3(0, 0, 0));

        // Measurements
        Vector3 measuredOmega = new Vector3(Math.PI / 100 + 0.1, 0, 0);
        double deltaT = 1.0;
        var params = PreintegratedRotationParams.newPreintegratedRotationParams(
                kMeasuredOmegaCovariance);
        PreintegratedAhrsMeasurements pim = new PreintegratedAhrsMeasurements(params);
        pim.integrateMeasurement(measuredOmega, deltaT);
        shared_ptr<AHRSPose3Factor> factor = AHRSPose3Factor.newAHRSPose3Factor(Key.R(1), Key.R(2), Key.B(1), pim);
        Values values = new Values();
        values.insert(Key.R(1), pose_i);
        values.insert(Key.R(2), pose_j);
        values.insert(Key.B(1), bias);
        assertTrue(FactorTesting.testFactorJacobians(factor.get(), values, 1e-5, 1e-6));
    }

    @Test
    void testError() {
        // Linearization point
        Vector3 bias = new Vector3(0., 0., 0.); // Bias
        Pose3 pose_i = new Pose3(
                Rot3.RzRyRx(
                        Math.PI / 12.0,
                        Math.PI / 6.0,
                        Math.PI / 4.0),
                new Point3(0, 0, 0));
        Pose3 pose_j = new Pose3(
                Rot3.RzRyRx(
                        Math.PI / 12.0 + Math.PI / 100.0,
                        Math.PI / 6.0,
                        Math.PI / 4.0),
                new Point3(0, 0, 0));

        // Measurements
        Vector3 measuredOmega = new Vector3(Math.PI / 100, 0, 0);
        double deltaT = 1.0;
        var params = PreintegratedRotationParams.newPreintegratedRotationParams(
                kMeasuredOmegaCovariance);
        PreintegratedAhrsMeasurements pim = new PreintegratedAhrsMeasurements(params, bias);
        pim.integrateMeasurement(measuredOmega, deltaT);

        // Create factor
        shared_ptr<AHRSPose3Factor> factor = AHRSPose3Factor.newAHRSPose3Factor(
                Key.R(1), Key.R(2), Key.B(1), pim);

        // Check value
        Vector3 errorActual = factor.get().evaluateError(pose_i, pose_j, bias);
        Vector3 errorexpected = new Vector3(0, 0, 0);
        assertTrue(assert_equal(errorexpected, errorActual, 1e-6));

        // Check Derivatives
        Values values = new Values();
        values.insert(Key.R(1), pose_i);
        values.insert(Key.R(2), pose_j);
        values.insert(Key.B(1), bias);
        assertTrue(FactorTesting.testFactorJacobians(factor.get(), values, 1e-5, 1e-6));
    }
}
