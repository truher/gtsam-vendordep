package gtsam;

import static gtsam.Testable.assert_equal;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertTrue;

import java.util.ArrayList;
import java.util.List;
import java.util.Optional;

import org.junit.jupiter.api.Test;

import gtsam.NumericalDerivative.ThrowingFunction;
import gtsam.NumericalDerivative.ThrowingFunction2;
import gtsam.noiseModel.Diagonal;
import gtsam.noiseModel.Gaussian;

public class AHRSFactorTest {

    Matrix3 kMeasuredOmegaCovariance = Matrix3.identity().times(0.01);

    @Test
    void testPreintegratedAhrsMeasurements() {
        // Linearization point
        // Measurements
        Vector3 measuredOmega = new Vector3(Math.PI / 100.0, 0.0, 0.0);
        double deltaT = 0.5;

        // expected preintegrated values
        Rot3 expectedDeltaR1 = Rot3.Roll(0.5 * Math.PI / 100.0);

        // Actual preintegrated values
        shared_ptr<PreintegratedRotationParams> params = //
                PreintegratedRotationParams.newPreintegratedRotationParams(//
                        kMeasuredOmegaCovariance);
        PreintegratedAhrsMeasurements actual1 = new PreintegratedAhrsMeasurements(params);
        actual1.integrateMeasurement(measuredOmega, deltaT);

        assertTrue(assert_equal(new Vector3(0, 0, 0), actual1.biasHat()));
        assertTrue(assert_equal(expectedDeltaR1, actual1.deltaRij(), 1e-6));
        assertEquals(deltaT, actual1.deltaTij(), 1e-6);

        // Check the covariance
        Matrix3 expectedMeasCov = kMeasuredOmegaCovariance.times(deltaT);
        assertTrue(assert_equal(expectedMeasCov, actual1.preintMeasCov(), 1e-6));

        // Integrate again
        Rot3 expectedDeltaR2 = Rot3.Roll(2.0 * 0.5 * Math.PI / 100.0);

        // Actual preintegrated values
        PreintegratedAhrsMeasurements actual2 = actual1;
        actual2.integrateMeasurement(measuredOmega, deltaT);

        assertTrue(assert_equal(expectedDeltaR2, actual2.deltaRij(), 1e-6));
        assertEquals(deltaT * 2, actual2.deltaTij(), 1e-6);
    }

    @Test
    void testPreintegratedAhrsMeasurementsConstructor() {
        Matrix3 gyroscopeCovariance = Matrix3.identity().times(0.4);
        Vector3 omegaCoriolis = new Vector3(0.1, 0.5, 0.9);
        shared_ptr<PreintegratedRotationParams> params = PreintegratedRotationParams.newPreintegratedRotationParams(
                gyroscopeCovariance, Optional.of(omegaCoriolis), Optional.empty());
        Vector3 bias = new Vector3(1.0, 2.0, 3.0); /// < Current estimate of angular rate bias
        Rot3 deltaRij = Rot3.RzRyRx(Math.PI / 12.0, Math.PI / 6.0, Math.PI / 4.0);
        double deltaTij = 0.02;
        Matrix3 delRdelBiasOmega = Matrix3.identity().times(0.5);
        Matrix3 preintMeasCov = Matrix3.identity().times(0.2);
        PreintegratedAhrsMeasurements actualPim = new PreintegratedAhrsMeasurements(
                params, bias, deltaTij,
                deltaRij, delRdelBiasOmega, preintMeasCov);
        assertTrue(assert_equal(gyroscopeCovariance,
                actualPim.p().getGyroscopeCovariance(), 1e-6));
        assertTrue(
                assert_equal(omegaCoriolis, actualPim.p().getOmegaCoriolis().get(), 1e-6));
        assertTrue(assert_equal(bias, actualPim.biasHat(), 1e-6));
        assertEquals(deltaTij, actualPim.deltaTij(), 1e-6);
        assertTrue(assert_equal(deltaRij, actualPim.deltaRij(), 1e-6));
        assertTrue(assert_equal(delRdelBiasOmega, actualPim.delRdelBiasOmega(),
                1e-6));
        assertTrue(assert_equal(preintMeasCov, actualPim.preintMeasCov(), 1e-6));
    }

    @Test
    void testPIMPredict() {
        // Modernized version of predictTest, calling predict on the PIM directly.
        Vector3 bias = new Vector3(0, 0, 0);

        // Measurements
        Vector3 measuredOmega = new Vector3(0, 0, Math.PI / 10.0);
        double deltaT = 0.2;
        var params = PreintegratedRotationParams.newPreintegratedRotationParams(
                kMeasuredOmegaCovariance);
        PreintegratedAhrsMeasurements pim = new PreintegratedAhrsMeasurements(params, bias);
        for (int i = 0; i < 1000; ++i) {
            pim.integrateMeasurement(measuredOmega, deltaT);
        }

        // Predict
        Rot3 Ri = new Rot3();
        Rot3 expectedRot = Rot3.Ypr(20 * Math.PI, 0, 0);
        // The new predict method lives on the PIM object
        Rot3 actualRot = pim.predict(Ri, bias);
        assertTrue(assert_equal(expectedRot, actualRot, 1e-6));
    }

    @Test
    void testFactorErrorJacobians() {
        Vector3 bias = new Vector3(0.1, 0, 0);
        Rot3 Ri = Rot3.RzRyRx(
                Math.PI / 12.0,
                Math.PI / 6.0,
                Math.PI / 4.0);
        Rot3 Rj = Rot3.RzRyRx(
                Math.PI / 12.0 + Math.PI / 100.0,
                Math.PI / 6.0,
                Math.PI / 4.0);

        // Measurements
        Vector3 measuredOmega = new Vector3(Math.PI / 100 + 0.1, 0, 0);
        double deltaT = 1.0;
        var params = PreintegratedRotationParams.newPreintegratedRotationParams(
                kMeasuredOmegaCovariance);
        PreintegratedAhrsMeasurements pim = new PreintegratedAhrsMeasurements(params);
        pim.integrateMeasurement(measuredOmega, deltaT);
        shared_ptr<AHRSFactor> factor = AHRSFactor.newAHRSFactor(Key.R(1), Key.R(2), Key.B(1), pim);
        Values values = new Values();
        values.insert(Key.R(1), Ri);
        values.insert(Key.R(2), Rj);
        values.insert(Key.B(1), bias);
        assertTrue(FactorTesting.testFactorJacobians(factor.get(), values, 1e-5, 1e-6));
    }

    @Test
    void testError() {
        // Linearization point
        Vector3 bias = new Vector3(0., 0., 0.); // Bias
        Rot3 Ri = Rot3.RzRyRx(
                Math.PI / 12.0,
                Math.PI / 6.0,
                Math.PI / 4.0);
        Rot3 Rj = Rot3.RzRyRx(
                Math.PI / 12.0 + Math.PI / 100.0,
                Math.PI / 6.0,
                Math.PI / 4.0);

        // Measurements
        Vector3 measuredOmega = new Vector3(Math.PI / 100, 0, 0);
        double deltaT = 1.0;
        var params = PreintegratedRotationParams.newPreintegratedRotationParams(
                kMeasuredOmegaCovariance);
        PreintegratedAhrsMeasurements pim = new PreintegratedAhrsMeasurements(params, bias);
        pim.integrateMeasurement(measuredOmega, deltaT);

        // Create factor
        shared_ptr<AHRSFactor> factor = AHRSFactor.newAHRSFactor(
                Key.R(1), Key.R(2), Key.B(1), pim);

        // Check value
        Vector3 errorActual = factor.get().evaluateError(Ri, Rj, bias);
        Vector3 errorexpected = new Vector3(0, 0, 0);
        assertTrue(assert_equal(errorexpected, errorActual, 1e-6));

        // Check Derivatives
        Values values = new Values();
        values.insert(Key.R(1), Ri);
        values.insert(Key.R(2), Rj);
        values.insert(Key.B(1), bias);
        assertTrue(FactorTesting.testFactorJacobians(factor.get(), values, 1e-5, 1e-6));
    }

    @Test
    void testErrorWithBiases() {
        // Linearization point
        Vector3 bias = new Vector3(0, 0, 0.3);
        Rot3 Ri = Rot3.Expmap(new Vector3(0, 0, Math.PI / 4.0));
        Rot3 Rj = Rot3.Expmap(new Vector3(0, 0, Math.PI / 4.0 + Math.PI / 10.0));

        // Measurements
        Vector3 measuredOmega = new Vector3(0, 0, Math.PI / 10.0 + 0.3);
        double deltaT = 1.0;
        var params = PreintegratedRotationParams.newPreintegratedRotationParams(
                kMeasuredOmegaCovariance);
        PreintegratedAhrsMeasurements pim = new PreintegratedAhrsMeasurements(params);
        pim.integrateMeasurement(measuredOmega, deltaT);

        // Create factor
        shared_ptr<AHRSFactor> factor = AHRSFactor.newAHRSFactor(
                Key.R(1), Key.R(2), Key.B(1), pim);

        // Check value
        Vector3 errorexpected = new Vector3(0, 0, 0);
        Vector3 errorActual = factor.get().evaluateError(Ri, Rj, bias);
        assertTrue(assert_equal(errorexpected, errorActual, 1e-6));

        // Check Derivatives
        Values values = new Values();
        values.insert(Key.R(1), Ri);
        values.insert(Key.R(2), Rj);
        values.insert(Key.B(1), bias);
        assertTrue(FactorTesting.testFactorJacobians(factor.get(), values, 1e-5, 1e-6));
    }

    @Test
    void testPartialDerivativeExpmap() {
        // Linearization point
        Vector3 biasOmega = new Vector3(0, 0, 0);

        // Measurements
        Vector3 measuredOmega = new Vector3(0.1, 0, 0);
        double deltaT = 0.5;

        ThrowingFunction<Vector3, Rot3> f = (b) -> Rot3.Expmap((measuredOmega.minus(b)).times(deltaT));

        // Compute numerical derivatives
        Matrix expectedH = NumericalDerivative.<//
                Rot3, Vector3, //
                Vector3, Vector3>numericalDerivative11(f, biasOmega, 1e-5);

        Matrix3 Jr = Rot3.ExpmapDerivative((measuredOmega.minus(biasOmega)).times(deltaT));

        Matrix actualH = new Matrix(Jr.times(-1 * deltaT)); // the delta bias appears with the minus sign

        // Compare Jacobians
        assertTrue(assert_equal(expectedH, actualH, 1e-3));
        // 1e-3 needs to be added only when using quaternions for rotations
    }

    @Test
    void testPartialDerivativeLogmap() {
        // Linearization point
        Vector3 thetaHat = new Vector3(0.1, 0.1, 0); /// < Current estimate of rotation rate bias

        ThrowingFunction<Vector3, Vector3> f = (d) -> Rot3.Logmap(Rot3.Expmap(thetaHat).compose(Rot3.Expmap(d)));

        // Compute numerical derivatives
        Vector3 deltaTheta = new Vector3(0, 0, 0);
        Matrix expectedH = NumericalDerivative.<//
                Vector3, Vector3, //
                Vector3, Vector3>numericalDerivative11(f, deltaTheta, 1e-5);

        Vector3 x = thetaHat; // parametrization of so(3)
        Matrix3 X = Matrix3.skewSymmetric(x); // element of Lie algebra so(3): X = x^
        double norm = x.norm();
        Matrix3 actualH = Matrix3.identity().plus(X.times(0.5)).plus(
                X.times(X).times((1 / (norm * norm) - (1 + Math.cos(norm)) / (2 * norm * Math.sin(norm)))));

        // Compare Jacobians
        assertTrue(assert_equal(expectedH, new Matrix(actualH)));
    }

    @Test
    void testfistOrderExponential() {
        // Linearization point
        Vector3 biasOmega = new Vector3(0, 0, 0);

        // Measurements
        Vector3 measuredOmega = new Vector3(0.1, 0, 0);
        double deltaT = 1.0;

        // change w.r.t. linearization point
        double alpha = 0.0;
        Vector3 deltaBiasOmega = new Vector3(alpha, alpha, alpha);

        Matrix3 Jr = Rot3.ExpmapDerivative((measuredOmega.minus(biasOmega)).times(deltaT));

        Matrix3 delRdelBiasOmega = Jr.times(-1.0 * deltaT); // the delta bias appears with the minus sign

        Matrix expectedRot = new Matrix(
                Rot3.Expmap(
                        (measuredOmega.minus(biasOmega)
                                .minus(deltaBiasOmega)).times(deltaT))
                        .matrix());

        Matrix3 hatRot = Rot3.Expmap(
                (measuredOmega.minus(biasOmega)).times(deltaT))
                .matrix();
        Matrix3 actualRot = hatRot.times(Rot3.Expmap(
                delRdelBiasOmega.times(deltaBiasOmega)).matrix());

        // Compare Jacobians
        assertTrue(assert_equal(expectedRot, new Matrix(actualRot)));
    }

    PreintegratedAhrsMeasurements integrateMeasurements(
            Vector3 biasHat,
            List<Vector3> measuredOmegas,
            List<Double> deltaTs) {
        shared_ptr<PreintegratedRotationParams> params = PreintegratedRotationParams
                .newPreintegratedRotationParams(Matrix3.identity());
        PreintegratedAhrsMeasurements result = new PreintegratedAhrsMeasurements(
                params, biasHat);
        for (int i = 0; i < measuredOmegas.size(); ++i) {
            result.integrateMeasurement(measuredOmegas.get(i), deltaTs.get(i));
        }
        return result;
    }

    @Test
    void testFirstOrderPreIntegratedMeasurements() {
        // Linearization point
        Vector3 bias = new Vector3(0, 0, 0); /// < Current estimate of rotation rate bias

        Pose3 body_P_sensor = new Pose3(
                Rot3.Expmap(new Vector3(0, 0.1, 0.1)),
                new Point3(1, 0, 1));

        // Measurements
        List<Vector3> measuredOmegas = new ArrayList<>();
        List<Double> deltaTs = new ArrayList<>();
        measuredOmegas.add(new Vector3(Math.PI / 100.0, 0.0, 0.0));
        deltaTs.add(0.01);
        measuredOmegas.add(new Vector3(Math.PI / 100.0, 0.0, 0.0));
        deltaTs.add(0.01);
        for (int i = 1; i < 100; i++) {
            measuredOmegas.add(
                    new Vector3(Math.PI / 100.0, Math.PI / 300.0, 2 * Math.PI / 100.0));
            deltaTs.add(0.01);
        }

        // Actual preintegrated values
        PreintegratedAhrsMeasurements preintegrated = //
                integrateMeasurements(bias, measuredOmegas, deltaTs);

        ThrowingFunction<Vector3, Rot3> f = //
                (b) -> integrateMeasurements(b, measuredOmegas, deltaTs)
                        .deltaRij();

        // Compute numerical derivatives
        Matrix expectedDelRdelBias = NumericalDerivative.<//
                Rot3, Vector3, //
                Vector3, Vector3>numericalDerivative11(f, bias, 1e-5);
        // Matrix expectedDelRdelBiasOmega = expectedDelRdelBias.rightCols(3);
        // ???
        Matrix expectedDelRdelBiasOmega = expectedDelRdelBias;

        // Compare Jacobians
        assertTrue(assert_equal(expectedDelRdelBiasOmega,
                new Matrix(preintegrated.delRdelBiasOmega()), 1e-3));
        // 1e-3 needs to be added only when using quaternions for rotations
    }

    @Test
    void testErrorWithBiasesAndSensorBodyDisplacement() {
        Vector3 bias = new Vector3(0, 0, 0.3);
        Rot3 Ri = Rot3.Expmap(new Vector3(0, 0, Math.PI / 4.0));
        Rot3 Rj = Rot3.Expmap(new Vector3(0, 0, Math.PI / 4.0 + Math.PI / 10.0));

        // Measurements
        Vector3 omegaCoriolis = new Vector3(0, 0.1, 0.1);
        Vector3 measuredOmega = new Vector3(0, 0, Math.PI / 10.0 + 0.3);
        double deltaT = 1.0;

        shared_ptr<PreintegratedRotationParams> p = //
                PreintegratedRotationParams.newPreintegratedRotationParams();
        p.get().setGyroscopeCovariance(kMeasuredOmegaCovariance);
        p.get().setBodyPSensor(new Pose3(Rot3.Expmap(new Vector3(1, 2, 3)), new Point3(1, 0, 0)));
        PreintegratedAhrsMeasurements pim = new PreintegratedAhrsMeasurements(
                p, new Vector3(0, 0, 0));

        pim.integrateMeasurement(measuredOmega, deltaT);

        // Check preintegrated covariance
        assertTrue(assert_equal(kMeasuredOmegaCovariance, pim.preintMeasCov()));

        // Create factor
        p.get().setOmegaCoriolis(omegaCoriolis);
        shared_ptr<AHRSFactor> factor = AHRSFactor.newAHRSFactor(Key.R(1), Key.R(2), Key.B(1), pim);

        // Check Derivatives
        Values values = new Values();
        values.insert(Key.R(1), Ri);
        values.insert(Key.R(2), Rj);
        values.insert(Key.B(1), bias);
        assertTrue(FactorTesting.testFactorJacobians(factor.get(), values, 1e-5, 1e-6));
    }

    @Test
    void testPIM_predict_and_Jacobians() {
        // --- Setup ---
        Vector3 bias = new Vector3(0.1, -0.1, 0.2);
        Rot3 Ri = Rot3.Roll(Math.PI / 4.0);
        shared_ptr<PreintegratedRotationParams> p = PreintegratedRotationParams.newPreintegratedRotationParams();
        p.get().setGyroscopeCovariance(kMeasuredOmegaCovariance);

        PreintegratedAhrsMeasurements pim = new PreintegratedAhrsMeasurements(p,
                new Vector3(0, 0, 0));

        // // Integrate a few measurements
        Vector3 measuredOmega = new Vector3(0.1, 0.2, Math.PI / 10.0);
        double deltaT = 0.5;
        pim.integrateMeasurement(measuredOmega, deltaT);
        pim.integrateMeasurement(measuredOmega, deltaT);

        // --- Test Prediction Value ---
        // Call the new predict method without requesting Jacobians
        Rot3 predictedRot = pim.predict(Ri, bias);

        // Calculate expected value manually for verification
        Vector3 biasOmegaIncr = bias.minus(pim.biasHat());
        Rot3 expected_biascorrected_delta = pim.biascorrectedDeltaRij(biasOmegaIncr);
        Rot3 expectedRot = Ri.compose(expected_biascorrected_delta);
        assertTrue(assert_equal(expectedRot, predictedRot, 1e-6));

        // --- Test Jacobians ---
        // Define a wrapper for numerical derivatives
        ThrowingFunction2<Rot3, Vector3, Rot3> f = (r, b) -> pim.predict(r, b);

        // Get analytical Jacobians from the predict call
        Matrix H1_actual = new Matrix(new Matrix3(0, 0, 0, 0, 0, 0, 0, 0, 0));
        Matrix H2_actual = new Matrix(new Matrix3(0, 0, 0, 0, 0, 0, 0, 0, 0));
        pim.predict(Ri, bias, H1_actual, H2_actual);

        // Get numerical Jacobians
        Matrix H1_numerical = NumericalDerivative.<//
                Rot3, Vector3, //
                Rot3, Vector3, //
                Vector3, Vector3>numericalDerivative21(f, Ri, bias, 1e-5);

        Matrix H2_numerical = NumericalDerivative.<//
                Rot3, Vector3, //
                Rot3, Vector3, //
                Vector3, Vector3>numericalDerivative22(f, Ri, bias, 1e-5);

        // Compare analytical and numerical Jacobians
        assertTrue(assert_equal(H1_numerical, H1_actual, 1e-7));
        assertTrue(assert_equal(H2_numerical, H2_actual, 1e-7));
    }

    @Test
    void testPIM_predict_and_Jacobians_with_Coriolis() {
        // --- Setup ---
        Vector3 bias = new Vector3(0.1, -0.1, 0.2);
        Rot3 Ri = Rot3.Roll(Math.PI / 4.0);
        Vector3 omegaCoriolis = new Vector3(0.1, 0.05, 0.2);

        shared_ptr<PreintegratedRotationParams> p = PreintegratedRotationParams.newPreintegratedRotationParams();
        p.get().setGyroscopeCovariance(kMeasuredOmegaCovariance);
        p.get().setOmegaCoriolis(omegaCoriolis);

        PreintegratedAhrsMeasurements pim = new PreintegratedAhrsMeasurements(
                p, new Vector3(0, 0, 0));

        // Integrate a few measurements
        Vector3 measuredOmega = new Vector3(0.1, 0.2, Math.PI / 10.0);
        double deltaT = 0.5;
        pim.integrateMeasurement(measuredOmega, deltaT);

        // The rotating-frame attitude law is exact, rather than an additive
        // tangent correction.
        Rot3 biasCorrected = pim.biascorrectedDeltaRij(bias.minus(pim.biasHat()));
        Rot3 expected = Rot3.Expmap(omegaCoriolis.times(-1.0 * pim.deltaTij()))
                .compose(Ri)
                .compose(biasCorrected);
        assertTrue(assert_equal(expected, pim.predict(Ri, bias), 1e-12));

        // --- Test Jacobians ---
        // Define a wrapper for numerical derivatives
        ThrowingFunction2<Rot3, Vector3, Rot3> f = (r, b) -> pim.predict(r, b);

        // Get analytical Jacobians from the predict call
        Matrix H1_actual = new Matrix(new Matrix3(0, 0, 0, 0, 0, 0, 0, 0, 0));
        Matrix H2_actual = new Matrix(new Matrix3(0, 0, 0, 0, 0, 0, 0, 0, 0));
        pim.predict(Ri, bias, H1_actual, H2_actual);

        // Get numerical Jacobians
        Matrix H1_numerical = NumericalDerivative.<//
                Rot3, Vector3, //
                Rot3, Vector3, //
                Vector3, Vector3>numericalDerivative21(f, Ri, bias, 1e-5);
        Matrix H2_numerical = NumericalDerivative.<//
                Rot3, Vector3, //
                Rot3, Vector3, //
                Vector3, Vector3>numericalDerivative22(f, Ri, bias, 1e-5);

        // Compare analytical and numerical Jacobians
        assertTrue(assert_equal(H1_numerical, H1_actual, 1e-7));
        assertTrue(assert_equal(H2_numerical, H2_actual, 1e-7));
    }

    @Test
    void testgraphTest() {
        // linearization point
        Rot3 Ri = Rot3.RzRyRx(0, 0, 0);
        Rot3 Rj = Rot3.RzRyRx(0, Math.PI / 4, 0);
        Vector3 bias = new Vector3(0, 0, 0);

        // PreIntegrator
        Vector3 biasHat = new Vector3(0, 0, 0);
        shared_ptr<PreintegratedRotationParams> params = PreintegratedRotationParams.newPreintegratedRotationParams(
                kMeasuredOmegaCovariance);
        PreintegratedAhrsMeasurements pim = new PreintegratedAhrsMeasurements(params,
                biasHat);

        // Pre-integrate measurements
        Vector3 measuredOmega = new Vector3(0, Math.PI / 20, 0);
        double deltaT = 1;

        // Create Factor
        shared_ptr<Gaussian> model = //
                Gaussian.Covariance(new Matrix(pim.preintMeasCov()), true);
        NonlinearFactorGraph graph = new NonlinearFactorGraph();
        Values values = new Values();
        for (int i = 0; i < 5; ++i) {
            pim.integrateMeasurement(measuredOmega, deltaT);
        }

        // pim.print("Pre integrated measurements");
        shared_ptr<AHRSFactor> factor = AHRSFactor.newAHRSFactor(Key.R(1), Key.R(2), Key.B(1), pim);
        values.insert(Key.R(1), Ri);
        values.insert(Key.R(2), Rj);
        values.insert(Key.B(1), bias);
        graph.add(factor);
        LevenbergMarquardtOptimizer optimizer = new LevenbergMarquardtOptimizer(graph, values);
        Values result = optimizer.optimize();
        Rot3 expectedRot = Rot3.RzRyRx(0, Math.PI / 4, 0);
        assertTrue(assert_equal(expectedRot, result.atRot3(Key.R(2))));
    }

    @Test
    void testbodyPSensorWithBias() {
        // using noiseModel::Diagonal;

        int numRotations = 10;
        Vector3 noiseBetweenBiasSigma = new Vector3(3.0e-6, 3.0e-6, 3.0e-6);
        shared_ptr<Diagonal> biasNoiseModel = Diagonal.Sigmas(noiseBetweenBiasSigma);

        // Measurements in the sensor frame:
         double omega = 0.1;
         Vector3 realOmega = new Vector3(omega, 0, 0);
         Vector3 realBias= new Vector3(1, 2, 3); // large !
         Vector3 measuredOmega = realOmega.plus(realBias);

        shared_ptr<PreintegratedRotationParams> p = PreintegratedRotationParams.newPreintegratedRotationParams();
        p.get().setBodyPSensor(new Pose3(Rot3.Yaw(Math.PI/2), new Point3(0, 0, 0)));
        p.get().setGyroscopeCovariance( Matrix3.identity().times(1e-8));
        double deltaT = 0.005;

        // Specify noise values on priors
        Vector3 priorNoisePoseSigmas = new Vector3(0.001, 0.001, 0.001);
        Vector3 priorNoiseBiasSigmas = new Vector3(0.5e-1, 0.5e-1, 0.5e-1);
        shared_ptr<Diagonal> priorNoisePose = Diagonal.Sigmas(priorNoisePoseSigmas);
        shared_ptr<Diagonal> priorNoiseBias = Diagonal.Sigmas(priorNoiseBiasSigmas);

        // Create a factor graph with priors on initial pose, velocity and bias
        NonlinearFactorGraph graph = new NonlinearFactorGraph();
        Values values = new Values();

        graph.addPrior(Key.R(0), new Rot3(), priorNoisePose);
        values.insert(Key.R(0), new Rot3());

        // The key to this test is that we specify the bias, in the sensor frame, as
        // known a priori. We also create factors below that encode our assumption
        // that this bias is constant over time In theory, after optimization, we
        // should recover that same bias estimate
        graph.addPrior(Key.B(0), realBias, priorNoiseBias);
        values.insert(Key.B(0), realBias);

        // Now add IMU factors and bias noise models
         Vector3 zeroBias = new Vector3(0, 0, 0);
        for (int i = 1; i < numRotations; i++) {
        PreintegratedAhrsMeasurements pim = new PreintegratedAhrsMeasurements(p,
        realBias);
        for (int j = 0; j < 200; ++j)
        pim.integrateMeasurement(measuredOmega, deltaT);

        // Create factors
        graph.add(AHRSFactor.newAHRSFactor(
            Key.R(i - 1), Key.R(i), Key.B(i - 1), pim));
        graph.add(BetweenFactorVector3.newBetweenFactorVector3(
            Key.B(i - 1), Key.B(i), zeroBias, biasNoiseModel));

        values.insert(Key.R(i), new Rot3());
        values.insert(Key.B(i), realBias);
        }

        // Finally, optimize, and get bias at last time step
        LevenbergMarquardtParams params = new LevenbergMarquardtParams();
        // params.setVerbosityLM("SUMMARY");
        Values result = new LevenbergMarquardtOptimizer(
            graph, values, params).optimize();
        Vector3 biasActual = result.atVector3(Key.B(numRotations - 1));

        // Bias should be a self-fulfilling prophesy:
        assertTrue(assert_equal(realBias, biasActual, 1e-3));

        // Check that the successive rotations are all `omega` apart:
        for (int i = 0; i < numRotations; i++) {
        Rot3 expectedRot = Rot3.Pitch(omega * i);
        Rot3 actualRot = result.atRot3(Key.R(i));
        assertTrue(assert_equal(expectedRot, actualRot, 1e-3));
        }
    }

}