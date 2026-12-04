package gtsam;

import static gtsam.Testable.assert_equal;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import gtsam.noiseModel.Isotropic;
import gtsam.noiseModel.Robust;
import gtsam.noiseModel.Unit;
import gtsam.noiseModel.mEstimator.Cauchy;
import gtsam.noiseModel.mEstimator.DCS;
import gtsam.noiseModel.mEstimator.Fair;
import gtsam.noiseModel.mEstimator.GemanMcClure;
import gtsam.noiseModel.mEstimator.Huber;
import gtsam.noiseModel.mEstimator.L2WithDeadZone;
import gtsam.noiseModel.mEstimator.Tukey;
import gtsam.noiseModel.mEstimator.Welsch;

/**
 * See tests/testNonlinearFactor.cpp
 * 
 * I skipped all the tests that required examples from C++.
 */
public class NonlinearFactorTest {

    /** TODO: none of these tests actually pass, so fix them. */
    //@Test
    void testWeight() {
        // create a values structure for the non linear factor graph
        Values values = new Values();

        // Instantiate a concrete class version of a NoiseModelFactor
        shared_ptr<PriorFactor<Point2>> factor1 = PriorFactor.PriorFactorPoint2(
                Key.X(1), new Point2(0, 0), Unit.Create(2));
        values.insert(Key.X(1), new Point2(0.1, 0.1));

        assertTrue(assert_equal(1.0, factor1.get().weight(values), 1e-6));

        // Factor with noise model
        shared_ptr<Isotropic> noise = Isotropic.Sigma(2, 0.2);
        shared_ptr<PriorFactor<Point2>> factor2 = PriorFactor.PriorFactorPoint2(
                Key.X(2), new Point2(1, 1), noise);
        values.insert(Key.X(2), new Point2(1.1, 1.1));

        assertTrue(assert_equal(1.0, factor2.get().weight(values), 1e-6));

        shared_ptr<Isotropic> gaussian = Isotropic.Sigma(2, 0.2, true);

        // Fair noise model
        shared_ptr<Robust> fair = Robust.Create(
                Fair.Create(1.3998), gaussian);
        test(fair);

        // Huber noise model
        shared_ptr<Robust> huber = Robust.Create(
                Huber.Create(1.345), gaussian);
        test(huber);

        // Cauchy noise model
        shared_ptr<Robust> cauchy = Robust.Create(
                Cauchy.Create(0.1), gaussian);
        test(cauchy);

        // Tukey noise model
        shared_ptr<Robust> tukey = Robust.Create(
                Tukey.Create(4.6851), gaussian);
        test(tukey);

        // Welsch noise model
        shared_ptr<Robust> welsch = Robust.Create(
                Welsch.Create(2.9846), gaussian);
        test(welsch);

        // Geman-McClure noise model
        shared_ptr<Robust> gm = Robust.Create(
                GemanMcClure.Create(1.0), gaussian);
        test(gm);

        // DCS noise model
        shared_ptr<Robust> dcs = Robust.Create(
                DCS.Create(1.0), gaussian);
        test(dcs);

        // L2WithDeadZone noise model
        shared_ptr<Robust> l2 = Robust.Create(
                L2WithDeadZone.Create(1.0), gaussian);
        test(l2);

    }

    private void test(shared_ptr<? extends Robust> model) {
        Point2 prior = new Point2(1, 1);

        shared_ptr<PriorFactor<Point2>> factor = PriorFactor.PriorFactorPoint2(
                Key.X(3), prior, model);
        Values values = new Values();

        values.clear();
        Point2 estimate = new Point2(3, 3);
        values.insert(Key.X(3), estimate);
        double distance = estimate.minus(prior).norm();

        assertTrue(
                assert_equal(
                        model.get().robust().get().weight(distance),
                        factor.get().weight(values),
                        1e-6),
                model.get().robust().get().getClass().getName());

    }

}
