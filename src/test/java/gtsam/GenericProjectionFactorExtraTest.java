package gtsam;

import static gtsam.Testable.assert_equal;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import gtsam.noiseModel.Diagonal;

public class GenericProjectionFactorExtraTest {
    @Test
    void test4() {
        Point3 landmark = new Point3(1, 1, 1);
        Point2 measured = new Point2(0, 0);
        Pose3 offset = new Pose3(
                new Rot3(0, 0, 1, //
                        -1, 0, 0, //
                        0, -1, 0),
                new Point3(0, 0, 0));
        shared_ptr<Diagonal> model = Diagonal.Sigmas(new Vector2(1, 1));
        shared_ptr<GenericProjectionFactor4> factor = GenericProjectionFactor4.newGenericProjectionFactor4(
                Key.X(0), landmark, measured, offset, model, false);
        Pose3 pose = new Pose3();
        Matrix Hpose = new Matrix();
        Matrix Hlandmark = new Matrix();
        Vector2 err = factor.get().evaluateError(pose, Hpose);

        assertTrue(assert_equal(err, new Vector2(0.0, 0.0), 1e-6));

        assertTrue(assert_equal(Hpose, new Matrix(new double[][] { //
                { -200, 200, 400 }, //
                { -200, 0, 200 } }), 1e-6));
        assertTrue(assert_equal(Hlandmark, new Matrix(new double[][] { //
                { 200, -200, 0 }, //
                { 200, 0, -200 } }), 1e-6));
    }

}
