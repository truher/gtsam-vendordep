package gtsam;

import static gtsam.Testable.assert_equal;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.junit.jupiter.api.Test;

import gtsam.noiseModel.Diagonal;

public class PlanarProjectionFactorExtraTest {
    // exactly like testPlanarProjectionFactor.h
    // TODO: RE-ENABLE THIS TEST!
    // @Test
    void testCheiralityError() {
        Point3 landmark = new Point3(0, 0, 0);
        Point2 measured = new Point2(200, 200);
        Pose3 offset = new Pose3(
                new Rot3(//
                        0, 0, 1, //
                        -1, 0, 0, //
                        0, -1, 0),
                new Point3(0, 0, 0.5));
        Cal3DS2 calib = new Cal3DS2(200.0, 200.0, 0.0, 200.0, 200.0, 0.0, 0.0);
        shared_ptr<Diagonal> model = Diagonal.Sigmas(new Vector2(2, 2));
        shared_ptr<PlanarProjectionFactor1> factor = //
                PlanarProjectionFactor1.newPlanarProjectionFactor1(
                        Key.X(0), landmark, measured, offset, calib, model);
        Pose2 pose = new Pose2(1, 0, 0);
        Matrix H = new Matrix();
        Vector2 err = factor.get().evaluateError(pose, H);
        System.out.printf("err (%f %f)\n", err.at(0), err.at(1));
        H.print("H");
        // do the same composition as the predict() method
        Pose3 p3 = new Pose3(pose).compose(offset);
        Point3 landmarkInCameraFrame = p3.transformTo(landmark);
        System.out.printf("landmark In Camera Frame (%f %f %f)\n",
                landmarkInCameraFrame.x(),
                landmarkInCameraFrame.y(),
                landmarkInCameraFrame.z());
    }

    // cheirality exception troubleshooting.
    // TODO: RE-ENABLE THIS TEST!
    // @Test
    void testCheirality() {
        long t_us = 0;
        // put the landmark right in the middle.
        Point3 landmark = new Point3(8, 4, 0.5);
        Point2 measurement = new Point2(400, 300);
        Pose3 camera_offset = new Pose3(
                new Rot3(//
                        0, 0, 1, //
                        -1, 0, 0, //
                        0, -1, 0),
                new Point3(0, 0, 0.5));
        Cal3DS2 calib = new Cal3DS2(200.0, 200.0, 0.0, 400.0, 300.0, -0.2, 0.1);
        shared_ptr<Diagonal> noise = Diagonal.Sigmas(new Vector2(2, 2));
        shared_ptr<PlanarProjectionFactor1> f = //
                PlanarProjectionFactor1.newPlanarProjectionFactor1(
                        Key.X(t_us),
                        landmark,
                        measurement,
                        camera_offset,
                        calib,
                        noise);
        {
            // camera facing the target
            Matrix H = new Matrix();
            // body pose
            Pose2 pose = new Pose2(4, 4, 0);
            Vector2 err = f.get().evaluateError(pose, H);
            System.out.printf("err (%f %f)\n", err.at(0), err.at(1));
            H.print("H");
            // do the same composition as the predict() method
            Pose3 p3 = new Pose3(pose).compose(camera_offset);
            Point3 landmarkInCameraFrame = p3.transformTo(landmark);
            System.out.printf("landmark In Camera Frame (%f %f %f)\n",
                    landmarkInCameraFrame.x(),
                    landmarkInCameraFrame.y(),
                    landmarkInCameraFrame.z());
        }
        {
            // same position, looking away
            Matrix H = new Matrix();
            Pose2 pose = new Pose2(4, 4, 0.1);
            Vector2 err = f.get().evaluateError(pose, H);
            System.out.printf("err (%f %f)\n", err.at(0), err.at(1));
            H.print("H");
            // do the same composition as the predict() method
            Pose3 p3 = new Pose3(pose).compose(camera_offset);
            Point3 landmarkInCameraFrame = p3.transformTo(landmark);
            System.out.printf("landmark In Camera Frame (%f %f %f)\n",
                    landmarkInCameraFrame.x(),
                    landmarkInCameraFrame.y(),
                    landmarkInCameraFrame.z());
        }
        {
            // what if the view is "behind"?
            Matrix H = new Matrix();
            Pose2 pose = new Pose2(12, 4, 0);
            Vector2 err = f.get().evaluateError(pose, H);
            System.out.printf("err (%f %f)\n", err.at(0), err.at(1));
            H.print("H");
            // do the same composition as the predict() method
            Pose3 p3 = new Pose3(pose).compose(camera_offset);
            Point3 landmarkInCameraFrame = p3.transformTo(landmark);
            System.out.printf("landmark In Camera Frame (%f %f %f)\n",
                    landmarkInCameraFrame.x(),
                    landmarkInCameraFrame.y(),
                    landmarkInCameraFrame.z());
        }
    }

    // Tests for PlanarProjectionFactor2

    @Test
    void testError1_1() {
        Point2 measured = new Point2(200, 200);
        Pose3 offset = new Pose3(
                new Rot3(0, 0, 1, //
                        -1, 0, 0, //
                        0, -1, 0),
                new Point3(0, 0, 0));
        Cal3DS2 calib = new Cal3DS2(200, 200, 0, 200, 200, 0, 0);
        shared_ptr<Diagonal> model = Diagonal.Sigmas(new Vector2(1, 1));
        shared_ptr<PlanarProjectionFactor2> factor = PlanarProjectionFactor2.newPlanarProjectionFactor2(
                Key.X(0), Key.L(0), measured, offset, calib, model);
        Pose2 pose = new Pose2(0, 0, 0);
        Point3 landmark = new Point3(1, 0, 0);
        Matrix Hpose = new Matrix();
        Matrix Hlandmark = new Matrix();
        Vector2 err = factor.get().evaluateError(pose, landmark, Hpose, Hlandmark);

        assertTrue(assert_equal(err, new Vector2(0.0, 0.0), 1e-6));

        assertTrue(assert_equal(Hpose, new Matrix(new double[][] { //
                { 0, 200, 200 }, //
                { 0, 0, 0 } }), 1e-6));
        assertTrue(assert_equal(Hlandmark, new Matrix(new double[][] { //
                { 0, -200, 0 }, //
                { 0, 0, -200 } }), 1e-6));
    }

    @Test
    void Error1_2() {
        Point2 measured = new Point2(0, 0);
        Pose3 offset = new Pose3(
                new Rot3(0, 0, 1, //
                        -1, 0, 0, //
                        0, -1, 0),
                new Point3(0, 0, 0));
        Cal3DS2 calib = new Cal3DS2(200, 200, 0, 200, 200, 0, 0);
        shared_ptr<Diagonal> model = Diagonal.Sigmas(new Vector2(1, 1));
        shared_ptr<PlanarProjectionFactor2> factor = PlanarProjectionFactor2.newPlanarProjectionFactor2(
                Key.X(0), Key.L(0), measured, offset, calib, model);
        Pose2 pose = new Pose2(0, 0, 0);
        Point3 landmark = new Point3(1, 1, 1);
        Matrix Hpose = new Matrix();
        Matrix Hlandmark = new Matrix();
        Vector2 err = factor.get().evaluateError(pose, landmark, Hpose, Hlandmark);

        assertTrue(assert_equal(err, new Vector2(0.0, 0.0), 1e-6));

        assertTrue(assert_equal(Hpose, new Matrix(new double[][] { //
                { -200, 200, 400 }, //
                { -200, 0, 200 } }), 1e-6));
        assertTrue(assert_equal(Hlandmark, new Matrix(new double[][] { //
                { 200, -200, 0 }, //
                { 200, 0, -200 } }), 1e-6));
    }

    @Test
    void test1() {
        Point3 landmark = new Point3(1, 1, 1);
        Point2 measured = new Point2(0, 0);
        Pose3 offset = new Pose3(
                new Rot3(0, 0, 1, //
                        -1, 0, 0, //
                        0, -1, 0),
                new Point3(0, 0, 0));
        Cal3DS2 calib = new Cal3DS2(200, 200, 0, 200, 200, 0, 0);
        shared_ptr<Diagonal> model = Diagonal.Sigmas(new Vector2(1, 1));
        shared_ptr<PlanarProjectionFactor1> factor = PlanarProjectionFactor1.newPlanarProjectionFactor1(
                Key.X(0), landmark, measured, offset, calib, model);
        Pose2 pose = new Pose2(0, 0, 0);
        Matrix Hpose = new Matrix();
        Vector2 err = factor.get().evaluateError(pose, Hpose);

        assertTrue(assert_equal(
                new Vector2(0.0, 0.0),
                err, 1e-6));

        assertTrue(assert_equal(
                new Matrix(new double[][] { //
                        { -200, 200, 400 }, //
                        { -200, 0, 200 } }),
                Hpose, 1e-6));
    }

    @Test
    void test4() {
        // landmark is ahead, left, and up
        Point3 landmark = new Point3(1, 1, 1);
        // measurement is the upper left corner
        Point2 measured = new Point2(-1, -1);
        Pose3 offset = new Pose3(
                new Rot3(0, 0, 1, //
                        -1, 0, 0, //
                        0, -1, 0),
                new Point3(0, 0, 0));
        shared_ptr<Diagonal> model = Diagonal.Sigmas(new Vector2(1, 1));
        shared_ptr<PlanarProjectionFactor4> factor = PlanarProjectionFactor4.newPlanarProjectionFactor4(
                Key.X(0), landmark, measured, offset, model);
        Pose2 pose = new Pose2(0, 0, 0);
        Matrix Hpose = new Matrix();

        Vector2 err = factor.get().evaluateError(pose, Hpose);

        assertTrue(assert_equal(
                new Vector2(0.0, 0.0),
                err, 1e-6));

        assertTrue(assert_equal(
                new Matrix(new double[][] { //
                        { -1, 1, 2 }, //
                        { -1, 0, 1 } }),
                Hpose, 1e-6));
    }

    @Test
    void test5() {
        // landmark is ahead, left, and up
        Point3 landmark = new Point3(1, 1, 1);
        // measurement is the upper left corner
        Point2 measured = new Point2(-1, -1);
        Pose3 offset = new Pose3(
                new Rot3(0, 0, 1, //
                        -1, 0, 0, //
                        0, -1, 0),
                new Point3(0, 0, 0));
        shared_ptr<Diagonal> model = Diagonal.Sigmas(new Vector2(1, 1));
        shared_ptr<PlanarProjectionFactor5> factor = PlanarProjectionFactor5.newPlanarProjectionFactor5(
                Key.X(0), Key.X(1), 0.5, landmark, measured, offset, model);
        Pose2 pose_a = new Pose2(0, 1, 0);
        Pose2 pose_b = new Pose2(0, -1, 0);
        Matrix Hpose_a = new Matrix();
        Matrix Hpose_b = new Matrix();

        Vector2 err = factor.get().evaluateError(pose_a, pose_b, Hpose_a, Hpose_b);

        assertTrue(assert_equal(
                new Vector2(0.0, 0.0),
                err, 1e-6));
                
        assertTrue(assert_equal(
                new Matrix(new double[][] { //
                        { -0.5, 0.5, 0.75 }, //
                        { -0.5, 0, 0.25 } }),
                Hpose_a, 1e-6));

        assertTrue(assert_equal(
                new Matrix(new double[][] { //
                        { -0.5, 0.5, 1.25 }, //
                        { -0.5, 0, 0.75 } }),
                Hpose_b, 1e-6));
    }

}
