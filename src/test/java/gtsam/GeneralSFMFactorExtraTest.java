package gtsam;

import org.junit.jupiter.api.Test;

import gtsam.noiseModel.Isotropic;

/**
 * The GeneralSFMFactor test in cpp doesn't test anything interesting, so
 * I made these examples.
 * 
 * See gtsam/slam/doc/GeneralSFMFactor.ipynb
 */
public class GeneralSFMFactorExtraTest {

    @Test
    void test0() {
        Pose3 camera_pose = new Pose3();
        Key pose_key = Key.X(0);

        Point3 landmark = new Point3(0, 0, 5); // Point 5m in front of camera
        Key landmark_key = Key.L(0);

        Point2 measured_pt = new Point2(320, 240);// Measurement in pixels

        shared_ptr<Isotropic> sfm_noise = Isotropic.Sigma(2, 1.0);
        Key calib_key = Key.K(0);

        shared_ptr<GeneralSFMFactor2Cal3DS2> factor2 = GeneralSFMFactor2Cal3DS2.newGeneralSFMFactor2Cal3DS2(
                measured_pt, sfm_noise, pose_key, landmark_key, calib_key);

        // should print
        // keys = { x0 l0 k0 }
        // noise model: unit (2)
        // GeneralSFMFactor2: .z[
        // 320;
        // 240
        // ]
        factor2.get().print();

        Values values2 = new Values();
        Cal3DS2 calibration = new Cal3DS2(500, 500, 0, 320, 240, 0, 0, 0, 0); // fx, fy, s, u0, v0
        values2.insert(pose_key, camera_pose);
        values2.insert(landmark_key, landmark);
        values2.insert(calib_key, calibration);

        // should be zero
        double error2 = factor2.get().error(values2);
        System.out.printf("Error for GeneralSFMFactor2: %f\n", error2);

        Vector2 errV = factor2.get().evaluateError(
                camera_pose, landmark, calibration, new Matrix(), new Matrix(), new Matrix());

        // should be (0, 0)
        System.out.printf("errV %f %f\n", errV.at(0), errV.at(1));
    }

    @Test
    void test1() {
        Pose3 camera_pose = new Pose3();
        Key pose_key = Key.X(0);

        Point3 landmark = new Point3(0, 0, 5); // Point 5m in front of camera

        Point2 measured_pt = new Point2(320, 240);// Measurement in pixels
        shared_ptr<Isotropic> sfm_noise = Isotropic.Sigma(2, 1.0);
        Key calib_key = Key.K(0);

        shared_ptr<GenericProjectionFactor2Cal3DS2> factor2 = GenericProjectionFactor2Cal3DS2
                .newGenericProjectionFactor2Cal3DS2(
                        pose_key, calib_key, landmark, measured_pt, sfm_noise, false);

        // should print
        // keys = { x0 l0 k0 }
        // noise model: unit (2)
        // GeneralSFMFactor2: .z[
        // 320;
        // 240
        // ]
        factor2.get().print();

        Values values2 = new Values();
        Cal3DS2 calibration = new Cal3DS2(500, 500, 0, 320, 240, 0, 0, 0, 0); // fx, fy, s, u0, v0
        values2.insert(pose_key, camera_pose);
        values2.insert(calib_key, calibration);

        // should be zero
        double error2 = factor2.get().error(values2);
        System.out.printf("Error for GeneralSFMFactor2: %f\n", error2);

        Vector2 errV = factor2.get().evaluateError(
                camera_pose, calibration, new Matrix(), new Matrix());

        // should be (0, 0)
        System.out.printf("errV %f %f\n", errV.at(0), errV.at(1));
    }

}
