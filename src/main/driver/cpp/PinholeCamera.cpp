#define _USE_MATH_DEFINES
#include <gtsam/geometry/Cal3DS2.h>
#include <gtsam/geometry/Cal3Fisheye.h>
#include <gtsam/geometry/PinholeCamera.h>
#include <gtsam/geometry/PinholePose.h>

#include <cmath>

extern "C" {
gtsam::PinholeCamera<gtsam::Cal3DS2>* PinholeCameraCal3DS2(
    const gtsam::Pose3* pose, const gtsam::Cal3DS2* K) {
    return new gtsam::PinholeCamera<gtsam::Cal3DS2>(*pose, *K);
}
void PinholeCameraCal3DS2_delete(gtsam::PinholeCamera<gtsam::Cal3DS2>* p) {
    delete p;
}
gtsam::Point2* PinholeCameraCal3DS2_project(
    const gtsam::PinholeCamera<gtsam::Cal3DS2>* camera,
    const gtsam::Point3* pw) {
    try {
        return new gtsam::Point2(camera->project(*pw));
    } catch (gtsam::CheiralityException& e) {
        std::cout << "caught CheiralityException: " << e.what() << std::endl;
        return nullptr;
    }
}

////

gtsam::PinholeCamera<gtsam::Cal3Fisheye>* PinholeCameraCal3Fisheye(
    const gtsam::Pose3* pose, const gtsam::Cal3Fisheye* K) {
    return new gtsam::PinholeCamera<gtsam::Cal3Fisheye>(*pose, *K);
}
void PinholeCameraCal3Fisheye_delete(
    gtsam::PinholeCamera<gtsam::Cal3Fisheye>* p) {
    delete p;
}
gtsam::Point2* PinholeCameraCal3Fisheye_project(
    const gtsam::PinholeCamera<gtsam::Cal3Fisheye>* camera,
    const gtsam::Point3* pw) {
    try {
        return new gtsam::Point2(camera->project(*pw));
    } catch (gtsam::CheiralityException& e) {
        std::cout << "caught CheiralityException: " << e.what() << std::endl;
        return nullptr;
    }
}
}