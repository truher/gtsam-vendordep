#define _USE_MATH_DEFINES
#include <gtsam/base/types.h>
#include <gtsam/geometry/Cal3DS2.h>
#include <gtsam/geometry/Cal3Fisheye.h>
#include <gtsam/geometry/Point2.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/slam/ProjectionFactor.h>

#include <cmath>

extern "C" {
std::shared_ptr<gtsam::GenericProjectionFactor<gtsam::Pose3, gtsam::Point3,
                                               gtsam::Cal3DS2>>*
GenericProjectionFactorCal3DS2(                //
    const gtsam::Point2* measured,             //
    const gtsam::SharedNoiseModel* model,      //
    const gtsam::Key poseKey,                  //
    const gtsam::Key pointKey,                 //
    const std::shared_ptr<gtsam::Cal3DS2>* K,  //
    const bool throwCheirality,                //
    const bool verboseCheirality) {
    return new std::shared_ptr<gtsam::GenericProjectionFactor<
        gtsam::Pose3, gtsam::Point3, gtsam::Cal3DS2>>(  //
        new gtsam::GenericProjectionFactor<gtsam::Pose3, gtsam::Point3,
                                           gtsam::Cal3DS2>(  //
            *measured, *model, poseKey, pointKey, *K, throwCheirality,
            verboseCheirality));
}
gtsam::Vector2* GenericProjectionFactorCal3DS2_evaluateError(
    gtsam::GenericProjectionFactor<gtsam::Pose3, gtsam::Point3,
                                   gtsam::Cal3DS2>* p,  //
    const gtsam::Pose3* pose,                           //
    const gtsam::Point3* point,                         //
    gtsam::Matrix* H1,                                  //
    gtsam::Matrix* H2) {
    return new gtsam::Vector2(p->evaluateError(*pose, *point, H1, H2));
}

std::shared_ptr<gtsam::GenericProjectionFactor<gtsam::Pose3, gtsam::Point3,
                                               gtsam::Cal3Fisheye>>*
GenericProjectionFactorCal3Fisheye(                //
    const gtsam::Point2* measured,             //
    const gtsam::SharedNoiseModel* model,      //
    const gtsam::Key poseKey,                  //
    const gtsam::Key pointKey,                 //
    const std::shared_ptr<gtsam::Cal3Fisheye>* K,  //
    const bool throwCheirality,                //
    const bool verboseCheirality) {
    return new std::shared_ptr<gtsam::GenericProjectionFactor<
        gtsam::Pose3, gtsam::Point3, gtsam::Cal3Fisheye>>(  //
        new gtsam::GenericProjectionFactor<gtsam::Pose3, gtsam::Point3,
                                           gtsam::Cal3Fisheye>(  //
            *measured, *model, poseKey, pointKey, *K, throwCheirality,
            verboseCheirality));
}
gtsam::Vector2* GenericProjectionFactorCal3Fisheye_evaluateError(
    gtsam::GenericProjectionFactor<gtsam::Pose3, gtsam::Point3,
                                   gtsam::Cal3Fisheye>* p,  //
    const gtsam::Pose3* pose,                           //
    const gtsam::Point3* point,                         //
    gtsam::Matrix* H1,                                  //
    gtsam::Matrix* H2) {
    return new gtsam::Vector2(p->evaluateError(*pose, *point, H1, H2));
}

std::shared_ptr<gtsam::GenericProjectionFactor2<gtsam::Cal3DS2>>*
GenericProjectionFactor2Cal3DS2(const gtsam::Key poseKey,              //
                                const gtsam::Key calibKey,             //
                                const gtsam::Point3* landmark,         //
                                const gtsam::Point2* measured,         //
                                const gtsam::SharedNoiseModel* model,  //
                                const bool verboseCheirality) {
    return new std::shared_ptr<gtsam::GenericProjectionFactor2<gtsam::Cal3DS2>>(
        new gtsam::GenericProjectionFactor2<gtsam::Cal3DS2>(
            poseKey, calibKey, *landmark, *measured, *model,
            verboseCheirality));
}
gtsam::Vector2* GenericProjectionFactor2Cal3DS2_evaluateError(
    gtsam::GenericProjectionFactor2<gtsam::Cal3DS2>* p,  //
    const gtsam::Pose3* pose3,                           //
    const gtsam::Cal3DS2* calib,                         //
    gtsam::Matrix* Dpose,                                //
    gtsam::Matrix* Dcal) {
    return new gtsam::Vector2(p->evaluateError(*pose3, *calib, Dpose, Dcal));
}

std::shared_ptr<gtsam::GenericProjectionFactor2<gtsam::Cal3Fisheye>>*
GenericProjectionFactor2Cal3Fisheye(const gtsam::Key poseKey,              //
                                const gtsam::Key calibKey,             //
                                const gtsam::Point3* landmark,         //
                                const gtsam::Point2* measured,         //
                                const gtsam::SharedNoiseModel* model,  //
                                const bool verboseCheirality) {
    return new std::shared_ptr<gtsam::GenericProjectionFactor2<gtsam::Cal3Fisheye>>(
        new gtsam::GenericProjectionFactor2<gtsam::Cal3Fisheye>(
            poseKey, calibKey, *landmark, *measured, *model,
            verboseCheirality));
}
gtsam::Vector2* GenericProjectionFactor2Cal3Fisheye_evaluateError(
    gtsam::GenericProjectionFactor2<gtsam::Cal3Fisheye>* p,  //
    const gtsam::Pose3* pose3,                           //
    const gtsam::Cal3Fisheye* calib,                         //
    gtsam::Matrix* Dpose,                                //
    gtsam::Matrix* Dcal) {
    return new gtsam::Vector2(p->evaluateError(*pose3, *calib, Dpose, Dcal));
}

std::shared_ptr<gtsam::GenericProjectionFactor3<gtsam::Cal3DS2>>*
GenericProjectionFactor3Cal3DS2(const gtsam::Key poseKey,                  //
                                const gtsam::Point3* landmark,             //
                                const gtsam::Point2* measured,             //
                                const gtsam::Pose3* bTc,                   //
                                const std::shared_ptr<gtsam::Cal3DS2>* K,  //
                                const gtsam::SharedNoiseModel* model,      //
                                const bool verboseCheirality) {
    return new std::shared_ptr<gtsam::GenericProjectionFactor3<gtsam::Cal3DS2>>(
        new gtsam::GenericProjectionFactor3<gtsam::Cal3DS2>(
            poseKey, *landmark, *measured, *bTc, *K, *model,
            verboseCheirality));
}
gtsam::Vector2* GenericProjectionFactor3Cal3DS2_evaluateError(
    gtsam::GenericProjectionFactor3<gtsam::Cal3DS2>* p,  //
    const gtsam::Pose3* wTb,                             //
    gtsam::Matrix* HwTb) {
    return new gtsam::Vector2(p->evaluateError(*wTb, HwTb));
}

std::shared_ptr<gtsam::GenericProjectionFactor3<gtsam::Cal3Fisheye>>*
GenericProjectionFactor3Cal3Fisheye(const gtsam::Key poseKey,                  //
                                const gtsam::Point3* landmark,             //
                                const gtsam::Point2* measured,             //
                                const gtsam::Pose3* bTc,                   //
                                const std::shared_ptr<gtsam::Cal3Fisheye>* K,  //
                                const gtsam::SharedNoiseModel* model,      //
                                const bool verboseCheirality) {
    return new std::shared_ptr<gtsam::GenericProjectionFactor3<gtsam::Cal3Fisheye>>(
        new gtsam::GenericProjectionFactor3<gtsam::Cal3Fisheye>(
            poseKey, *landmark, *measured, *bTc, *K, *model,
            verboseCheirality));
}
gtsam::Vector2* GenericProjectionFactor3Cal3Fisheye_evaluateError(
    gtsam::GenericProjectionFactor3<gtsam::Cal3Fisheye>* p,  //
    const gtsam::Pose3* wTb,                             //
    gtsam::Matrix* HwTb) {
    return new gtsam::Vector2(p->evaluateError(*wTb, HwTb));
}

std::shared_ptr<gtsam::GenericProjectionFactor4>* GenericProjectionFactor4(  //
    const gtsam::Key poseKey,                                                //
    const gtsam::Point3* landmark,                                           //
    const gtsam::Point2* measured,                                           //
    const gtsam::Pose3* bTc,                                                 //
    const gtsam::SharedNoiseModel* model,                                    //
    const bool verboseCheirality) {                                          //
    return new std::shared_ptr<gtsam::GenericProjectionFactor4>(             //
        new gtsam::GenericProjectionFactor4(                                 //
            poseKey, *landmark, *measured, *bTc, *model, verboseCheirality));
}
gtsam::Vector2* GenericProjectionFactor4_evaluateError(  //
    gtsam::GenericProjectionFactor4* p,                  //
    const gtsam::Pose3* wTb,                             //
    gtsam::Matrix* HwTb) {                               //
    return new gtsam::Vector2(p->evaluateError(*wTb, HwTb));
}
std::shared_ptr<gtsam::GenericProjectionFactor5>* GenericProjectionFactor5(  //
    const gtsam::Key poseKey_a,                                              //
    const gtsam::Key poseKey_b,                                              //
    double alpha,                                                            //
    const gtsam::Point3* landmark,                                           //
    const gtsam::Point2* measured,                                           //
    const gtsam::Pose3* bTc,                                                 //
    const gtsam::SharedNoiseModel* model,                                    //
    const bool verboseCheirality) {                                          //
    return new std::shared_ptr<gtsam::GenericProjectionFactor5>(             //
        new gtsam::GenericProjectionFactor5(                                 //
            poseKey_a, poseKey_b, alpha, *landmark, *measured, *bTc, *model,
            verboseCheirality));
}
gtsam::Vector2* GenericProjectionFactor5_evaluateError(  //
    gtsam::GenericProjectionFactor5* p,                  //
    const gtsam::Pose3* wTb_a,                           //
    const gtsam::Pose3* wTb_b,                           //
    gtsam::Matrix* HwTb_a,                               //
    gtsam::Matrix* HwTb_b) {                             //
    return new gtsam::Vector2(p->evaluateError(*wTb_a, *wTb_b, HwTb_a, HwTb_b));
}
}