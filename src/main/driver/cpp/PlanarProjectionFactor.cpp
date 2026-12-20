#define _USE_MATH_DEFINES
#include <gtsam/base/types.h>
#include <gtsam/geometry/Point2.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/slam/PlanarProjectionFactor.h>

#include <cmath>

extern "C" {
std::shared_ptr<gtsam::PlanarProjectionFactor1>* PlanarProjectionFactor1(  //
    const gtsam::Key poseKey,                                              //
    const gtsam::Point3* landmark,                                         //
    const gtsam::Point2* measured,                                         //
    const gtsam::Pose3* bTc,                                               //
    const gtsam::Cal3DS2* calib,                                           //
    const gtsam::SharedNoiseModel* model) {                                //
    return new std::shared_ptr<gtsam::PlanarProjectionFactor1>(            //
        new gtsam::PlanarProjectionFactor1(                                //
            poseKey, *landmark, *measured, *bTc, *calib, *model));
}
gtsam::Vector2* PlanarProjectionFactor1_evaluateError(  //
    gtsam::PlanarProjectionFactor1* p,                  //
    const gtsam::Pose2* wTb,                            //
    gtsam::Matrix* HwTb) {                              //
    return new gtsam::Vector2(p->evaluateError(*wTb, HwTb));
}
std::shared_ptr<gtsam::PlanarProjectionFactor2>* PlanarProjectionFactor2(  //
    const gtsam::Key poseKey,                                              //
    const gtsam::Key landmarkKey,                                          //
    const gtsam::Point2* measured,                                         //
    const gtsam::Pose3* bTc,                                               //
    const gtsam::Cal3DS2* calib,                                           //
    const gtsam::SharedNoiseModel* model) {                                //
    return new std::shared_ptr<gtsam::PlanarProjectionFactor2>(            //
        new gtsam::PlanarProjectionFactor2(                                //
            poseKey, landmarkKey, *measured, *bTc, *calib, *model));
}
gtsam::Vector2* PlanarProjectionFactor2_evaluateError(  //
    gtsam::PlanarProjectionFactor2* p,                  //
    const gtsam::Pose2* wTb,                            //
    const gtsam::Point3* landmark,                      //
    gtsam::Matrix* HwTb,                                //
    gtsam::Matrix* Hlandmark) {                         //
    return new gtsam::Vector2(                          //
        p->evaluateError(*wTb, *landmark, HwTb, Hlandmark));
}
std::shared_ptr<gtsam::PlanarProjectionFactor3>* PlanarProjectionFactor3(  //
    const gtsam::Key poseKey,                                              //
    const gtsam::Key offsetKey,                                            //
    const gtsam::Key calibKey,                                             //
    const gtsam::Point3* landmark,                                         //
    const gtsam::Point2* measured,                                         //
    const gtsam::SharedNoiseModel* model) {                                //
    return new std::shared_ptr<gtsam::PlanarProjectionFactor3>(            //
        new gtsam::PlanarProjectionFactor3(                                //
            poseKey, offsetKey, calibKey, *landmark, *measured, *model));
}
gtsam::Vector* PlanarProjectionFactor3_evaluateError(  //
    gtsam::PlanarProjectionFactor3* p,                 //
    const gtsam::Pose2* wTb,                           //
    const gtsam::Pose3* bTc,                           //
    const gtsam::Cal3DS2* calib,                       //
    gtsam::Matrix* HwTb,                               //
    gtsam::Matrix* HbTc,                               //
    gtsam::Matrix* Hcalib) {                           //
    return new gtsam::Vector(                          //
        p->evaluateError(*wTb, *bTc, *calib, HwTb, HbTc, Hcalib));
}
std::shared_ptr<gtsam::PlanarProjectionFactor4>* PlanarProjectionFactor4(  //
    const gtsam::Key poseKey,                                              //
    const gtsam::Point3* landmark,                                         //
    const gtsam::Point2* measured,                                         //
    const gtsam::Pose3* bTc,                                               //
    const gtsam::SharedNoiseModel* model) {                                //
    return new std::shared_ptr<gtsam::PlanarProjectionFactor4>(            //
        new gtsam::PlanarProjectionFactor4(                                //
            poseKey, *landmark, *measured, *bTc, *model));
}
gtsam::Vector2* PlanarProjectionFactor4_evaluateError(  //
    gtsam::PlanarProjectionFactor4* p,                  //
    const gtsam::Pose2* wTb,                            //
    gtsam::Matrix* HwTb) {                              //
    return new gtsam::Vector2(p->evaluateError(*wTb, HwTb));
}
std::shared_ptr<gtsam::PlanarProjectionFactor5>* PlanarProjectionFactor5(  //
    const gtsam::Key poseKey_a,                                            //
    const gtsam::Key poseKey_b,                                            //
    double alpha,                                                          //
    const gtsam::Point3* landmark,                                         //
    const gtsam::Point2* measured,                                         //
    const gtsam::Pose3* bTc,                                               //
    const gtsam::SharedNoiseModel* model) {                                //
    return new std::shared_ptr<gtsam::PlanarProjectionFactor5>(            //
        new gtsam::PlanarProjectionFactor5(                                //
            poseKey_a, poseKey_b, alpha, *landmark, *measured, *bTc, *model));
}
gtsam::Vector2* PlanarProjectionFactor5_evaluateError(  //
    gtsam::PlanarProjectionFactor5* p,                  //
    const gtsam::Pose2* wTb_a,                          //
    const gtsam::Pose2* wTb_b,                          //
    gtsam::Matrix* HwTb_a,                              //
    gtsam::Matrix* HwTb_b) {                            //
    return new gtsam::Vector2(p->evaluateError(*wTb_a, *wTb_b, HwTb_a, HwTb_b));
}
}