#define _USE_MATH_DEFINES
#include <gtsam/base/types.h>
#include <gtsam/geometry/Point2.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Pose2.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam_unstable/slam/PoseToPointFactor.h>

#include <cmath>

extern "C" {
std::shared_ptr<gtsam::PoseToPointFactor<gtsam::Pose2, gtsam::Point2>>*
PoseToPointFactorPose2Point2(                //
    gtsam::Key poseKey,                      //
    gtsam::Key pointKey,                     //
    const gtsam::Point2* measured,           //
    const gtsam::SharedNoiseModel* model) {  //
    return new std::shared_ptr<
        gtsam::PoseToPointFactor<gtsam::Pose2, gtsam::Point2>>(
        new gtsam::PoseToPointFactor<gtsam::Pose2, gtsam::Point2>(
            poseKey, pointKey, *measured, *model));
}
gtsam::Vector2* PoseToPointFactorPose2Point2_evaluateError(
    gtsam::PoseToPointFactor<gtsam::Pose2, gtsam::Point2>* p,  //
    const gtsam::Pose2* wTb,                                   //
    const gtsam::Point2* wP,                                   //
    gtsam::Matrix* HwTb,                                       //
    gtsam::Matrix* HwP) {                                      //
    return new gtsam::Vector2(p->evaluateError(*wTb, *wP, *HwTb, *HwP));
}
std::shared_ptr<gtsam::PoseToPointFactor<gtsam::Pose3, gtsam::Point3>>*
PoseToPointFactorPose3Point3(                //
    gtsam::Key poseKey,                      //
    gtsam::Key pointKey,                     //
    const gtsam::Point3* measured,           //
    const gtsam::SharedNoiseModel* model) {  //
    return new std::shared_ptr<
        gtsam::PoseToPointFactor<gtsam::Pose3, gtsam::Point3>>(
        new gtsam::PoseToPointFactor<gtsam::Pose3, gtsam::Point3>(
            poseKey, pointKey, *measured, *model));
}
gtsam::Vector3* PoseToPointFactorPose3Point3_evaluateError(
    gtsam::PoseToPointFactor<gtsam::Pose3, gtsam::Point3>* p,  //
    const gtsam::Pose3* wTb,                                   //
    const gtsam::Point3* wP,                                   //
    gtsam::Matrix* HwTb,                                       //
    gtsam::Matrix* HwP) {                                      //
    return new gtsam::Vector3(p->evaluateError(*wTb, *wP, *HwTb, *HwP));
}
}