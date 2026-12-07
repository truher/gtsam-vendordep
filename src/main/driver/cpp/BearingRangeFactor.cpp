#define _USE_MATH_DEFINES
#include <gtsam/base/types.h>
#include <gtsam/geometry/Point2.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Pose2.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/Unit3.h>
#include <gtsam/sam/BearingRangeFactor.h>

#include <cmath>

extern "C" {
std::shared_ptr<gtsam::BearingRangeFactor<gtsam::Pose2, gtsam::Point2>>*
BearingRangeFactorPose2Point2(               //
    gtsam::Key poseKey,                      //
    gtsam::Key pointKey,                     //
    const gtsam::Rot2* bearing,              //
    double range,                            //
    const gtsam::SharedNoiseModel* model) {  //
    return new std::shared_ptr<
        gtsam::BearingRangeFactor<gtsam::Pose2, gtsam::Point2>>(
        new gtsam::BearingRangeFactor<gtsam::Pose2, gtsam::Point2>(
            poseKey, pointKey, *bearing, range, *model));
}
std::shared_ptr<gtsam::BearingRangeFactor<gtsam::Pose3, gtsam::Point3>>*
BearingRangeFactorPose3Point3(               //
    gtsam::Key poseKey,                      //
    gtsam::Key pointKey,                     //
    const gtsam::Unit3* bearing,             //
    double range,                            //
    const gtsam::SharedNoiseModel* model) {  //
    return new std::shared_ptr<
        gtsam::BearingRangeFactor<gtsam::Pose3, gtsam::Point3>>(
        new gtsam::BearingRangeFactor<gtsam::Pose3, gtsam::Point3>(
            poseKey, pointKey, *bearing, range, *model));
}
}