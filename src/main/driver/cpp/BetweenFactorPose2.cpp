#define _USE_MATH_DEFINES
#include <gtsam/base/types.h>
#include <gtsam/geometry/Pose2.h>
#include <gtsam/slam/BetweenFactor.h>

#include <cmath>

extern "C" {
/**
 * @param measured is copied (BetweenFactor.measured_ is not a reference type)
 */
std::shared_ptr<gtsam::BetweenFactor<gtsam::Pose2>>* BetweenFactorPose2(
    gtsam::Key key1,               //
    gtsam::Key key2,               //
    const gtsam::Pose2* measured,  //
    const gtsam::SharedNoiseModel* model) {
    return new std::shared_ptr<gtsam::BetweenFactor<gtsam::Pose2>>(  //
        new gtsam::BetweenFactor<gtsam::Pose2>(key1, key2, *measured, *model));
}
gtsam::Vector3* BetweenFactorPose2_evaluateError(  //
    const gtsam::BetweenFactor<gtsam::Pose2>* f,   //
    const gtsam::Pose2* R1,                        //
    const gtsam::Pose2* R2) {                      //
    return new gtsam::Vector3(f->evaluateError(*R1, *R2));
}
gtsam::Vector3* BetweenFactorPose2_evaluateErrorH(  //
    const gtsam::BetweenFactor<gtsam::Pose2>* f,    //
    const gtsam::Pose2* R1,                         //
    const gtsam::Pose2* R2,                         //
    gtsam::Matrix* H1,                              //
    gtsam::Matrix* H2) {                            //
    return new gtsam::Vector3(f->evaluateError(*R1, *R2, H1, H2));
}
}