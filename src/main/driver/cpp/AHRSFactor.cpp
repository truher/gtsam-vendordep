#define _USE_MATH_DEFINES
#include <gtsam/base/types.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/Rot3.h>
#include <gtsam/navigation/AHRSFactor.h>

#include <cmath>

extern "C" {

gtsam::PreintegratedAhrsMeasurements* PreintegratedAhrsMeasurements1(  //
    const std::shared_ptr<gtsam::PreintegratedRotationParams>* p) {
    return new gtsam::PreintegratedAhrsMeasurements(*p);
}

gtsam::PreintegratedAhrsMeasurements* PreintegratedAhrsMeasurements2(  //
    const std::shared_ptr<gtsam::PreintegratedRotationParams>* p,      //
    const gtsam::Vector3* biasHat) {
    return new gtsam::PreintegratedAhrsMeasurements(*p, *biasHat);
}

gtsam::PreintegratedAhrsMeasurements* PreintegratedAhrsMeasurements3(  //
    const std::shared_ptr<gtsam::PreintegratedRotationParams>* p,      //
    const gtsam::Vector3* biasHat,                                     //
    double deltaTij,                                                   //
    gtsam::Rot3* deltaRij,                                             //
    gtsam::Matrix3* delRdelBiasOmega,                                  //
    gtsam::Matrix3* preint_meas_cov) {                                 //
    return new gtsam::PreintegratedAhrsMeasurements(
        *p, *biasHat, deltaTij, *deltaRij, *delRdelBiasOmega, *preint_meas_cov);
}

void PreintegratedAhrsMeasurements_delete(
    gtsam::PreintegratedAhrsMeasurements* p) {
    delete p;
}

void PreintegratedAhrsMeasurements_integrateMeasurement(  //
    gtsam::PreintegratedAhrsMeasurements* p,              //
    const gtsam::Vector3& measuredOmega,                  //
    double deltaT) {
    p->integrateMeasurement(measuredOmega, deltaT);
}

gtsam::PreintegratedRotationParams* PreintegratedAhrsMeasurements_p(
    const gtsam::PreintegratedAhrsMeasurements* p) {
    return new gtsam::PreintegratedRotationParams(p->p());
}

const gtsam::Vector3* PreintegratedAhrsMeasurements_biasHat(
    const gtsam::PreintegratedAhrsMeasurements* p) {
    return new gtsam::Vector3(p->biasHat());
}
const gtsam::Matrix3* PreintegratedAhrsMeasurements_preintMeasCov(
    const gtsam::PreintegratedAhrsMeasurements* p) {
    return new gtsam::Matrix3(p->preintMeasCov());
}

gtsam::Rot3* PreintegratedAhrsMeasurements_predict(  //
    const gtsam::PreintegratedAhrsMeasurements* p,   //
    const gtsam::Rot3* Ri,                                  //
    const gtsam::Vector3* bias,                             //
    gtsam::Matrix* H1,                               //
    gtsam::Matrix* H2) {                             //
    return new gtsam::Rot3(p->predict(*Ri, *bias, H1, H2));
}

std::shared_ptr<gtsam::AHRSFactor>* AHRSFactor(  //
    gtsam::Key rot_i,                            //
    gtsam::Key rot_j,                            //
    gtsam::Key bias,                             //
    const gtsam::PreintegratedAhrsMeasurements* pim) {
    return new std::shared_ptr<gtsam::AHRSFactor>(
        new gtsam::AHRSFactor(rot_i, rot_j, bias, *pim));
}

gtsam::Vector3* AHRSFactor_evaluateError(  //
    gtsam::AHRSFactor* p,                  //
    const gtsam::Rot3* Ri,                 //
    const gtsam::Rot3* Rj,                 //
    const gtsam::Vector3* bias,            //
    gtsam::Matrix* H1,                     //
    gtsam::Matrix* H2,                     //
    gtsam::Matrix* H3) {                   //
    return new gtsam::Vector3(             //
        p->evaluateError(*Ri, *Rj, *bias, H1, H2, H3));
}

std::shared_ptr<gtsam::AHRSPose3Factor>* AHRSPose3Factor(  //
    gtsam::Key pose_i,                                     //
    gtsam::Key pose_j,                                     //
    gtsam::Key bias,                                       //
    const gtsam::PreintegratedAhrsMeasurements* pim) {
    return new std::shared_ptr<gtsam::AHRSPose3Factor>(
        new gtsam::AHRSPose3Factor(pose_i, pose_j, bias, *pim));
}

gtsam::Vector3* AHRSPose3Factor_evaluateError(  //
    gtsam::AHRSPose3Factor* p,                  //
    const gtsam::Pose3* pose_i,                 //
    const gtsam::Pose3* pose_j,                 //
    const gtsam::Vector3* bias,                 //
    gtsam::Matrix* H1,                          //
    gtsam::Matrix* H2,                          //
    gtsam::Matrix* H3) {                        //
    return new gtsam::Vector3(                  //
        p->evaluateError(*pose_i, *pose_j, *bias, *H1, *H2, *H3));
}
}