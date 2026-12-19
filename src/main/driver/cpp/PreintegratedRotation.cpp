#define _USE_MATH_DEFINES
#include <gtsam/navigation/AHRSFactor.h>

#include <cmath>

extern "C" {
// omega_coriolis and body_P_sensor may be nullptr.
std::shared_ptr<gtsam::PreintegratedRotationParams>*                 //
PreintegratedRotationParams(                                         //
    const gtsam::Matrix3* gyroscope_covariance,                      //
    gtsam::Vector3* omega_coriolis,                                  //
    gtsam::Pose3* body_P_sensor) {                                   //
    return new std::shared_ptr<gtsam::PreintegratedRotationParams>(  //
        new gtsam::PreintegratedRotationParams(                      //
            *gyroscope_covariance,                                   //
            omega_coriolis ? std::make_optional(*omega_coriolis)
                           : std::nullopt,  //
            body_P_sensor ? std::make_optional(*body_P_sensor) : std::nullopt));
}
void PreintegratedRotationParams_setGyroscopeCovariance(
    gtsam::PreintegratedRotationParams* p, const gtsam::Matrix3* cov) {
    p->setGyroscopeCovariance(*cov);
}
void PreintegratedRotationParams_setOmegaCoriolis(
    gtsam::PreintegratedRotationParams* p, const gtsam::Vector3* omega) {
    p->setOmegaCoriolis(*omega);
}
void PreintegratedRotationParams_setBodyPSensor(
    gtsam::PreintegratedRotationParams* p, const gtsam::Pose3* pose) {
    p->setBodyPSensor(*pose);
}
gtsam::Matrix3* PreintegratedRotationParams_getGyroscopeCovariance(  //
    gtsam::PreintegratedRotationParams* p) {
    return new gtsam::Matrix3(p->getGyroscopeCovariance());
}
gtsam::Vector3* PreintegratedRotationParams_getOmegaCoriolis(  //
    gtsam::PreintegratedRotationParams* p) {
    std::optional<gtsam::Vector3> vec = p->getOmegaCoriolis();
    return vec ? new gtsam::Vector3(*vec) : nullptr;
}
gtsam::Pose3* PreintegratedRotationParams_getBodyPSensor(
    gtsam::PreintegratedRotationParams* p) {
    std::optional<gtsam::Pose3> pose = p->getBodyPSensor();
    return pose ? new gtsam::Pose3(*pose) : nullptr;
}
gtsam::PreintegratedRotation* PreintegratedRotation(               //
    const std::shared_ptr<gtsam::PreintegratedRotationParams>* p,  //
    double deltaTij,                                               //
    const gtsam::Rot3* deltaRij,                                   //
    const gtsam::Matrix3* delRdelBiasOmega) {                      //
    return new gtsam::PreintegratedRotation(                       //
        *p,                                                        //
        deltaTij,                                                  //
        *deltaRij,                                                 //
        *delRdelBiasOmega);                                        //
}
void PreintegratedRotation_delete(gtsam::PreintegratedRotation* p) {
    delete p;
}

const double PreintegratedRotation_deltaTij(gtsam::PreintegratedRotation* p) {
    return p->deltaTij();
}
const gtsam::Rot3* PreintegratedRotation_deltaRij(
    gtsam::PreintegratedRotation* p) {
    return new gtsam::Rot3(p->deltaRij());
}
const gtsam::Matrix3* PreintegratedRotation_delRdelBiasOmega(
    gtsam::PreintegratedRotation* p) {
    return new gtsam::Matrix3(p->delRdelBiasOmega());
}
const gtsam::Rot3* PreintegratedRotation_biascorrectedDeltaRij(  //
    gtsam::PreintegratedRotation* p,                             //
    const gtsam::Vector3* biasOmegaIncr) {                       //
    return new gtsam::Rot3(p->biascorrectedDeltaRij(*biasOmegaIncr));
}
}