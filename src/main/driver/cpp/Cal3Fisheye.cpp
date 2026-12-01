#define _USE_MATH_DEFINES
#include <gtsam/base/Vector.h>
#include <gtsam/geometry/Cal3Fisheye.h>

#include <cmath>

extern "C" {

gtsam::Cal3Fisheye* Cal3Fisheye(                           //
    double fx, double fy, double s, double u0, double v0,  //
    double k1, double k2, double k3, double k4) {
    return new gtsam::Cal3Fisheye(fx, fy, s, u0, v0, k1, k2, k3, k4);
}
std::shared_ptr<gtsam::Cal3Fisheye>* Cal3Fisheye_shared(   //
    double fx, double fy, double s, double u0, double v0,  //
    double k1, double k2, double k3, double k4) {
    return new std::shared_ptr<gtsam::Cal3Fisheye>(
        new gtsam::Cal3Fisheye(fx, fy, s, u0, v0, k1, k2, k3, k4));
}
void Cal3Fisheye_delete(gtsam::Cal3Fisheye* p) {
    delete p;
}
double Cal3Fisheye_k1(const gtsam::Cal3Fisheye* c) {
    return c->k1();
}
double Cal3Fisheye_k2(const gtsam::Cal3Fisheye* c) {
    return c->k2();
}
double Cal3Fisheye_k3(const gtsam::Cal3Fisheye* c) {
    return c->k3();
}
double Cal3Fisheye_k4(const gtsam::Cal3Fisheye* c) {
    return c->k4();
}
gtsam::Vector4* Cal3Fisheye_k(const gtsam::Cal3Fisheye* k) {
    return new gtsam::Vector4(k->k());
}
}