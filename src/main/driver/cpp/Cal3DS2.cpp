#define _USE_MATH_DEFINES
#include <gtsam/base/Vector.h>
#include <gtsam/geometry/Cal3DS2.h>

#include <cmath>

extern "C" {
gtsam::Cal3DS2* Cal3DS2(double fx, double fy,            //
                        double s, double u0, double v0,  //
                        double k1, double k2,            //
                        double p1, double p2,            //
                        double tol) {
    return new gtsam::Cal3DS2(fx, fy, s, u0, v0, k1, k2, p1, p2, tol);
}
std::shared_ptr<gtsam::Cal3DS2>* Cal3DS2_shared(double fx, double fy,  //
                                                double s,              //
                                                double u0, double v0,  //
                                                double k1, double k2,  //
                                                double p1, double p2,  //
                                                double tol) {
    return new std::shared_ptr<gtsam::Cal3DS2>(
        new gtsam::Cal3DS2(fx, fy, s, u0, v0, k1, k2, p1, p2, tol));
}
void Cal3DS2_delete(gtsam::Cal3DS2* p) {
    delete p;
}
gtsam::Vector9* Cal3DS2_localCoordinates(const gtsam::Cal3DS2* a,
                                         const gtsam::Cal3DS2* b) {
    return new gtsam::Vector9(a->localCoordinates(*b));
}
gtsam::Cal3DS2* Cal3DS2_retract(const gtsam::Cal3DS2* p,
                                const gtsam::Vector9* v) {
    return new gtsam::Cal3DS2(p->retract(*v));
}
gtsam::Point2* Cal3DS2_uncalibrate(const gtsam::Cal3DS2* c,
                                   const gtsam::Point2* p) {
    return new gtsam::Point2(c->uncalibrate(*p));
}
gtsam::Point2* Cal3DS2_uncalibrateH(const gtsam::Cal3DS2* c,  //
                                    const gtsam::Point2* p,   //
                                    gtsam::Matrix* H1,        //
                                    gtsam::Matrix* H2) {      //
    return new gtsam::Point2(c->uncalibrate(*p, *H1, *H2));
}
gtsam::Point2* Cal3DS2_calibrate(const gtsam::Cal3DS2* c,
                                 const gtsam::Point2* p) {
    return new gtsam::Point2(c->calibrate(*p));
}
gtsam::Point2* Cal3DS2_calibrateH(const gtsam::Cal3DS2* c,  //
                                  const gtsam::Point2* p,   //
                                  gtsam::Matrix* H1,        //
                                  gtsam::Matrix* H2) {      //
    return new gtsam::Point2(c->calibrate(*p, *H1, *H2));
}
gtsam::Matrix* Cal3DS2_D2d_calibration(const gtsam::Cal3DS2* k,
                                       const gtsam::Point2* p) {
    return new gtsam::Matrix(k->D2d_calibration(*p));
}
gtsam::Matrix* Cal3DS2_D2d_intrinsic(const gtsam::Cal3DS2* k,
                                     const gtsam::Point2* p) {
    return new gtsam::Matrix(k->D2d_intrinsic(*p));
}
double Cal3DS2_k1(const gtsam::Cal3DS2* c) {
    return c->k1();
}
double Cal3DS2_k2(const gtsam::Cal3DS2* c) {
    return c->k2();
}
double Cal3DS2_p1(const gtsam::Cal3DS2* c) {
    return c->p1();
}
double Cal3DS2_p2(const gtsam::Cal3DS2* c) {
    return c->p2();
}
gtsam::Vector4* Cal3DS2_k(const gtsam::Cal3DS2* k) {
    return new gtsam::Vector4(k->k());
}
}