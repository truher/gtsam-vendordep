#define _USE_MATH_DEFINES
#include <gtsam/base/Vector.h>
#include <gtsam/geometry/Cal3.h>

#include <cmath>

extern "C" {
gtsam::Cal3* Cal3(double fx, double fy, double s, double u0, double v0) {
    return new gtsam::Cal3(fx, fy, s, u0, v0);
}
void Cal3_delete(gtsam::Cal3* p) {
    delete p;
}
double Cal3_fx(const gtsam::Cal3* c) {
    return c->fx();
}
double Cal3_fy(const gtsam::Cal3* c) {
    return c->fy();
}
double Cal3_skew(const gtsam::Cal3* c) {
    return c->skew();
}
double Cal3_px(const gtsam::Cal3* c) {
    return c->px();
}
double Cal3_py(const gtsam::Cal3* c) {
    return c->py();
}
gtsam::Matrix3* Cal3_K(const gtsam::Cal3* c) {
    return new gtsam::Matrix3(c->K());
}
}