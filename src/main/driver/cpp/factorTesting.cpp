#define _USE_MATH_DEFINES
#include <gtsam/base/types.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/nonlinear/factorTesting.h>

#include <cmath>

extern "C" {
bool testFactorJacobians(                         //
    const gtsam::NoiseModelFactor* factor,        //
    const gtsam::Values* values,                  //
    double delta,                                 //
    double tolerance) {                           //
    return gtsam::internal::testFactorJacobians(  //
        "", *factor, *values, delta, tolerance);
}
}