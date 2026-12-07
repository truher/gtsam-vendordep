#define _USE_MATH_DEFINES
#include <gtsam/inference/Factor.h>

#include <cmath>

extern "C" {
const gtsam::KeyVector* Factor_keys(const gtsam::Factor* p) {
    return new gtsam::KeyVector(p->keys());
}
}