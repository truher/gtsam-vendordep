package gtsam;

import static java.lang.foreign.ValueLayout.ADDRESS;
import static java.lang.foreign.ValueLayout.JAVA_DOUBLE;
import static java.lang.foreign.ValueLayout.JAVA_LONG;

import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;
import java.lang.invoke.MethodHandle;

import org.team100.foreign.Lib;

/**
 * ALERT!
 * 
 * PlanarProjectionFactor projects landmarks through a simulated camera, and as
 * the solver wanders around the solution space, the camera can sometimes be in
 * a position such that the landmarks are "behind" the camera. GTSAM, by
 * default, throws an exception if that happens, and we depend on it: without
 * that exception, we would have to duplicate the chirality checking logic.
 * So use the flag as shown here:
 * 
 * {@snippet :
 * cmake -S . -B build -DGTSAM_THROW_CHEIRALITY_EXCEPTION=ON
 * cmake --build build --target check
 * }
 */
public class PlanarProjectionFactor5 extends NonlinearFactor {
    private enum FF {
        PlanarProjectionFactor5(
                ADDRESS, JAVA_LONG, JAVA_LONG, JAVA_DOUBLE, ADDRESS, ADDRESS, ADDRESS, ADDRESS),
        PlanarProjectionFactor5_evaluateError(
                ADDRESS, ADDRESS, ADDRESS, ADDRESS, ADDRESS, ADDRESS);

        private final MethodHandle h;

        private FF(ValueLayout returnType, ValueLayout... parameterTypes) {
            h = Lib.ff(this, returnType, parameterTypes);
        }

        private Object invoke(Object... args) {
            return Lib.invoke(h, args);
        }
    }

    /** @param p pointer to the factor itself, not the shared_ptr. */
    private PlanarProjectionFactor5(MemorySegment p) {
        super(p);
    }

    public static shared_ptr<PlanarProjectionFactor5> newPlanarProjectionFactor5(
            Key poseKey_a,
            Key poseKey_b,
            double alpha,
            Point3 landmark,
            Point2 measured,
            Pose3 bTc,
            shared_ptr<? extends gtsam.noiseModel.Base> model) {
        return new shared_ptr<>(
                (MemorySegment) FF.PlanarProjectionFactor5.invoke(
                        poseKey_a.j, poseKey_b.j, alpha, landmark.ptr, measured.ptr, bTc.ptr, model.ptr),
                PlanarProjectionFactor5::new);
    }

    public Vector2 evaluateError(Pose2 pose_a, Pose2 pose_b, Matrix Ha, Matrix Hb) {
        return new Vector2(
                (MemorySegment) FF.PlanarProjectionFactor5_evaluateError.invoke(
                        ptr, pose_a.ptr, pose_b.ptr, Ha.ptr, Hb.ptr));
    }

}
