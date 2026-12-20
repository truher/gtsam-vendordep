package gtsam;

import static java.lang.foreign.ValueLayout.ADDRESS;
import static java.lang.foreign.ValueLayout.JAVA_BOOLEAN;
import static java.lang.foreign.ValueLayout.JAVA_DOUBLE;
import static java.lang.foreign.ValueLayout.JAVA_LONG;

import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;
import java.lang.invoke.MethodHandle;

import org.team100.foreign.Lib;

/**
 * A projection factor using pixel measurements and fixed landmarks, fixed
 * camera offset, and variable pose. This uses CalibratedCamera, so there is no
 * calibration, and measurements need to be normalized.
 * 
 * This factor can be used to measure the body offset, using a tag in a known
 * position relative to the robot center.
 * 
 * This factor can also be used for 3d localization.
 */
public class GenericProjectionFactor5 extends NonlinearFactor {
    private enum FF {
        GenericProjectionFactor5(
                ADDRESS, JAVA_LONG, JAVA_LONG, JAVA_DOUBLE, ADDRESS, ADDRESS, ADDRESS, ADDRESS, JAVA_BOOLEAN),
        GenericProjectionFactor5_evaluateError(
                ADDRESS, ADDRESS, ADDRESS, ADDRESS, ADDRESS, ADDRESS);

        private final MethodHandle h;

        private FF(ValueLayout returnType, ValueLayout... parameterTypes) {
            h = Lib.ff(this, returnType, parameterTypes);
        }

        private Object invoke(Object... args) {
            return Lib.invoke(h, args);
        }
    }

    private GenericProjectionFactor5(MemorySegment p) {
        super(p);
    }

    /**
     * @param poseKey_a         Key of first body Pose3 in world coordinates
     * @param poseKey_b         Key of second body Pose3 in world coordinates
     * @param alpha             interpolation parameter
     * @param landmark          World landmark
     * @param measured          Normalized camera pixels (f = 1, c = 0)
     * @param bTc               Body-to-camera offset
     * @param model             Two-dimensional uncertainty in measurement
     * @param verboseCheirality Print if CheiralityException
     */
    public static shared_ptr<GenericProjectionFactor5> newGenericProjectionFactor5(
            Key poseKey_a,
            Key poseKey_b,
            double alpha,
            Point3 landmark,
            Point2 measured,
            Pose3 bTc,
            shared_ptr<? extends gtsam.noiseModel.Base> model,
            boolean verboseCheirality) {
        if (model.get().dim() != 2)
            throw new IllegalArgumentException();
        return new shared_ptr<>(
                (MemorySegment) FF.GenericProjectionFactor5.invoke(
                        poseKey_a.j, poseKey_b.j, alpha, landmark.ptr, measured.ptr, bTc.ptr, model.ptr,
                        verboseCheirality),
                GenericProjectionFactor5::new);
    }

    /**
     * @param wTb_a  first world to body pose3
     * @param wTb_b  second world to body pose3
     * @param HwTb_a Optional 2x6 Jacobian
     * @param HwTb_b Optional 2x6 Jacobian
     */
    public Vector2 evaluateError(Pose3 wTb_a, Pose3 wTb_b, Matrix HwTb_a, Matrix HwTb_b) {
        return new Vector2((MemorySegment) FF.GenericProjectionFactor5_evaluateError.invoke(
                ptr, wTb_a.ptr, wTb_b.ptr, HwTb_a.ptr, HwTb_b.ptr));
    }
}
