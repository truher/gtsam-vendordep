package gtsam;

import static java.lang.foreign.ValueLayout.ADDRESS;
import static java.lang.foreign.ValueLayout.JAVA_BOOLEAN;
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
public class GenericProjectionFactor4 extends NonlinearFactor {
    private enum FF {
        GenericProjectionFactor4(
                ADDRESS, JAVA_LONG, ADDRESS, ADDRESS, ADDRESS, ADDRESS, JAVA_BOOLEAN),
        GenericProjectionFactor4_evaluateError(
                ADDRESS, ADDRESS, ADDRESS, ADDRESS);

        private final MethodHandle h;

        private FF(ValueLayout returnType, ValueLayout... parameterTypes) {
            h = Lib.ff(this, returnType, parameterTypes);
        }

        private Object invoke(Object... args) {
            return Lib.invoke(h, args);
        }
    }

    private GenericProjectionFactor4(MemorySegment p) {
        super(p);
    }

    /**
     * @param poseKey           Key of body Pose3 in world coordinates
     * @param landmark          World landmark
     * @param measured          Normalized camera pixels (f = 1, c = 0)
     * @param bTc               Body-to-camera offset
     * @param model             Two-dimensional uncertainty in measurement
     * @param verboseCheirality Print if CheiralityException
     */
    public static shared_ptr<GenericProjectionFactor4> newGenericProjectionFactor4(
            Key poseKey,
            Point3 landmark,
            Point2 measured,
            Pose3 bTc,
            shared_ptr<? extends gtsam.noiseModel.Base> model,
            boolean verboseCheirality) {
        if (model.get().dim() != 2)
            throw new IllegalArgumentException();
        return new shared_ptr<>(
                (MemorySegment) FF.GenericProjectionFactor4.invoke(
                        poseKey.j, landmark.ptr, measured.ptr, bTc.ptr, model.ptr, verboseCheirality),
                GenericProjectionFactor4::new);
    }

    /**
     * @param wTb  world to body pose3
     * @param HwTb Optional 2x6 Jacobian
     */
    public Vector2 evaluateError(Pose3 wTb, Matrix HwTb) {
        return new Vector2((MemorySegment) FF.GenericProjectionFactor4_evaluateError.invoke(
                ptr, wTb.ptr, HwTb.ptr));
    }
}
