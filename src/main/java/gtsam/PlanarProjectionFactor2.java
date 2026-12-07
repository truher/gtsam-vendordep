package gtsam;

import static java.lang.foreign.ValueLayout.ADDRESS;
import static java.lang.foreign.ValueLayout.JAVA_LONG;

import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;
import java.lang.invoke.MethodHandle;

import org.team100.foreign.Lib;

public class PlanarProjectionFactor2 extends NonlinearFactor {
    private enum FF {
        PlanarProjectionFactor2(ADDRESS, JAVA_LONG, JAVA_LONG, ADDRESS, ADDRESS, ADDRESS, ADDRESS),
        PlanarProjectionFactor2_evaluateError(ADDRESS, ADDRESS, ADDRESS, ADDRESS, ADDRESS, ADDRESS);

        private final MethodHandle h;

        private FF(ValueLayout returnType, ValueLayout... parameterTypes) {
            h = Lib.ff(this, returnType, parameterTypes);
        }

        private Object invoke(Object... args) {
            return Lib.invoke(h, args);
        }
    }

    /** @param p pointer to the factor itself, not the shared_ptr. */
    private PlanarProjectionFactor2(MemorySegment p) {
        super(p);
    }

    public static shared_ptr<PlanarProjectionFactor2> newPlanarProjectionFactor2(
            Key poseKey,
            Key landmarkKey,
            Point2 measured,
            Pose3 bTc,
            Cal3DS2 calib,
            shared_ptr<? extends gtsam.noiseModel.Base> model) {
        return new shared_ptr<>((MemorySegment) FF.PlanarProjectionFactor2.invoke(
                poseKey.j, landmarkKey.j, measured.ptr, bTc.ptr, calib.ptr, model.ptr),
                PlanarProjectionFactor2::new);
    }

    public Vector2 evaluateError(Pose2 wTb, Point3 landmark, Matrix HwTb, Matrix Hlandmark) {
        return new Vector2((MemorySegment) FF.PlanarProjectionFactor2_evaluateError.invoke(
                ptr, wTb.ptr, landmark.ptr, HwTb.ptr, Hlandmark.ptr));
    }
}
