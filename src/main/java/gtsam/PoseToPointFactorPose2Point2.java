package gtsam;

import static java.lang.foreign.ValueLayout.ADDRESS;
import static java.lang.foreign.ValueLayout.JAVA_DOUBLE;
import static java.lang.foreign.ValueLayout.JAVA_LONG;

import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;
import java.lang.invoke.MethodHandle;

import org.team100.foreign.Lib;

public class PoseToPointFactorPose2Point2 extends NoiseModelFactor {
    private enum FF {
        PoseToPointFactorPose2Point2(ADDRESS, JAVA_LONG, JAVA_LONG, ADDRESS, ADDRESS),
        PoseToPointFactorPose2Point2_evaluateError(ADDRESS, ADDRESS, ADDRESS, ADDRESS, ADDRESS, ADDRESS);

        private final MethodHandle h;

        private FF(ValueLayout returnType, ValueLayout... parameterTypes) {
            h = Lib.ff(this, returnType, parameterTypes);
        }

        private Object invoke(Object... args) {
            return Lib.invoke(h, args);
        }
    }

    PoseToPointFactorPose2Point2(MemorySegment p) {
        super(p);
    }

    public static shared_ptr<PoseToPointFactorPose2Point2> newPoseToPointFactorPose2Point2(
            Key poseKey,
            Key pointKey,
            Point2 measured,
            shared_ptr<? extends gtsam.noiseModel.Base> model) {
        MemorySegment sharedPtrPtr = (MemorySegment) FF.PoseToPointFactorPose2Point2.invoke(
                poseKey.j, pointKey.j, measured.ptr, model.ptr);
        return new shared_ptr<>(sharedPtrPtr, PoseToPointFactorPose2Point2::new);
    }

    public Vector2 evaluateError(Pose2 pose, Point2 point, Matrix Hpose, Matrix Hpoint) {
        return new Vector2(
                (MemorySegment) FF.PoseToPointFactorPose2Point2_evaluateError.invoke(
                        ptr, pose.ptr, point.ptr, Hpose.ptr, Hpoint.ptr));
    }
}
