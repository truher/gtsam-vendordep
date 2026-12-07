package gtsam;

import static java.lang.foreign.ValueLayout.ADDRESS;
import static java.lang.foreign.ValueLayout.JAVA_LONG;

import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;
import java.lang.invoke.MethodHandle;

import org.team100.foreign.Lib;

public class PoseToPointFactorPose3Point3 extends NoiseModelFactor {
    private enum FF {
        PoseToPointFactorPose3Point3(ADDRESS, JAVA_LONG, JAVA_LONG, ADDRESS, ADDRESS),
        PoseToPointFactorPose3Point3_evaluateError(ADDRESS, ADDRESS, ADDRESS, ADDRESS, ADDRESS, ADDRESS);

        private final MethodHandle h;

        private FF(ValueLayout returnType, ValueLayout... parameterTypes) {
            h = Lib.ff(this, returnType, parameterTypes);
        }

        private Object invoke(Object... args) {
            return Lib.invoke(h, args);
        }
    }

    PoseToPointFactorPose3Point3(MemorySegment p) {
        super(p);
    }

    public static shared_ptr<PoseToPointFactorPose3Point3> newPoseToPointFactorPose3Point3(
            Key poseKey,
            Key pointKey,
            Point3 measured,
            shared_ptr<? extends gtsam.noiseModel.Base> model) {
        MemorySegment sharedPtrPtr = (MemorySegment) FF.PoseToPointFactorPose3Point3.invoke(
                poseKey.j, pointKey.j, measured.ptr, model.ptr);
        return new shared_ptr<>(sharedPtrPtr, PoseToPointFactorPose3Point3::new);
    }

    public Vector3 evaluateError(Pose3 pose, Point3 point, Matrix Hpose, Matrix Hpoint) {
        return new Vector3(
                (MemorySegment) FF.PoseToPointFactorPose3Point3_evaluateError.invoke(
                        ptr, pose.ptr, point.ptr, Hpose.ptr, Hpoint.ptr));
    }
}
