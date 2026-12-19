package gtsam;

import static java.lang.foreign.ValueLayout.ADDRESS;
import static java.lang.foreign.ValueLayout.JAVA_LONG;

import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;
import java.lang.invoke.MethodHandle;

import org.team100.foreign.Lib;

public class AHRSPose3Factor extends NoiseModelFactor {

    private enum FF {
        AHRSPose3Factor(ADDRESS, JAVA_LONG, JAVA_LONG, JAVA_LONG, ADDRESS),
        AHRSPose3Factor_evaluateError(ADDRESS, ADDRESS, ADDRESS, ADDRESS, ADDRESS, ADDRESS, ADDRESS, ADDRESS);

        private final MethodHandle h;

        private FF(ValueLayout returnType, ValueLayout... parameterTypes) {
            h = Lib.ff(this, returnType, parameterTypes);
        }

        private Object invoke(Object... args) {
            return Lib.invoke(h, args);
        }
    }

    // only ever shared_ptr, never deleted
    private AHRSPose3Factor(MemorySegment p) {
        super(p);
    }

    public static shared_ptr<AHRSPose3Factor> newAHRSPose3Factor(
            Key pose_i,
            Key pose_j,
            Key bias,
            PreintegratedAhrsMeasurements pim) {
        return new shared_ptr<>(
                (MemorySegment) FF.AHRSPose3Factor.invoke(
                        pose_i.j, pose_j.j, bias.j, pim.ptr),
                AHRSPose3Factor::new);
    }

    public Vector3 evaluateError(Pose3 pose_i, Pose3 pose_j, Vector3 bias) {
        return new Vector3((MemorySegment) FF.AHRSPose3Factor_evaluateError.invoke(
                ptr, pose_i.ptr, pose_j.ptr, bias.ptr, MemorySegment.NULL, MemorySegment.NULL, MemorySegment.NULL));
    }

    public Vector3 evaluateError(Pose3 pose_i, Pose3 pose_j, Vector3 bias, Matrix H1, Matrix H2, Matrix H3) {
        return new Vector3((MemorySegment) FF.AHRSPose3Factor_evaluateError.invoke(
                ptr, pose_i.ptr, pose_j.ptr, bias.ptr, H1.ptr, H2.ptr, H3.ptr));
    }
}
