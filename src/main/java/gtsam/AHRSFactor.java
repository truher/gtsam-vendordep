package gtsam;

import static java.lang.foreign.ValueLayout.ADDRESS;
import static java.lang.foreign.ValueLayout.JAVA_LONG;


import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;
import java.lang.invoke.MethodHandle;

import org.team100.foreign.Lib;

public class AHRSFactor extends NoiseModelFactor {

    private enum FF {
        AHRSFactor(ADDRESS, JAVA_LONG, JAVA_LONG, JAVA_LONG, ADDRESS),
        AHRSFactor_evaluateError(ADDRESS, ADDRESS, ADDRESS, ADDRESS, ADDRESS, ADDRESS, ADDRESS, ADDRESS);

        private final MethodHandle h;

        private FF(ValueLayout returnType, ValueLayout... parameterTypes) {
            h = Lib.ff(this, returnType, parameterTypes);
        }

        private Object invoke(Object... args) {
            return Lib.invoke(h, args);
        }
    }

    // only ever shared_ptr, never deleted
    private AHRSFactor(MemorySegment p) {
        super(p);
    }

    public static shared_ptr<AHRSFactor> newAHRSFactor(
            Key rot_i,
            Key rot_j,
            Key bias,
            PreintegratedAhrsMeasurements pim) {
        return new shared_ptr<>(
                (MemorySegment) FF.AHRSFactor.invoke(
                        rot_i.j, rot_j.j, bias.j, pim.ptr),
                AHRSFactor::new);
    }

    public Vector3 evaluateError(Rot3 rot_i, Rot3 rot_j, Vector3 bias) {
        return new Vector3((MemorySegment) FF.AHRSFactor_evaluateError.invoke(
                ptr, rot_i.ptr, rot_j.ptr, bias.ptr, MemorySegment.NULL, MemorySegment.NULL, MemorySegment.NULL));
    }

    public Vector3 evaluateError(Rot3 rot_i, Rot3 rot_j, Vector3 bias, Matrix H1, Matrix H2, Matrix H3) {
        return new Vector3((MemorySegment) FF.AHRSFactor_evaluateError.invoke(
                ptr, rot_i.ptr, rot_j.ptr, bias.ptr, H1.ptr, H2.ptr, H3.ptr));
    }
}
