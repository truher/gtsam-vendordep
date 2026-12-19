package gtsam;

import static java.lang.foreign.ValueLayout.ADDRESS;
import static java.lang.foreign.ValueLayout.JAVA_DOUBLE;

import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;
import java.lang.invoke.MethodHandle;

import org.team100.foreign.ForeignObject;
import org.team100.foreign.Lib;

public class PreintegratedRotation extends ForeignObject {
    private enum FF {
        PreintegratedRotation(ADDRESS, ADDRESS, JAVA_DOUBLE, ADDRESS, ADDRESS),
        PreintegratedRotation_delete(null, ADDRESS),
        PreintegratedRotation_deltaTij(JAVA_DOUBLE, ADDRESS),
        PreintegratedRotation_deltaRij(ADDRESS, ADDRESS),
        PreintegratedRotation_delRdelBiasOmega(ADDRESS, ADDRESS),
        PreintegratedRotation_biascorrectedDeltaRij(ADDRESS, ADDRESS, ADDRESS);

        private final MethodHandle h;

        private FF(ValueLayout returnType, ValueLayout... parameterTypes) {
            h = Lib.ff(this, returnType, parameterTypes);
        }

        private Object invoke(Object... args) {
            return Lib.invoke(h, args);
        }
    }

    /** For owned. */
    PreintegratedRotation(MemorySegment p) {
        super(p, FF.PreintegratedRotation_delete.h);
    }

    /** For subclass. */
    PreintegratedRotation(MemorySegment p, MethodHandle deleter) {
        super(p, deleter);
    }

    public PreintegratedRotation(
            shared_ptr<PreintegratedRotationParams> p,
            double deltaTij,
            Rot3 deltaRij,
            Matrix3 delRdelBiasOmega) {
        this((MemorySegment) FF.PreintegratedRotation.invoke(
                p.ptr, deltaTij, deltaRij.ptr, delRdelBiasOmega.ptr));
    }

    public double deltaTij() {
        return (double) FF.PreintegratedRotation_deltaTij.invoke(ptr);
    }

    public Rot3 deltaRij() {
        return new Rot3((MemorySegment) FF.PreintegratedRotation_deltaRij.invoke(ptr));
    }

    public Matrix3 delRdelBiasOmega() {
        return new Matrix3((MemorySegment) FF.PreintegratedRotation_delRdelBiasOmega.invoke(ptr));
    }

    public Rot3 biascorrectedDeltaRij(Vector3 biasOmegaInc) {
        return new Rot3((MemorySegment) FF.PreintegratedRotation_biascorrectedDeltaRij.invoke(ptr, biasOmegaInc.ptr));
    }
}
