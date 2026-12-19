package gtsam;

import static java.lang.foreign.ValueLayout.ADDRESS;
import static java.lang.foreign.ValueLayout.JAVA_DOUBLE;

import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;
import java.lang.invoke.MethodHandle;

import org.team100.foreign.Lib;

public class PreintegratedAhrsMeasurements extends PreintegratedRotation {
    private enum FF {
        PreintegratedAhrsMeasurements1(ADDRESS, ADDRESS),
        PreintegratedAhrsMeasurements2(ADDRESS, ADDRESS, ADDRESS),
        PreintegratedAhrsMeasurements3(ADDRESS, ADDRESS, ADDRESS, JAVA_DOUBLE, ADDRESS, ADDRESS, ADDRESS),
        PreintegratedAhrsMeasurements_delete(null, ADDRESS),
        PreintegratedAhrsMeasurements_integrateMeasurement(null, ADDRESS, ADDRESS, JAVA_DOUBLE),
        PreintegratedAhrsMeasurements_p(ADDRESS, ADDRESS),
        PreintegratedAhrsMeasurements_biasHat(ADDRESS, ADDRESS),
        PreintegratedAhrsMeasurements_preintMeasCov(ADDRESS, ADDRESS),
        PreintegratedAhrsMeasurements_predict(ADDRESS, ADDRESS, ADDRESS, ADDRESS, ADDRESS, ADDRESS);

        private final MethodHandle h;

        private FF(ValueLayout returnType, ValueLayout... parameterTypes) {
            h = Lib.ff(this, returnType, parameterTypes);
        }

        private Object invoke(Object... args) {
            return Lib.invoke(h, args);
        }
    }

    PreintegratedAhrsMeasurements(MemorySegment p) {
        super(p, FF.PreintegratedAhrsMeasurements_delete.h);
    }

    public PreintegratedAhrsMeasurements(
            shared_ptr<PreintegratedRotationParams> p) {
        this((MemorySegment) FF.PreintegratedAhrsMeasurements1.invoke(
                p.ptr));
    }

    public PreintegratedAhrsMeasurements(
            shared_ptr<PreintegratedRotationParams> p,
            Vector3 biasHat) {
        this((MemorySegment) FF.PreintegratedAhrsMeasurements2.invoke(
                p.ptr, biasHat.ptr));
    }

    public PreintegratedAhrsMeasurements(
            shared_ptr<PreintegratedRotationParams> p,
            Vector3 biasHat,
            double deltaTij,
            Rot3 deltaRij,
            Matrix3 delRdelBiasOmega,
            Matrix3 preint_meas_cov) {
        this((MemorySegment) FF.PreintegratedAhrsMeasurements3.invoke(
                p.ptr, biasHat.ptr, deltaTij, deltaRij.ptr, delRdelBiasOmega.ptr, preint_meas_cov.ptr));
    }

    public void integrateMeasurement(Vector3 measuredOmega, double deltaT) {
        FF.PreintegratedAhrsMeasurements_integrateMeasurement.invoke(ptr, measuredOmega.ptr, deltaT);
    }

    public PreintegratedRotationParams p() {
        return new PreintegratedRotationParams((MemorySegment) FF.PreintegratedAhrsMeasurements_p.invoke(ptr));
    }

    public Vector3 biasHat() {
        return new Vector3((MemorySegment) FF.PreintegratedAhrsMeasurements_biasHat.invoke(ptr));
    }

    public Matrix3 preintMeasCov() {
        return new Matrix3((MemorySegment) FF.PreintegratedAhrsMeasurements_preintMeasCov.invoke(ptr));
    }

    public Rot3 predict(Rot3 Ri, Vector3 bias) {
        return new Rot3(
                (MemorySegment) FF.PreintegratedAhrsMeasurements_predict.invoke(
                        ptr, Ri.ptr, bias.ptr, MemorySegment.NULL, MemorySegment.NULL));
    }

    public Rot3 predict(Rot3 Ri, Vector3 bias, Matrix H1, Matrix H2) {
        return new Rot3(
                (MemorySegment) FF.PreintegratedAhrsMeasurements_predict.invoke(
                        ptr, Ri.ptr, bias.ptr, H1.ptr, H2.ptr));
    }

}
