package gtsam;

import static java.lang.foreign.ValueLayout.ADDRESS;

import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;
import java.lang.invoke.MethodHandle;
import java.util.Optional;

import org.team100.foreign.ForeignObject;
import org.team100.foreign.Lib;

public class PreintegratedRotationParams extends ForeignObject {
    private enum FF {
        PreintegratedRotationParams(ADDRESS, ADDRESS, ADDRESS, ADDRESS),
        PreintegratedRotationParams_setGyroscopeCovariance(null, ADDRESS, ADDRESS),
        PreintegratedRotationParams_setOmegaCoriolis(null, ADDRESS, ADDRESS),
        PreintegratedRotationParams_setBodyPSensor(null, ADDRESS, ADDRESS),
        PreintegratedRotationParams_getGyroscopeCovariance(ADDRESS, ADDRESS),
        PreintegratedRotationParams_getOmegaCoriolis(ADDRESS, ADDRESS),
        PreintegratedRotationParams_getBodyPSensor(ADDRESS, ADDRESS);

        private final MethodHandle h;

        private FF(ValueLayout returnType, ValueLayout... parameterTypes) {
            h = Lib.ff(this, returnType, parameterTypes);
        }

        private Object invoke(Object... args) {
            return Lib.invoke(h, args);
        }
    }

    // only ever used as shared ptr, so don't delete p.
    PreintegratedRotationParams(MemorySegment p) {
        super(p, null);
    }

    /** For testing only, uses unit covariance (which is enormous). */
    public static shared_ptr<PreintegratedRotationParams> newPreintegratedRotationParams() {
        return newPreintegratedRotationParams(Matrix3.identity());
    }

    /** For testing only, has no body offset. */
    public static shared_ptr<PreintegratedRotationParams> newPreintegratedRotationParams(
            Matrix3 gyroscope_covariance) {
        return newPreintegratedRotationParams(gyroscope_covariance, Optional.empty(), Optional.empty());
    }

    public static shared_ptr<PreintegratedRotationParams> newPreintegratedRotationParams(
            Matrix3 gyroscope_covariance, //
            Optional<Vector3> omega_coriolis, //
            Optional<Pose3> body_P_sensor) {
        return new shared_ptr<>((MemorySegment) FF.PreintegratedRotationParams.invoke(
                gyroscope_covariance.ptr,
                omega_coriolis.map(ForeignObject::ptr).orElse(MemorySegment.NULL),
                body_P_sensor.map(ForeignObject::ptr).orElse(MemorySegment.NULL)),
                PreintegratedRotationParams::new);
    }

    public void setGyroscopeCovariance(Matrix3 cov) {
        FF.PreintegratedRotationParams_setGyroscopeCovariance.invoke(ptr, cov.ptr);
    }

    public void setOmegaCoriolis(Vector3 omega) {
        FF.PreintegratedRotationParams_setOmegaCoriolis.invoke(ptr, omega.ptr);
    }

    public void setBodyPSensor(Pose3 pose) {
        FF.PreintegratedRotationParams_setBodyPSensor.invoke(ptr, pose.ptr);
    }

    public Matrix3 getGyroscopeCovariance() {
        return new Matrix3((MemorySegment) FF.PreintegratedRotationParams_getGyroscopeCovariance.invoke(ptr));
    }

    public Optional<Vector3> getOmegaCoriolis() {
        MemorySegment p = (MemorySegment) FF.PreintegratedRotationParams_getOmegaCoriolis.invoke(ptr);
        if (p.equals(MemorySegment.NULL))
            return Optional.empty();
        return Optional.of(new Vector3(p));
    }

    public Optional<Pose3> getBodyPSensor() {
        MemorySegment p = (MemorySegment) FF.PreintegratedRotationParams_getBodyPSensor.invoke(ptr);
        if (p.equals(MemorySegment.NULL))
            return Optional.empty();
        return Optional.of(new Pose3(p));
    }

}
