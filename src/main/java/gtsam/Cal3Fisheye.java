package gtsam;

import static java.lang.foreign.ValueLayout.ADDRESS;
import static java.lang.foreign.ValueLayout.JAVA_DOUBLE;

import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;
import java.lang.invoke.MethodHandle;

import org.team100.foreign.Lib;

/**
 * Camera calibration, using Kannala-Brandt model.
 */
public class Cal3Fisheye extends Cal3 {
    private enum FF {
        Cal3Fisheye(ADDRESS,
                JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE,
                JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE,
                JAVA_DOUBLE),
        Cal3Fisheye_shared(ADDRESS,
                JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE,
                JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE,
                JAVA_DOUBLE),
        Cal3Fisheye_delete(null, ADDRESS),
        Cal3Fisheye_k1(JAVA_DOUBLE, ADDRESS),
        Cal3Fisheye_k2(JAVA_DOUBLE, ADDRESS),
        Cal3Fisheye_k3(JAVA_DOUBLE, ADDRESS),
        Cal3Fisheye_k4(JAVA_DOUBLE, ADDRESS),
        Cal3Fisheye_k(ADDRESS, ADDRESS);

        private final MethodHandle h;

        private FF(ValueLayout returnType, ValueLayout... parameterTypes) {
            h = Lib.ff(this, returnType, parameterTypes);
        }

        private Object invoke(Object... args) {
            return Lib.invoke(h, args);
        }
    }

    /** Return a shared pointer to the calibration */
    public static shared_ptr<Cal3Fisheye> shared(//
            double fx, double fy, double s, double u0, double v0, //
            double k1, double k2, double k3, double k4) {
        return new shared_ptr<>((MemorySegment) FF.Cal3Fisheye_shared.invoke(
                fx, fy, s, u0, v0, k1, k2, k3, k4), Cal3Fisheye::new);
    }

    /** For shared (above) */
    private Cal3Fisheye(MemorySegment p) {
        this(p, null);
    }

    /** For owned (below) */
    private Cal3Fisheye(MemorySegment p, MethodHandle deleter) {
        super(p, deleter);
    }

    /** To wrap owned pointers returned from elsewhere. */
    public static Cal3Fisheye returned(MemorySegment p) {
        return new Cal3Fisheye(p, FF.Cal3Fisheye_delete.h);
    }

    public Cal3Fisheye(
            double fx, double fy, double s, double u0, double v0, //
            double k1, double k2, double k3, double k4) {
        this((MemorySegment) FF.Cal3Fisheye.invoke(fx, fy, s, u0, v0, k1, k2, k3, k4),
                FF.Cal3Fisheye_delete.h);
    }

    /** First distortion coefficient */
    public double k1() {
        return (double) FF.Cal3Fisheye_k1.invoke(ptr);
    }

    /** Second distortion coefficient */
    public double k2() {
        return (double) FF.Cal3Fisheye_k2.invoke(ptr);
    }

    /** First tangential distortion coefficient */
    public double k3() {
        return (double) FF.Cal3Fisheye_k3.invoke(ptr);
    }

    /** Second tangential distortion coefficient */
    public double k4() {
        return (double) FF.Cal3Fisheye_k4.invoke(ptr);
    }

    public Vector4 k() {
        return new Vector4((MemorySegment) FF.Cal3Fisheye_k.invoke(ptr));
    }
}
