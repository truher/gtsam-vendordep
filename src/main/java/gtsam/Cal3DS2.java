package gtsam;

import static java.lang.foreign.ValueLayout.ADDRESS;
import static java.lang.foreign.ValueLayout.JAVA_DOUBLE;

import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;
import java.lang.invoke.MethodHandle;

import org.team100.foreign.Lib;

/**
 * Camera calibration, using Brown-Conrady model.
 */
public class Cal3DS2 extends Cal3 implements Manifold<Cal3DS2, Vector9> {
    private enum FF {
        Cal3DS2(ADDRESS,
                JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE,
                JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE,
                JAVA_DOUBLE, JAVA_DOUBLE),
        Cal3DS2_shared(ADDRESS,
                JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE,
                JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE,
                JAVA_DOUBLE, JAVA_DOUBLE),
        Cal3DS2_delete(null, ADDRESS),
        Cal3DS2_localCoordinates(ADDRESS, ADDRESS, ADDRESS),
        Cal3DS2_retract(ADDRESS, ADDRESS, ADDRESS),
        Cal3DS2_uncalibrate(ADDRESS, ADDRESS, ADDRESS),
        Cal3DS2_uncalibrateH(ADDRESS, ADDRESS, ADDRESS, ADDRESS, ADDRESS),
        Cal3DS2_calibrate(ADDRESS, ADDRESS, ADDRESS),
        Cal3DS2_calibrateH(ADDRESS, ADDRESS, ADDRESS, ADDRESS, ADDRESS),
        Cal3DS2_D2d_calibration(ADDRESS, ADDRESS, ADDRESS),
        Cal3DS2_D2d_intrinsic(ADDRESS, ADDRESS, ADDRESS),
        Cal3DS2_k1(JAVA_DOUBLE, ADDRESS),
        Cal3DS2_k2(JAVA_DOUBLE, ADDRESS),
        Cal3DS2_p1(JAVA_DOUBLE, ADDRESS),
        Cal3DS2_p2(JAVA_DOUBLE, ADDRESS),
        Cal3DS2_k(ADDRESS, ADDRESS);

        private final MethodHandle h;

        private FF(ValueLayout returnType, ValueLayout... parameterTypes) {
            h = Lib.ff(this, returnType, parameterTypes);
        }

        private Object invoke(Object... args) {
            return Lib.invoke(h, args);
        }
    }

    /** Return a shared pointer to the calibration */
    public static shared_ptr<Cal3DS2> shared(//
            double fx, double fy, //
            double s, double u0, double v0, //
            double k1, double k2, //
            double p1, double p2, //
            double tol) {
        return new shared_ptr<>((MemorySegment) FF.Cal3DS2_shared.invoke(
                fx, fy, s, u0, v0, k1, k2, p1, p2, tol), Cal3DS2::new);
    }

    @Override
    public Vector9 dxZero() {
        return new Vector9(0, 0, 0, 0, 0, 0, 0, 0, 0);
    }

    public static int Dim() {
        return 9;
    }

    /** For shared (above) */
    private Cal3DS2(MemorySegment p) {
        this(p, null);
    }

    /** For owned (below) */
    private Cal3DS2(MemorySegment p, MethodHandle deleter) {
        super(p, deleter);
    }

    /** To wrap owned pointers returned from elsewhere. */
    public static Cal3DS2 returned(MemorySegment p) {
        return new Cal3DS2(p, FF.Cal3DS2_delete.h);
    }

    public Cal3DS2(double fx, double fy, //
            double s, double u0, double v0, //
            double k1, double k2, //
            double p1, double p2, //
            double tol) {
        this((MemorySegment) FF.Cal3DS2.invoke(fx, fy, s, u0, v0, k1, k2, p1, p2, tol), FF.Cal3DS2_delete.h);
    }

    public Cal3DS2(double fx, double fy, //
            double s, double u0, double v0, //
            double k1, double k2, //
            double p1, double p2) {
        this((MemorySegment) FF.Cal3DS2.invoke(fx, fy, s, u0, v0, k1, k2, p1, p2, 1e-5), FF.Cal3DS2_delete.h);
    }

    public Cal3DS2(double fx, double fy, //
            double s, double u0, double v0, //
            double k1, double k2) {
        this(fx, fy, s, u0, v0, k1, k2, 0.0, 0.0, 1e-5);
    }

    @Override
    public Vector9 local(Cal3DS2 g) {
        return new Vector9(
                (MemorySegment) FF.Cal3DS2_localCoordinates.invoke(ptr, g.ptr));
    }

    @Override
    public Vector9 local(Cal3DS2 g, Matrix H1, Matrix H2) {
        throw new UnsupportedOperationException();
    }

    @Override
    public int dimension() {
        return Cal3DS2.Dim();
    }

    public int dim() {
        return Cal3DS2.Dim();
    }

    @Override
    public Cal3DS2 retract(Vector9 v) {
        return new Cal3DS2((MemorySegment) FF.Cal3DS2_retract.invoke(ptr, v.ptr), FF.Cal3DS2_delete.h);
    }

    @Override
    public Cal3DS2 retract(Vector9 v, Matrix H1, Matrix H2) {
        throw new UnsupportedOperationException();
    }

    public Point2 uncalibrate(Point2 p) {
        return new Point2((MemorySegment) FF.Cal3DS2_uncalibrate.invoke(ptr, p.ptr));
    }

    public Point2 uncalibrate(Point2 p, Matrix H1, Matrix H2) {
        return new Point2((MemorySegment) FF.Cal3DS2_uncalibrateH.invoke(ptr, p.ptr, H1.ptr, H2.ptr));
    }

    public Point2 calibrate(Point2 p) {
        return new Point2((MemorySegment) FF.Cal3DS2_calibrate.invoke(ptr, p.ptr));
    }

    public Point2 calibrate(Point2 p, Matrix H1, Matrix H2) {
        return new Point2((MemorySegment) FF.Cal3DS2_calibrateH.invoke(ptr, p.ptr, H1.ptr, H2.ptr));
    }

    public Matrix D2d_calibration(Point2 p) {
        return new Matrix((MemorySegment) FF.Cal3DS2_D2d_calibration.invoke(ptr, p.ptr));
    }

    public Matrix D2d_intrinsic(Point2 p) {
        return new Matrix((MemorySegment) FF.Cal3DS2_D2d_intrinsic.invoke(ptr, p.ptr));
    }

    /** First distortion coefficient */
    public double k1() {
        return (double) FF.Cal3DS2_k1.invoke(ptr);
    }

    /** Second distortion coefficient */
    public double k2() {
        return (double) FF.Cal3DS2_k2.invoke(ptr);
    }

    /** First tangential distortion coefficient */
    public double p1() {
        return (double) FF.Cal3DS2_p1.invoke(ptr);
    }

    /** Second tangential distortion coefficient */
    public double p2() {
        return (double) FF.Cal3DS2_p2.invoke(ptr);
    }

    public Vector4 k() {
        return new Vector4((MemorySegment) FF.Cal3DS2_k.invoke(ptr));
    }
}
