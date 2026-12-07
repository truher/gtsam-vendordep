package gtsam;

import static java.lang.foreign.ValueLayout.ADDRESS;
import static java.lang.foreign.ValueLayout.JAVA_DOUBLE;

import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;
import java.lang.invoke.MethodHandle;

import org.team100.foreign.ForeignObject;
import org.team100.foreign.Lib;

public class Cal3 extends ForeignObject {
    private enum FF {
        Cal3(ADDRESS, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE, JAVA_DOUBLE),
        Cal3_delete(null, ADDRESS),
        Cal3_fx(JAVA_DOUBLE, ADDRESS),
        Cal3_fy(JAVA_DOUBLE, ADDRESS),
        Cal3_skew(JAVA_DOUBLE, ADDRESS),
        Cal3_px(JAVA_DOUBLE, ADDRESS),
        Cal3_py(JAVA_DOUBLE, ADDRESS),
        Cal3_K(ADDRESS, ADDRESS);

        private final MethodHandle h;

        private FF(ValueLayout returnType, ValueLayout... parameterTypes) {
            h = Lib.ff(this, returnType, parameterTypes);
        }

        private Object invoke(Object... args) {
            return Lib.invoke(h, args);
        }
    }

    Cal3(MemorySegment p, MethodHandle deleter) {
        super(p, deleter);
    }

    /** For owned instances, handles deletion, subclass should not call this. */
    public Cal3(double fx, double fy, double s, double u0, double v0) {
        this((MemorySegment) FF.Cal3.invoke(fx, fy, s, u0, v0), FF.Cal3_delete.h);
    }

    /** focal length x */
    public double fx() {
        return (double) FF.Cal3_fx.invoke(ptr);
    }

    /** focal length y */
    public double fy() {
        return (double) FF.Cal3_fy.invoke(ptr);
    }

    /** skew */
    public double skew() {
        return (double) FF.Cal3_skew.invoke(ptr);
    }

    /** image center in x */
    public double px() {
        return (double) FF.Cal3_px.invoke(ptr);
    }

    /** image center in y */
    public double py() {
        return (double) FF.Cal3_py.invoke(ptr);
    }

    /** calibration matrix K */
    public Matrix3 K() {
        return new Matrix3((MemorySegment) FF.Cal3_K.invoke(ptr));
    }

}
