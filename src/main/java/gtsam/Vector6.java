package gtsam;

import static java.lang.foreign.ValueLayout.ADDRESS;
import static java.lang.foreign.ValueLayout.JAVA_DOUBLE;
import static java.lang.foreign.ValueLayout.JAVA_INT;

import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;
import java.lang.invoke.MethodHandle;

import org.team100.foreign.ForeignObject;
import org.team100.foreign.Lib;

public class Vector6 extends ForeignObject
        implements Manifold<Vector6, Vector6>, VectorType<Vector6> {
    private enum FF {
        Vector6(ADDRESS),
        Vector6_delete(null, ADDRESS),
        Vector6_at(JAVA_DOUBLE, ADDRESS, JAVA_INT),
        Vector6_set(null, ADDRESS, JAVA_INT, JAVA_DOUBLE),
        Vector6_plus(ADDRESS, ADDRESS, ADDRESS),
        Vector6_minus(ADDRESS, ADDRESS, ADDRESS),
        Vector6_times(ADDRESS, ADDRESS, JAVA_DOUBLE);

        private final MethodHandle h;

        private FF(ValueLayout returnType, ValueLayout... parameterTypes) {
            h = Lib.ff(this, returnType, parameterTypes);
        }

        private Object invoke(Object... args) {
            return Lib.invoke(h, args);
        }
    }

    public Vector6(MemorySegment p) {
        super(p, FF.Vector6_delete.h);
    }

    /** Initializes to zero. */
    public Vector6() {
        this((MemorySegment) FF.Vector6.invoke());
    }

    public Vector6(//
            double v0, double v1, double v2, //
            double v3, double v4, double v5) {
        this();
        set(0, v0);
        set(1, v1);
        set(2, v2);
        set(3, v3);
        set(4, v4);
        set(5, v5);
    }

    public Vector6(Vector3 a, Vector3 b) {
        this(a.at(0), a.at(1), a.at(2), b.at(0), b.at(1), b.at(2));
    }

    public Vector6(Vector a) {
        this(a.at(0), a.at(1), a.at(2), a.at(3), a.at(4), a.at(5));
    }

    @Override
    public int dimension() {
        return 6;
    }

    @Override
    public double at(int i) {
        return (double) FF.Vector6_at.invoke(ptr, i);
    }

    @Override
    public void set(int i, double val) {
        FF.Vector6_set.invoke(ptr, i, val);
    }

    @Override
    public Vector6 plus(Vector6 other) {
        return new Vector6((MemorySegment) FF.Vector6_plus.invoke(ptr, other.ptr));
    }

    @Override
    public Vector6 minus(Vector6 other) {
        return new Vector6((MemorySegment) FF.Vector6_minus.invoke(ptr, other.ptr));
    }

    @Override
    public Vector6 times(double a) {
        return new Vector6((MemorySegment) FF.Vector6_times.invoke(ptr, a));
    }

    @Override
    public Vector6 dxZero() {
        return new Vector6(0, 0, 0, 0, 0, 0);
    }

    @Override
    public Vector6 local(Vector6 other) {
        return other.minus(this);
    }

    @Override
    public Vector6 retract(Vector6 v) {
        return plus(v);
    }

    @Override
    public Vector6 local(Vector6 g, Matrix H1, Matrix H2) {
        Vector6 result = local(g);
        H1.set(new double[][] {
                { -1, 0, 0, 0, 0, 0 },
                { 0, -1, 0, 0, 0, 0 },
                { 0, 0, -1, 0, 0, 0 },
                { 0, 0, 0, -1, 0, 0 },
                { 0, 0, 0, 0, -1, 0 },
                { 0, 0, 0, 0, 0, -1 } });
        H2.set(new double[][] {
                { 1, 0, 0, 0, 0, 0 },
                { 0, 1, 0, 0, 0, 0 },
                { 0, 0, 1, 0, 0, 0 },
                { 0, 0, 0, 1, 0, 0 },
                { 0, 0, 0, 0, 1, 0 },
                { 0, 0, 0, 0, 0, 1 } });
        return result;
    }

    @Override
    public Vector6 retract(Vector6 v, Matrix H1, Matrix H2) {
        Vector6 result = retract(v);
        H1.set(new double[][] {
                { 1, 0, 0, 0, 0, 0 },
                { 0, 1, 0, 0, 0, 0 },
                { 0, 0, 1, 0, 0, 0 },
                { 0, 0, 0, 1, 0, 0 },
                { 0, 0, 0, 0, 1, 0 },
                { 0, 0, 0, 0, 0, 1 } });
        H2.set(new double[][] {
                { 1, 0, 0, 0, 0, 0 },
                { 0, 1, 0, 0, 0, 0 },
                { 0, 0, 1, 0, 0, 0 },
                { 0, 0, 0, 1, 0, 0 },
                { 0, 0, 0, 0, 1, 0 },
                { 0, 0, 0, 0, 0, 1 } });
        return result;
    }

}
