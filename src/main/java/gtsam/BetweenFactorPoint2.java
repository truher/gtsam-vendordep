package gtsam;

import static java.lang.foreign.ValueLayout.ADDRESS;
import static java.lang.foreign.ValueLayout.JAVA_LONG;

import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;
import java.lang.invoke.MethodHandle;

import org.team100.foreign.Lib;

public class BetweenFactorPoint2 extends NoiseModelFactor implements BetweenFactor<Point2, Vector2> {

    private enum FF {
        BetweenFactorPoint2(ADDRESS, JAVA_LONG, JAVA_LONG, ADDRESS, ADDRESS),
        BetweenFactorPoint2_evaluateError(ADDRESS, ADDRESS, ADDRESS, ADDRESS),
        BetweenFactorPoint2_evaluateErrorH(ADDRESS, ADDRESS, ADDRESS, ADDRESS, ADDRESS, ADDRESS);

        private final MethodHandle h;

        private FF(ValueLayout returnType, ValueLayout... parameterTypes) {
            h = Lib.ff(this, returnType, parameterTypes);
        }

        private Object invoke(Object... args) {
            return Lib.invoke(h, args);
        }
    }

    BetweenFactorPoint2(MemorySegment p) {
        super(p);
    }

    public static shared_ptr<BetweenFactorPoint2> newBetweenFactorPoint2(
            Key key1,
            Key key2,
            Point2 measured,
            shared_ptr<? extends gtsam.noiseModel.Base> model) {
        MemorySegment sharedPtrPtr = (MemorySegment) FF.BetweenFactorPoint2.invoke(
                key1.j, key2.j, measured.ptr, model.ptr);
        return new shared_ptr<>(sharedPtrPtr, BetweenFactorPoint2::new);
    }

    @Override
    public Vector2 evaluateError(Point2 R1, Point2 R2) {
        return new Vector2(
                (MemorySegment) FF.BetweenFactorPoint2_evaluateError.invoke(ptr, R1.ptr, R2.ptr));
    }

    @Override
    public Vector2 evaluateError(Point2 R1, Point2 R2, Matrix H1, Matrix H2) {
        return new Vector2(
                (MemorySegment) FF.BetweenFactorPoint2_evaluateErrorH.invoke(
                        ptr, R1.ptr, R2.ptr, H1.ptr, H2.ptr));
    }
}
