package gtsam;

import static java.lang.foreign.ValueLayout.ADDRESS;
import static java.lang.foreign.ValueLayout.JAVA_BOOLEAN;
import static java.lang.foreign.ValueLayout.JAVA_DOUBLE;

import java.lang.foreign.ValueLayout;
import java.lang.invoke.MethodHandle;

import org.team100.foreign.Lib;

public class FactorTesting {
    private enum FF {
        testFactorJacobians(JAVA_BOOLEAN, ADDRESS, ADDRESS, JAVA_DOUBLE, JAVA_DOUBLE);

        private final MethodHandle h;

        private FF(ValueLayout returnType, ValueLayout... parameterTypes) {
            h = Lib.ff(this, returnType, parameterTypes);
        }

        private Object invoke(Object... args) {
            return Lib.invoke(h, args);
        }
    }

    public static boolean testFactorJacobians(
            NoiseModelFactor factor,
            Values values,
            double delta,
            double tolerance) {
        return (boolean) FF.testFactorJacobians.invoke(
                factor.ptr, values.ptr, delta, tolerance);
    }
}
