package gtsam;

import static java.lang.foreign.ValueLayout.ADDRESS;
import static java.lang.foreign.ValueLayout.JAVA_DOUBLE;
import static java.lang.foreign.ValueLayout.JAVA_LONG;

import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;
import java.lang.invoke.MethodHandle;

import org.team100.foreign.Lib;

public class BearingRangeFactorPose3Point3 extends NoiseModelFactor {
    private enum FF {
        BearingRangeFactorPose3Point3(ADDRESS, JAVA_LONG, JAVA_LONG, ADDRESS, JAVA_DOUBLE, ADDRESS);

        private final MethodHandle h;

        private FF(ValueLayout returnType, ValueLayout... parameterTypes) {
            h = Lib.ff(this, returnType, parameterTypes);
        }

        private Object invoke(Object... args) {
            return Lib.invoke(h, args);
        }
    }

    BearingRangeFactorPose3Point3(MemorySegment p) {
        super(p);
    }

    /**
     * The GTSAM unit of bearing is Unit3, a unit vector in three dimensions (i.e.
     * the surface of a sphere), so Unit3 is two-dimensional. Note that the meaning
     * of the noise dimensions depends on the tangent basis of the Unit3 measure:
     * it's common to just make them the same as each other. The noise vector should
     * be (bearing1, bearing2, range).
     */
    public static shared_ptr<BearingRangeFactorPose3Point3> newBearingRangeFactorPose3Point3(
            Key poseKey,
            Key pointKey,
            Unit3 bearing,
            double range,
            shared_ptr<? extends gtsam.noiseModel.Base> model) {
        MemorySegment sharedPtrPtr = (MemorySegment) FF.BearingRangeFactorPose3Point3.invoke(
                poseKey.j, pointKey.j, bearing.ptr, range, model.ptr);
        return new shared_ptr<>(sharedPtrPtr, BearingRangeFactorPose3Point3::new);
    }
}
