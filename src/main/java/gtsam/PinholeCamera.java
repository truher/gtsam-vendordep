package gtsam;

import static java.lang.foreign.ValueLayout.ADDRESS;

import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;
import java.lang.invoke.MethodHandle;

import org.team100.foreign.ForeignObject;
import org.team100.foreign.Lib;

public class PinholeCamera<T> extends ForeignObject {

    private enum FF {
        PinholeCameraCal3DS2(ADDRESS, ADDRESS, ADDRESS),
        PinholeCameraCal3DS2_delete(null, ADDRESS),
        PinholeCameraCal3DS2_project(ADDRESS, ADDRESS, ADDRESS);

        private final MethodHandle h;

        private FF(ValueLayout returnType, ValueLayout... parameterTypes) {
            h = Lib.ff(this, returnType, parameterTypes);
        }

        private Object invoke(Object... args) {
            return Lib.invoke(h, args);
        }
    }

    /** Thrown if the landmark is behind the camera. */
    public static class CheiralityException extends RuntimeException {
    }

    private PinholeCamera(MemorySegment p, MethodHandle deleter) {
        super(p, deleter);
    }

    public static PinholeCamera<Cal3DS2> PinholeCameraCal3DS2(
            Pose3 pose, Cal3DS2 K) {
        return new PinholeCamera<>(
                (MemorySegment) FF.PinholeCameraCal3DS2.invoke(pose.ptr, K.ptr),
                FF.PinholeCameraCal3DS2_delete.h);
    }

    public Point2 project(Point3 pw) {
        MemorySegment p = (MemorySegment) FF.PinholeCameraCal3DS2_project.invoke(ptr, pw.ptr);
        if (p.equals(MemorySegment.NULL)) {
            throw new CheiralityException();
        }
        return new Point2(p);
    }

}