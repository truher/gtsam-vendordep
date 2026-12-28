package gtsam;

import static java.lang.foreign.ValueLayout.ADDRESS;

import java.lang.foreign.MemorySegment;
import java.lang.foreign.ValueLayout;
import java.lang.invoke.MethodHandle;

import org.team100.foreign.ForeignObject;
import org.team100.foreign.Lib;

public class PinholeCameraCal3Fisheye extends ForeignObject implements PinholeCamera<Cal3Fisheye> {
    private enum FF {

        PinholeCameraCal3Fisheye(ADDRESS, ADDRESS, ADDRESS),
        PinholeCameraCal3Fisheye_delete(null, ADDRESS),
        PinholeCameraCal3Fisheye_project(ADDRESS, ADDRESS, ADDRESS);

        private final MethodHandle h;

        private FF(ValueLayout returnType, ValueLayout... parameterTypes) {
            h = Lib.ff(this, returnType, parameterTypes);
        }

        private Object invoke(Object... args) {
            return Lib.invoke(h, args);
        }
    }

    private PinholeCameraCal3Fisheye(MemorySegment p, MethodHandle deleter) {
        super(p, deleter);
    }

    public static PinholeCameraCal3Fisheye newPinholeCameraCal3Fisheye(
            Pose3 pose, Cal3Fisheye K) {
        return new PinholeCameraCal3Fisheye(
                (MemorySegment) FF.PinholeCameraCal3Fisheye.invoke(pose.ptr, K.ptr),
                FF.PinholeCameraCal3Fisheye_delete.h);
    }

    @Override
    public Point2 project(Point3 pw) {
        MemorySegment p = (MemorySegment) FF.PinholeCameraCal3Fisheye_project.invoke(ptr, pw.ptr);
        if (p.equals(MemorySegment.NULL)) {
            throw new CheiralityException();
        }
        return new Point2(p);
    }
}
