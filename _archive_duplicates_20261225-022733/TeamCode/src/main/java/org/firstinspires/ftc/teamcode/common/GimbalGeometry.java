package org.firstinspires.ftc.teamcode.common;

import static org.firstinspires.ftc.teamcode.RobotConstants.AIM_ANGLE_SIGN;
import static org.firstinspires.ftc.teamcode.RobotConstants.GIMBAL_MOUNT_OFFSET_DEG;

/** 转轴到目标的水平向量。先将场地坐标差（英寸）转换到车体坐标（毫米），再减去转轴偏移。 */
public final class GimbalGeometry {
    private static final double MM_PER_INCH = 25.4;
    private final double forwardMm, leftMm;

    public GimbalGeometry(double dxIn, double dyIn, double headingDeg,
                          double axisForwardMm, double axisRightMm) {
        double h = Math.toRadians(headingDeg);
        double cos = Math.cos(h), sin = Math.sin(h);
        forwardMm = (dxIn * cos + dyIn * sin) * MM_PER_INCH - axisForwardMm;
        // 车左为正，向右安装的转轴在负半轴。
        leftMm = (dyIn * cos - dxIn * sin) * MM_PER_INCH + axisRightMm;
    }

    public double distanceIn() {
        return Math.hypot(forwardMm, leftMm) / MM_PER_INCH;
    }

    /** 未加微调、未限幅的云台逻辑角。 */
    public double aimDeg() {
        return logicalDeg(Math.toDegrees(Math.atan2(leftMm, forwardMm)));
    }

    public static double logicalDeg(double relativeToNoseDeg) {
        return AIM_ANGLE_SIGN * wrap180(relativeToNoseDeg - GIMBAL_MOUNT_OFFSET_DEG);
    }

    public static double wrap180(double deg) {
        deg %= 360.0;
        if (deg > 180.0) return deg - 360.0;
        if (deg < -180.0) return deg + 360.0;
        return deg;
    }
}
