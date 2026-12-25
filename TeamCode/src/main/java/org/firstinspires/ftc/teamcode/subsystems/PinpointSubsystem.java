package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.RobotConstants;

/**
 * Pinpoint 定位（名称 "odo"）。
 *
 * <p>手动程序启动时不再复位 Pinpoint、也不写入起点，直接沿用设备当前的位姿
 * （例如自动结束时留下的位置）。只配置偏移和编码器方向，Share/back 会把位置重置到
 * (59.37, 37.48, 90°)。
 */
public class PinpointSubsystem {
    private final GoBildaPinpointDriver pinpoint;   // 没找到时为 null
    private final boolean ready;

    private boolean poseValid = false;

    private double x = 0.0, y = 0.0, headingDeg = 0.0;
    private String status = "N/A";

    public PinpointSubsystem(HardwareMap hw) {
        GoBildaPinpointDriver p = null;
        try {
            p = hw.get(GoBildaPinpointDriver.class, RobotConstants.PINPOINT_NAME);
            p.setOffsets(
                    RobotConstants.PINPOINT_X_OFFSET_MM,
                    RobotConstants.PINPOINT_Y_OFFSET_MM,
                    DistanceUnit.MM);
            p.setEncoderDirections(
                    RobotConstants.PINPOINT_X_ENCODER_REVERSED
                            ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                            : GoBildaPinpointDriver.EncoderDirection.FORWARD,
                    RobotConstants.PINPOINT_Y_ENCODER_REVERSED
                            ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                            : GoBildaPinpointDriver.EncoderDirection.FORWARD);
            // 不调用 resetPosAndIMU()：手动程序继承设备当前位姿。
        } catch (Exception e) {
            p = null;
        }
        pinpoint = p;
        ready = p != null;
    }

    /** Pinpoint 硬件是否在 init 中找到。 */
    public boolean isReady() {
        return ready;
    }

    /** 每个循环调用一次：更新设备，READY 后直接读取当前位置。 */
    public void update() {
        if (!ready) {
            poseValid = false;
            return;
        }

        pinpoint.update();
        GoBildaPinpointDriver.DeviceStatus deviceStatus = pinpoint.getDeviceStatus();
        status = deviceStatus.toString();
        poseValid = deviceStatus == GoBildaPinpointDriver.DeviceStatus.READY;

        if (poseValid) {
            Pose2D pose = pinpoint.getPosition();
            x = pose.getX(DistanceUnit.INCH);
            y = pose.getY(DistanceUnit.INCH);
            headingDeg = pinpoint.getHeading(AngleUnit.DEGREES);
        }
    }


    public void resetHeading() {
        if (!poseValid) return;
        pinpoint.setHeading(0.0, AngleUnit.DEGREES);
        headingDeg = 0.0;
    }

    /** Share：在设备 READY 时把位置重置到手动程序约定的点。 */
    public boolean resetPose() {
        if (!ready
                || pinpoint.getDeviceStatus() != GoBildaPinpointDriver.DeviceStatus.READY) {
            return false;
        }
        pinpoint.setPosition(new Pose2D(
                DistanceUnit.INCH,
                RobotConstants.RESET_X_IN,
                RobotConstants.RESET_Y_IN,
                AngleUnit.DEGREES,
                RobotConstants.RESET_HEADING_DEG));
        x = RobotConstants.RESET_X_IN;
        y = RobotConstants.RESET_Y_IN;
        headingDeg = RobotConstants.RESET_HEADING_DEG;
        poseValid = true;
        return true;
    }

    /** 直接写入当前场地坐标（自动/调试用）。 */
    public void setPose(double xIn, double yIn, double headingDeg) {
        if (!ready) return;
        pinpoint.setPosition(new Pose2D(
                DistanceUnit.INCH, xIn, yIn, AngleUnit.DEGREES, headingDeg));
        x = xIn;
        y = yIn;
        this.headingDeg = headingDeg;
        poseValid = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
    }

    /** 定位数据是否有效（Pinpoint 硬件 READY）。 */
    public boolean isPoseValid() {
        return poseValid;
    }

    public double getX() {
        return x;
    }

    public double getY() {
        return y;
    }

    public double getHeadingDeg() {
        return headingDeg;
    }

    /** 设备状态文本，未 update 前或未找到时为 "N/A"。 */
    public String getStatus() {
        return status;
    }
}
