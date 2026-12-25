package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.RobotConstants;

/**
 * 铲子："cz1" + "cz2"，两个舵机反向（cz2 = 1 - cz1）。
 * 收起 / 打开位置来自 RobotConstants，A 键在两者之间切换。
 */
public class ShovelSubsystem {
    private final Servo cz1, cz2;

    private double pos = RobotConstants.SHOVEL_CLOSED;
    private boolean open = false;

    public ShovelSubsystem(HardwareMap hw) {
        cz1 = hw.get(Servo.class, "cz1");
        cz2 = hw.get(Servo.class, "cz2");
    }

    /** START：铲子收起。 */
    public void startPosition() {
        open = false;
        pos = RobotConstants.SHOVEL_CLOSED;
        apply();
    }

    /** A 键：开/关切换。 */
    public void toggle() {
        setOpen(!open);
    }

    public void setOpen(boolean open) {
        this.open = open;
        pos = open ? RobotConstants.SHOVEL_OPEN : RobotConstants.SHOVEL_CLOSED;
        apply();
    }

    /** 直接写入主舵机位置，保留给自动或标定使用。 */
    public void setPosition(double position) {
        pos = clamp(position, 0.0, 1.0);
        open = pos > (RobotConstants.SHOVEL_CLOSED + RobotConstants.SHOVEL_OPEN) / 2.0;
        apply();
    }

    /** 绕过开/关和镜像计算，直接给 cz1、cz2 写舵机位置。 */
    public void setServoPositions(double cz1Position, double cz2Position) {
        pos = clamp(cz1Position, 0.0, 1.0);
        open = pos > (RobotConstants.SHOVEL_CLOSED + RobotConstants.SHOVEL_OPEN) / 2.0;
        cz1.setPosition(pos);
        cz2.setPosition(clamp(cz2Position, 0.0, 1.0));
    }

    private void apply() {
        cz1.setPosition(pos);
        cz2.setPosition(1.0 - pos);
    }

    public boolean isOpen() {
        return open;
    }

    public double getPos() {
        return pos;
    }

    public double getServo1Pos() {
        return cz1.getPosition();
    }

    public double getServo2Pos() {
        return cz2.getPosition();
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }
}
