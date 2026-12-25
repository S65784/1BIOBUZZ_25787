package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.RobotConstants;

/**
 * 大球云台（bts1/bts2）+ 小球云台（sts）和自瞄计算。
 *
 * <p>0.5 位置朝车尾。自瞄时用 Pinpoint 的场地坐标和车头朝向计算目标相对云台的角度，
 * 再按两个云台各自的齿轮比/行程换算成舵机位置。
 *
 * <p>云台采用加速度限幅（二阶梯形速度曲线）：只限制加速度，不额外限制最大速度，
 * 避免舵机瞬间启动/停止造成跳齿、碎齿。
 *
 * <p>操作员 2 的微调：
 * <ul>
 *   <li>自瞄模式：微调值按低/高半场分别累计到小/大球云台；</li>
 *   <li>锁头模式：直接改变云台目标角度，用来手工摆头。</li>
 * </ul>
 */
public class GimbalSubsystem {
    private final Servo bts1, bts2, sts;

    private boolean aimMode = false;

    // 当前输出角度与角速度（平滑后）
    private double smallGimbalDeg = 0.0;
    private double bigGimbalDeg = 0.0;
    private double smallGimbalVel = 0.0;
    private double bigGimbalVel = 0.0;

    // 目标角度
    private double smallGimbalTarget = 0.0;
    private double bigGimbalTarget = 0.0;

    private double smallTrimLow = 0.0;
    private double bigTrimLow = 0.0;
    private double smallTrimHigh = 0.0;
    private double bigTrimHigh = 0.0;

    private boolean smallReachable = false;
    private boolean bigReachable = false;

    private double targetY = RobotConstants.AIM_TARGET_Y_LOW;
    private double targetRelativeDeg = 0.0;
    private double relativeToMountDeg = 0.0;

    private double smallPos = 0.5;
    private double bigPos = 0.5;

    public GimbalSubsystem(HardwareMap hw) {
        bts1 = hw.get(Servo.class, "bts1");
        bts2 = hw.get(Servo.class, "bts2");
        sts = hw.get(Servo.class, "sts");
    }

    /** START：两个云台回到 0.5（朝车尾）。舵机只在 start 之后才动作。 */
    public void startPosition() {
        smallGimbalDeg = 0.0;
        bigGimbalDeg = 0.0;
        smallGimbalVel = 0.0;
        bigGimbalVel = 0.0;
        smallGimbalTarget = 0.0;
        bigGimbalTarget = 0.0;
        smallReachable = false;
        bigReachable = false;
        applyPositions();
    }

    /**
     * 每个循环调用一次：只更新目标角度，当前角度按加速度限幅跟随。
     *
     * @param dt          本循环时间步长（秒）
     * @param robotX      Pinpoint X（英寸）
     * @param robotY      Pinpoint Y（英寸）
     * @param headingDeg  Pinpoint 车头朝向（度）
     * @param poseValid   定位是否有效
     */
    public void update(double dt, double robotX, double robotY, double headingDeg,
                       boolean poseValid) {
        if (poseValid) {
            targetY = (robotY < RobotConstants.AIM_SWITCH_Y)
                    ? RobotConstants.AIM_TARGET_Y_LOW
                    : RobotConstants.AIM_TARGET_Y_HIGH;
        }

        if (aimMode && poseValid) {
            double dx = RobotConstants.AIM_TARGET_X - robotX;
            double dy = targetY - robotY;
            double targetFieldDeg = Math.toDegrees(Math.atan2(dy, dx));

            targetRelativeDeg = wrap180(targetFieldDeg - headingDeg);
            relativeToMountDeg = wrap180(
                    targetRelativeDeg - RobotConstants.GIMBAL_MOUNT_OFFSET_DEG);

            boolean lowHalf = robotY < RobotConstants.AIM_SWITCH_Y;
            double smallTrim = lowHalf ? smallTrimLow : smallTrimHigh;
            double bigTrim = lowHalf ? bigTrimLow : bigTrimHigh;

            double desiredSmall = RobotConstants.AIM_ANGLE_SIGN * relativeToMountDeg + smallTrim;
            double desiredBig = RobotConstants.AIM_ANGLE_SIGN * relativeToMountDeg + bigTrim;

            smallReachable = Math.abs(desiredSmall) <= RobotConstants.SMALL_RANGE_DEG;
            bigReachable = Math.abs(desiredBig) <= RobotConstants.BIG_RANGE_DEG;

            // 只更新目标，实际角度在下面按加速度限幅跟随
            smallGimbalTarget = clamp(desiredSmall,
                    -RobotConstants.SMALL_RANGE_DEG, RobotConstants.SMALL_RANGE_DEG);
            bigGimbalTarget = clamp(desiredBig,
                    -RobotConstants.BIG_RANGE_DEG, RobotConstants.BIG_RANGE_DEG);
        } else {
            // 锁头 / 手动 / 无定位：目标由 gamepad2 微调或 triangle 归零维护
            smallReachable = false;
            bigReachable = false;
        }

        smallGimbalTarget = clamp(smallGimbalTarget,
                -RobotConstants.SMALL_RANGE_DEG, RobotConstants.SMALL_RANGE_DEG);
        bigGimbalTarget = clamp(bigGimbalTarget,
                -RobotConstants.BIG_RANGE_DEG, RobotConstants.BIG_RANGE_DEG);

        rampAndApply(dt);
    }

    /** 自动固定朝向：更新目标角度，由 AutoPath 每个 tick 调用 updateFixed() 平滑跟随。 */
    public void updateFixed(double dt) {
        rampAndApply(dt);
    }

    private void rampAndApply(double dt) {
        if (dt < 1e-4) dt = 1e-4;

        double[] smallRamp = slewRamp(
                smallGimbalDeg, smallGimbalVel, smallGimbalTarget,
                RobotConstants.GIMBAL_MAX_SPEED_DEG_PER_SEC,
                RobotConstants.GIMBAL_MAX_ACCEL_DEG_PER_SEC2, dt);
        smallGimbalDeg = smallRamp[0];
        smallGimbalVel = smallRamp[1];

        double[] bigRamp = slewRamp(
                bigGimbalDeg, bigGimbalVel, bigGimbalTarget,
                RobotConstants.GIMBAL_MAX_SPEED_DEG_PER_SEC,
                RobotConstants.GIMBAL_MAX_ACCEL_DEG_PER_SEC2, dt);
        bigGimbalDeg = bigRamp[0];
        bigGimbalVel = bigRamp[1];

        smallGimbalDeg = clamp(smallGimbalDeg,
                -RobotConstants.SMALL_RANGE_DEG, RobotConstants.SMALL_RANGE_DEG);
        bigGimbalDeg = clamp(bigGimbalDeg,
                -RobotConstants.BIG_RANGE_DEG, RobotConstants.BIG_RANGE_DEG);

        applyPositions();
    }

    /**
     * 操作员 2 的云台微调/手动摆头。
     *
     * @param deltaSmall 小球云台角度增量（度）
     * @param deltaBig   大球云台角度增量（度）
     * @param robotY     当前 Pinpoint Y，用于选择低/高半场的微调累计
     */
    public void adjustGimbal(double deltaSmall, double deltaBig, double robotY) {
        if (aimMode) {
            if (robotY < RobotConstants.AIM_SWITCH_Y) {
                smallTrimLow += deltaSmall;
                bigTrimLow += deltaBig;
            } else {
                smallTrimHigh += deltaSmall;
                bigTrimHigh += deltaBig;
            }
        } else {
            smallGimbalTarget = clamp(smallGimbalTarget + deltaSmall,
                    -RobotConstants.SMALL_RANGE_DEG, RobotConstants.SMALL_RANGE_DEG);
            bigGimbalTarget = clamp(bigGimbalTarget + deltaBig,
                    -RobotConstants.BIG_RANGE_DEG, RobotConstants.BIG_RANGE_DEG);
        }
    }

    /** guide：切换自瞄/手动，不改变当前云台目标。 */
    public void toggleAimMode() {
        aimMode = !aimMode;
    }

    /** 自动/调试用：直接设定自瞄开关。 */
    public void setAimMode(boolean aiming) {
        aimMode = aiming;
    }

    /** 三角：自瞄时锁头并把目标回 0.5；锁头时回到自瞄。 */
    public void toggleLock() {
        if (aimMode) {
            aimMode = false;
            smallGimbalTarget = 0.0;
            bigGimbalTarget = 0.0;
            smallReachable = false;
            bigReachable = false;
        } else {
            aimMode = true;
        }
    }

    /**
     * 自动用：让云台指向相对车头的固定方向（0 = 车头，90 = 左侧），不需要 Pinpoint。
     * 会退出自瞄，目标角度由 updateFixed() 平滑跟随。
     */
    public void setFixedFacingDeg(double facingDeg) {
        aimMode = false;
        double mountRelative = wrap180(
                facingDeg - RobotConstants.GIMBAL_MOUNT_OFFSET_DEG);
        double desired = RobotConstants.AIM_ANGLE_SIGN * mountRelative;

        targetRelativeDeg = wrap180(facingDeg);
        relativeToMountDeg = mountRelative;
        smallReachable = Math.abs(desired) <= RobotConstants.SMALL_RANGE_DEG;
        bigReachable = Math.abs(desired) <= RobotConstants.BIG_RANGE_DEG;

        smallGimbalTarget = clamp(desired,
                -RobotConstants.SMALL_RANGE_DEG, RobotConstants.SMALL_RANGE_DEG);
        bigGimbalTarget = clamp(desired,
                -RobotConstants.BIG_RANGE_DEG, RobotConstants.BIG_RANGE_DEG);
    }

    private void applyPositions() {
        smallPos = clamp(
                0.5 + RobotConstants.SMALL_GIMBAL_SIGN
                        * (smallGimbalDeg / RobotConstants.SMALL_GEAR_RATIO)
                        / RobotConstants.SERVO_TRAVEL_DEG,
                RobotConstants.SMALL_POS_MIN,
                RobotConstants.SMALL_POS_MAX);
        bigPos = clamp(
                0.5 + RobotConstants.BIG_GIMBAL_SIGN
                        * (bigGimbalDeg / RobotConstants.BIG_GEAR_RATIO)
                        / RobotConstants.SERVO_TRAVEL_DEG,
                RobotConstants.BIG_POS_MIN,
                RobotConstants.BIG_POS_MAX);

        sts.setPosition(smallPos);
        bts1.setPosition(bigPos);
        bts2.setPosition(bigPos);
    }

    public boolean isAiming() {
        return aimMode;
    }

    public double getSmallGimbalDeg() {
        return smallGimbalDeg;
    }

    public double getBigGimbalDeg() {
        return bigGimbalDeg;
    }

    public double getSmallGimbalTarget() {
        return smallGimbalTarget;
    }

    public double getBigGimbalTarget() {
        return bigGimbalTarget;
    }

    public double getSmallGimbalVel() {
        return smallGimbalVel;
    }

    public double getBigGimbalVel() {
        return bigGimbalVel;
    }

    public double getSmallPos() {
        return smallPos;
    }

    public double getBigPos() {
        return bigPos;
    }

    public double getSmallServoPos() {
        return sts.getPosition();
    }

    public double getBigServo1Pos() {
        return bts1.getPosition();
    }

    public double getBigServo2Pos() {
        return bts2.getPosition();
    }

    public boolean isSmallReachable() {
        return smallReachable;
    }

    public boolean isBigReachable() {
        return bigReachable;
    }

    public double getTargetX() {
        return RobotConstants.AIM_TARGET_X;
    }

    public double getTargetY() {
        return targetY;
    }

    public double getTargetRelativeDeg() {
        return targetRelativeDeg;
    }

    public double getRelativeToMountDeg() {
        return relativeToMountDeg;
    }

    public double getSmallTrimLow() {
        return smallTrimLow;
    }

    public double getBigTrimLow() {
        return bigTrimLow;
    }

    public double getSmallTrimHigh() {
        return smallTrimHigh;
    }

    public double getBigTrimHigh() {
        return bigTrimHigh;
    }

    public double getAimSwitchY() {
        return RobotConstants.AIM_SWITCH_Y;
    }

    private static double wrap180(double deg) {
        while (deg > 180.0) deg -= 360.0;
        while (deg < -180.0) deg += 360.0;
        return deg;
    }

    private static double clamp(double v, double lo, double hi) {
        return Math.max(lo, Math.min(hi, v));
    }

    /**
     * 二阶梯形速度曲线：
     *  - 加速度不超过 maxAccel；
     *  - 接近目标时按 sqrt(2 * a * err) 制动曲线自动减速；
     *  - 速度上限 maxSpeed（设很大就等同不限速）。
     * 返回 {新角度, 新角速度}。
     */
    private static double[] slewRamp(double current, double vel, double target,
                                     double maxSpeed, double maxAccel, double dt) {
        double err = target - current;
        double sign = Math.signum(err);
        double absErr = Math.abs(err);

        double brakeSpeed = Math.sqrt(2.0 * maxAccel * absErr);
        double desiredSpeed = Math.min(maxSpeed, brakeSpeed);
        double desiredV = sign * desiredSpeed;

        double dv = desiredV - vel;
        double maxDv = maxAccel * dt;
        if (dv > maxDv) dv = maxDv;
        if (dv < -maxDv) dv = -maxDv;
        double newVel = vel + dv;

        if (newVel > maxSpeed) newVel = maxSpeed;
        if (newVel < -maxSpeed) newVel = -maxSpeed;

        double newPos = current + newVel * dt;

        // 防过冲：越过目标则停在目标并把速度清零
        if ((err > 0 && newPos >= target) || (err < 0 && newPos <= target)) {
            newPos = target;
            newVel = 0.0;
        }

        return new double[]{newPos, newVel};
    }
}
