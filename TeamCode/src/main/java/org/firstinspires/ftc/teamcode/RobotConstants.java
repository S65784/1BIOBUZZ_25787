package org.firstinspires.ftc.teamcode;

/**
 * 新车的全部可调参数，集中放在这里，方便上车测试时只改这一个文件。
 *
 * <p>舵机位置、云台齿轮比/行程、Pinpoint 偏移、瞄点、大球 PID、小球速度等都在这里。
 * 子系统只负责执行，不再各自保留一份参数。
 */
public final class RobotConstants {
    private RobotConstants() {}

    /* ==================== 底盘 ==================== */
    public static final double STICK_DEADZONE = 0.05;

    // true = REVERSE, false = FORWARD. Shared by DriveSubsystem and pedro/Constants.
    public static final boolean LEFT_FRONT_REVERSED = true;
    public static final boolean LEFT_BACK_REVERSED = false;
    public static final boolean RIGHT_FRONT_REVERSED = true;
    public static final boolean RIGHT_BACK_REVERSED = false;

    /* ==================== 吸球 / Blocker ==================== */
    public static final double TRIGGER_DEADZONE = 0.01;
    /** 吸球（RT）功率。 */
    public static final double INTAKE_SUCK_POWER = 0.8;
    /** 手动/默认的供弹（进料）功率。 */
    public static final double INTAKE_FEED_POWER = 1.0;
    /** 自动程序使用的供弹功率。 */
    public static final double AUTO_INTAKE_FEED_POWER = 0.8;
    /** 反转（LT）时的基准功率。 */
    public static final double INTAKE_POWER = 1.0;

    public static final double BIG_BLOCKER_CLOSED = 0.78;
    public static final double BIG_BLOCKER_OPEN = 0.59;
    public static final double SMALL_BLOCKER_OPEN = 0.45;
    public static final double SMALL_BLOCKER_CLOSED = 0.64;

    /* ==================== 铲子 ==================== */
    public static final double SHOVEL_CLOSED = 0.3;
    public static final double SHOVEL_OPEN = 0.73;

    /* ==================== 云台 ==================== */
    public static final double SERVO_TRAVEL_DEG = 320.0;

    public static final double SMALL_GEAR_RATIO = 1.19;
    public static final double SMALL_RANGE_DEG = 100.0;
    public static final double SMALL_GIMBAL_SIGN = 1.0;

    public static final double BIG_GEAR_RATIO = 1.3;
    public static final double BIG_RANGE_DEG = 150.0;
    public static final double BIG_GIMBAL_SIGN = 1.0;

    public static final double SMALL_POS_MIN =
            0.5 - (SMALL_RANGE_DEG / SMALL_GEAR_RATIO) / SERVO_TRAVEL_DEG;
    public static final double SMALL_POS_MAX =
            0.5 + (SMALL_RANGE_DEG / SMALL_GEAR_RATIO) / SERVO_TRAVEL_DEG;

    public static final double BIG_POS_MIN =
            0.5 - (BIG_RANGE_DEG / BIG_GEAR_RATIO) / SERVO_TRAVEL_DEG;
    public static final double BIG_POS_MAX =
            0.5 + (BIG_RANGE_DEG / BIG_GEAR_RATIO) / SERVO_TRAVEL_DEG;

    /** 云台 0.5 位置朝车尾，所以舵机中位相对车头是 180 度。 */
    public static final double GIMBAL_MOUNT_OFFSET_DEG = 180.0;
    public static final double AIM_ANGLE_SIGN = -1.0;

    // 云台二阶梯形速度曲线：只限加速度，不额外限制最大速度。
    // 加速度越小越平滑、越护齿，但响应越慢。建议 500~1500。
    public static final double GIMBAL_MAX_ACCEL_DEG_PER_SEC2 = 800.0;
    public static final double GIMBAL_MAX_SPEED_DEG_PER_SEC = 1000.0;

    /* ==================== Pinpoint ==================== */
    public static final String PINPOINT_NAME = "odo";
    public static final double PINPOINT_X_OFFSET_MM = -84.0;
    public static final double PINPOINT_Y_OFFSET_MM = -160.875;

    // true = REVERSED, false = FORWARD. Shared by PinpointSubsystem and pedro/Constants.
    public static final boolean PINPOINT_X_ENCODER_REVERSED = true;
    public static final boolean PINPOINT_Y_ENCODER_REVERSED = true;

    public static final double START_X_IN = 72.0;
    public static final double START_Y_IN = 24.0;
    public static final double START_HEADING_DEG = 0.0;

    public static final double RESET_X_IN = 7.46;//modified
    public static final double RESET_Y_IN = 15.35/2;
    public static final double RESET_HEADING_DEG = 0;

    /* ==================== 自瞄 ==================== */
    public static final double AIM_TARGET_X = 60.0;
    public static final double AIM_TARGET_Y_LOW = 58.0;
    public static final double AIM_TARGET_Y_HIGH = 96.0;
    public static final double AIM_SWITCH_Y = 72.0;

    /* ==================== 编码器 / Shooter 公共参数 ==================== */
    public static final double TICKS_PER_REV = 28.0;

    /* ==================== 大球 Shooter（PID + 前馈） ==================== */
    public static final double BIG_RPM_INIT = 4600.0;
    public static final double BIG_MIN_RPM = 0.0;
    public static final double BIG_MAX_RPM = 6000.0;

    public static final double BIG_KP = 0.0020;
    public static final double BIG_KF = 0.00018;
    public static final double BIG_MIN_POWER = 0.0;
    public static final double BIG_MAX_POWER = 1.0;

    public static final double BIG_VELOCITY_SIGN = 1.0;
    public static final double BIG_RPM_FILTER_COEFF = 0.4;
    public static final double BIG_RPM_READY_TOLERANCE = 100.0;
    public static final double BIG_RPM_STEP = 50.0;

    /* ==================== 小球 Shooter（setVelocity） ==================== */
    public static final double SMALL_RPM_INIT = 4500.0;
    public static final double SMALL_MIN_RPM = 0.0;
    public static final double SMALL_MAX_RPM = 6000.0;
    public static final double SMALL_RPM_READY_TOLERANCE = 100.0;
    public static final double SMALL_RPM_STEP = 50.0;
}
