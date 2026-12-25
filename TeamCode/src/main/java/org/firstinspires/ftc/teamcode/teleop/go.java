package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.RobotConstants;
import org.firstinspires.ftc.teamcode.common.Edge;

/**
 * 新车手动程序 "go"。
 *
 * <pre>
 * gamepad1:
 *   RT 吸球 / LT 反转 / RB 大球发射 / LB 小球发射
 *   A  铲子开/关
 *   B  Shooter 开/关（默认开）
 *   Y  锁头/回自瞄 切换
 *   guide 切换自瞄/手动
 *   back(Share) 重置 Pinpoint 到 (59.37, 37.48, 90°)
 *   START 重置底盘 Yaw
 *
 * gamepad2:
 *   云台微调：pinY < 72 用 ABXY，pinY >= 72 用方向键，每次 1°
 *   LB/RB：大球 RPM -50/+50
 *   LT/RT：小球 RPM -50/+50
 * </pre>
 */
@TeleOp(name = "go")
public class go extends OpMode {
    private Robot bot;
    private double lastTime = 0.0;

    private final Edge startEdge = new Edge();
    private final Edge backEdge = new Edge();
    private final Edge guideEdge = new Edge();
    private final Edge triangleEdge = new Edge();
    private final Edge aEdge = new Edge();
    private final Edge bEdge = new Edge();

    private final Edge g2AEdge = new Edge();
    private final Edge g2BEdge = new Edge();
    private final Edge g2XEdge = new Edge();
    private final Edge g2YEdge = new Edge();
    private final Edge g2LeftEdge = new Edge();
    private final Edge g2UpEdge = new Edge();
    private final Edge g2DownEdge = new Edge();
    private final Edge g2RightEdge = new Edge();
    private final Edge g2LbEdge = new Edge();
    private final Edge g2RbEdge = new Edge();
    private final Edge g2LtEdge = new Edge();
    private final Edge g2RtEdge = new Edge();

    @Override
    public void init() {
        bot = new Robot(hardwareMap);

        telemetry.addLine("初始化完成（舵机未动作）");
        telemetry.addLine("RT 吸球 / LT 反转 / RB 大球发射 / LB 小球发射");
        telemetry.addLine("A 铲子开/关，B Shooter 开/关");
        telemetry.addLine("Y 锁头/回自瞄");
        telemetry.addLine("guide 切换自瞄/手动");
        telemetry.addLine("back(Share) 重置 Pinpoint");
        telemetry.addLine("gamepad2 云台微调和 RPM 微调");
        telemetry.addLine(bot.pinpoint.isReady() ? "Pinpoint: 已启用" : "Pinpoint: 未找到");
        telemetry.update();
    }

    @Override
    public void start() {
        bot.start();
        bot.gimbal.setAimMode(true);   // 手动开始时默认进入自瞄
        lastTime = getRuntime();
    }

    @Override
    public void loop() {
        double now = getRuntime();
        double dt = now - lastTime;
        if (dt < 1e-4) dt = 1e-4;
        lastTime = now;

        // B 键在 Shooter 速度环更新前处理，切换立即生效
        if (bEdge.rose(gamepad1.b)) {
            bot.setShootersEnabled(!bot.areShootersEnabled());
        }

        // 0. Pinpoint + 两个 Shooter
        bot.updateSensorsAndShooters();

        // back(Share)：先重置 Pinpoint，下面读到的就是重置后的坐标
        if (backEdge.rose(gamepad1.back)) {
            bot.pinpoint.resetPose();
        }

        // 1. 遥测/控制共用的输入
        double rt = gamepad1.right_trigger;
        double lt = gamepad1.left_trigger;
        boolean sucking = rt > RobotConstants.TRIGGER_DEADZONE;
        boolean reversing = lt > RobotConstants.TRIGGER_DEADZONE;
        boolean bigFire = gamepad1.right_bumper;
        boolean smallFire = gamepad1.left_bumper;
        boolean firing = bigFire || smallFire;

        double pinX = bot.pinpoint.getX();
        double pinY = bot.pinpoint.getY();
        double pinHeadingDeg = bot.pinpoint.getHeadingDeg();
        boolean poseValid = bot.pinpoint.isPoseValid();
        boolean lowHalf = pinY < RobotConstants.AIM_SWITCH_Y;

        // 2. START：重置底盘无头方向
        if (startEdge.rose(gamepad1.start)) {
            bot.drive.resetYaw();
            bot.pinpoint.resetHeading();
        }

        // 3. 无头底盘
        bot.drive.driveFieldCentric(
                -gamepad1.left_stick_y,
                gamepad1.left_stick_x,
                gamepad1.right_stick_x);

        // 4. A：铲子开/关
        if (aEdge.rose(gamepad1.a)) {
            bot.shovel.toggle();
        }

        // 5. gamepad2 调速：LB/RB 大球，LT/RT 小球
        if (g2LbEdge.rose(gamepad2.left_bumper)) {
            bot.bigShooter.adjustRpm(-RobotConstants.BIG_RPM_STEP);
        }
        if (g2RbEdge.rose(gamepad2.right_bumper)) {
            bot.bigShooter.adjustRpm(+RobotConstants.BIG_RPM_STEP);
        }
        if (g2LtEdge.rose(gamepad2.left_trigger > 0.5)) {
            bot.smallShooter.adjustRpm(-RobotConstants.SMALL_RPM_STEP);
        }
        if (g2RtEdge.rose(gamepad2.right_trigger > 0.5)) {
            bot.smallShooter.adjustRpm(+RobotConstants.SMALL_RPM_STEP);
        }

        // 6. guide 切换自瞄/手动；Y 锁头/回自瞄
        if (guideEdge.rose(gamepad1.guide)) {
            bot.gimbal.toggleAimMode();
        }
        if (triangleEdge.rose(gamepad1.y)) {
            bot.gimbal.toggleLock();
        }

        // 7. gamepad2 云台微调
        double deltaSmall = 0.0;
        double deltaBig = 0.0;
        if (lowHalf) {
            if (g2AEdge.rose(gamepad2.a)) deltaSmall += 1.0;
            if (g2XEdge.rose(gamepad2.x)) deltaSmall -= 1.0;
            if (g2BEdge.rose(gamepad2.b)) deltaBig += 1.0;
            if (g2YEdge.rose(gamepad2.y)) deltaBig -= 1.0;
        } else {
            if (g2LeftEdge.rose(gamepad2.dpad_left)) deltaSmall -= 1.0;
            if (g2DownEdge.rose(gamepad2.dpad_down)) deltaSmall += 1.0;
            if (g2UpEdge.rose(gamepad2.dpad_up)) deltaBig -= 1.0;
            if (g2RightEdge.rose(gamepad2.dpad_right)) deltaBig += 1.0;
        }
        bot.gimbal.adjustGimbal(deltaSmall, deltaBig, pinY);

        // 8. 自瞄云台：只更新目标，实际角度按加速度限幅跟随
        bot.gimbal.update(dt, pinX, pinY, pinHeadingDeg, poseValid);

        // 9. 吸球 / 反转 / 发射
        bot.intake.update(sucking, lt, bigFire, smallFire);

        // 10. 遥测
        telemetry.addData("Pinpoint",
                bot.pinpoint.isReady() ? bot.pinpoint.getStatus() : "未配置");
        telemetry.addData("X/Y/Heading", "%.2f / %.2f / %.1f°",
                pinX, pinY, pinHeadingDeg);
        telemetry.addData("模式",
                bot.gimbal.isAiming()
                        ? (poseValid ? "自瞄" : "自瞄(无定位)")
                        : "锁头");
        telemetry.addData("半场", lowHalf ? "左(<72)" : "右(>=72)");

        telemetry.addData("瞄点", "(%.0f, %.0f)",
                bot.gimbal.getTargetX(), bot.gimbal.getTargetY());
        telemetry.addData("目标相对车头", "%.1f°",
                bot.gimbal.getTargetRelativeDeg());
        telemetry.addData("目标相对云台", "%.1f°",
                bot.gimbal.getRelativeToMountDeg());

        telemetry.addData("小球云台",
                "当前 %.1f°  目标 %.1f°  v %.0f°/s  位置 %.3f  可达 %s",
                bot.gimbal.getSmallGimbalDeg(),
                bot.gimbal.getSmallGimbalTarget(),
                bot.gimbal.getSmallGimbalVel(),
                bot.gimbal.getSmallPos(),
                bot.gimbal.isSmallReachable() ? "是" : "否");
        telemetry.addData("大球云台",
                "当前 %.1f°  目标 %.1f°  v %.0f°/s  位置 %.3f  可达 %s",
                bot.gimbal.getBigGimbalDeg(),
                bot.gimbal.getBigGimbalTarget(),
                bot.gimbal.getBigGimbalVel(),
                bot.gimbal.getBigPos(),
                bot.gimbal.isBigReachable() ? "是" : "否");

        telemetry.addData("铲子", "%s  cz1 %.3f  cz2 %.3f",
                bot.shovel.isOpen()
                        ? "开(" + RobotConstants.SHOVEL_OPEN + ")"
                        : "关(" + RobotConstants.SHOVEL_CLOSED + ")",
                bot.shovel.getServo1Pos(), bot.shovel.getServo2Pos());

        telemetry.addData("微调 小/大 低半场", "%.1f° / %.1f°",
                bot.gimbal.getSmallTrimLow(), bot.gimbal.getBigTrimLow());
        telemetry.addData("微调 小/大 高半场", "%.1f° / %.1f°",
                bot.gimbal.getSmallTrimHigh(), bot.gimbal.getBigTrimHigh());

        telemetry.addData("Shooter 开关", bot.areShootersEnabled() ? "开" : "关");
        telemetry.addData("大球 Shooter 目标/实际", "%.0f / %.0f RPM",
                bot.bigShooter.getTargetRpm(), bot.bigShooter.getFilteredRpm());
        telemetry.addData("小球 Shooter 目标/实际", "%.0f / %.0f RPM",
                bot.smallShooter.getTargetRpm(), bot.smallShooter.getActualRpm());

        telemetry.addData("RT / LT", "%.2f / %.2f", rt, lt);
        telemetry.addData("吸球 / 反转 / 发射",
                (sucking ? "是" : "否") + " / "
                        + (reversing ? "是" : "否") + " / "
                        + (firing ? "是" : "否"));
        telemetry.addData("Intake 功率", "%.2f", bot.intake.getIntakePower());
        telemetry.addData("bigblocker / smallblocker", "%.3f / %.3f",
                bot.intake.getBigBlockerServoPos(),
                bot.intake.getSmallBlockerServoPos());

        telemetry.update();
    }
}
