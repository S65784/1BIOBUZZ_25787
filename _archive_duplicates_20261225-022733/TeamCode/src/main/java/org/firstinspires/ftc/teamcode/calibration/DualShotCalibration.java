package org.firstinspires.ftc.teamcode.calibration;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.common.Edge;
import org.firstinspires.ftc.teamcode.common.GimbalGeometry;

import java.io.File;
import java.io.IOException;
import java.util.Locale;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;
import static org.firstinspires.ftc.teamcode.calibration.ShotTable.*;

/** 手动摆车，两个云台同时预瞄。按住试射，松手后分别确认命中。 */
@TeleOp(name = "06 双云台打表", group = "BIOBUZZ")
public class DualShotCalibration extends OpMode {
    private Robot bot;
    private int row = 1, col = 1, corner, heading = 180;
    private final Edge left = new Edge(), right = new Edge();
    private final Edge saveBig = new Edge(), saveSmall = new Edge();
    private final Edge switchLane = new Edge(), mark = new Edge();
    private final Dpad dpad = new Dpad();
    private boolean tuneBig = true;

    // 方向键全部松开后才接受下一次输入。Back 和 R3 单按时在松开后执行。
    static final class Dpad {
        private final Edge backEdge = new Edge(), coarseEdge = new Edge();
        private boolean armed, cornerOnRelease, recallOnRelease;
        boolean cornerKey, reload;
        int dc, dr, speed;
        double angle;

        void read(boolean up, boolean down, boolean left, boolean right,
                  boolean back, boolean coarse, boolean idle, boolean otherKey) {
            int count = (up ? 1 : 0) + (down ? 1 : 0) + (left ? 1 : 0) + (right ? 1 : 0);
            if (backEdge.rose(back)) cornerOnRelease = true;
            if (coarseEdge.rose(coarse)) recallOnRelease = true;
            if (!idle || otherKey || count != 0 || (back && coarse))
                cornerOnRelease = recallOnRelease = false;
            cornerKey = !back && cornerOnRelease;
            reload = !coarse && recallOnRelease;
            if (!back) cornerOnRelease = false;
            if (!coarse) recallOnRelease = false;

            dc = dr = speed = 0;
            angle = 0;
            boolean pressed = armed && count == 1;
            armed = count == 0;
            if (!idle || otherKey || !pressed || (back && coarse)) return;
            int x = right ? 1 : left ? -1 : 0;
            int y = up ? 1 : down ? -1 : 0;
            if (back) {
                dc = x;
                dr = y;
            } else {
                speed = y;
                angle = x * (coarse ? 5 : 0.5);
            }
        }
    }

    private Lane big, small;
    private String status = "请按坐标摆车", error;
    private boolean active, feeding, waitRelease = true;
    private double started, stableSince, aimChanged, smallAimChanged;

    private class Lane {
        final boolean large;
        final ShotTable table;
        double rpm, deg, actual;
        Point current, pending;

        Lane(boolean large) throws IOException {
            this.large = large;
            table = new ShotTable(new File(AppUtil.FIRST_FOLDER, "biobuzz/25787"), large, heading);
            rpm = large ? BIG_RPM_INIT : SMALL_RPM_INIT;
            aim();
        }

        void aim() {
            pending = null;
            Point p = new Point(row, col, corner, table.geometry);
            current = p;
            Point saved = table.get(p.id);
            double angle = p.baseAngleDeg;
            if (saved != null && saved.rpm != null) {
                rpm = saved.rpm;
                angle = saved.angle;
            }
            deg = GimbalGeometry.logicalDeg(angle - heading);
            if (saved != null && saved.commandDeg != null) deg = saved.commandDeg;
        }

        boolean blocked() {
            Point saved = table.get(current.id);
            return saved != null && saved.blocked;
        }

        boolean requested() { return large ? gamepad1.right_bumper : gamepad1.left_bumper; }
        boolean selected;
        boolean reachable() { return large ? bot.gimbal.isBigReachable() : bot.gimbal.isSmallReachable(); }

        void adjust(int speed, double angle) {
            double max = large ? BIG_MAX_RPM : SMALL_MAX_RPM;
            double min = large ? BIG_MIN_RPM : SMALL_MIN_RPM;
            rpm = Math.max(min, Math.min(max, rpm + 25 * speed));
            deg += angle;
            if (angle != 0) aimChanged = getRuntime();
        }

        void spin() {
            if (large) {
                bot.bigShooter.setTargetRpm(rpm);
                bot.bigShooter.update();
                actual = bot.bigShooter.getFilteredRpm();
            } else {
                bot.smallShooter.setTargetRpm(rpm);
                bot.smallShooter.update();
                actual = bot.smallShooter.getActualRpm();
            }
        }

        boolean ready() {
            return !selected || (reachable() && rpm > 0 && Math.abs(actual - rpm) <= (large ? BIG_RPM_READY_TOLERANCE : SMALL_RPM_READY_TOLERANCE));
        }

        void capture(Double voltage) {
            if (!selected) return;
            pending = new Point(row, col, corner, table.geometry);
            pending.rpm = rpm;
            pending.angle = wrap(heading + GIMBAL_MOUNT_OFFSET_DEG + deg / AIM_ANGLE_SIGN);
            pending.commandDeg = deg;
            pending.releaseRpm = actual;
            pending.batteryVoltage = voltage;
        }

        void confirm(boolean mark) {
            try {
                if (mark) {
                    Point p = new Point(row, col, corner, table.geometry);
                    Point old = table.get(p.id);
                    if (old != null) {
                        p.rpm = old.rpm;
                        p.angle = old.angle;
                        p.commandDeg = old.commandDeg;
                        p.batteryVoltage = old.batteryVoltage;
                        p.releaseRpm = old.releaseRpm;
                    }
                    p.blocked = !blocked();
                    table.save(p);
                } else {
                    if (pending == null) {
                        status = table.channel + " 无待确认试射";
                        return;
                    }
                    table.save(pending);
                }
                pending = null;
                status = table.channel + " 已写入 " + current.id;
            } catch (IOException | RuntimeException e) {
                error = "保存失败 " + e.getMessage();
            }
        }

        void display() {
            Point saved = table.get(current.id);
            telemetry.addData(table.channel + " 轴距目标", "%.1f cm | 舵机 %.3f",
                    current.distanceMm / 10, large ? bot.gimbal.getBigPos() : bot.gimbal.getSmallPos());
            telemetry.addData(table.channel, "%.1f° %s | %.0f RPM | 实测 %.0f", deg,
                    reachable() ? "可达" : "限位/移动中", rpm, actual);
            telemetry.addData(table.channel + " 已存(" + table.points.size() + ")",
                    blocked() ? "不可达" : saved == null ? "-" : summary(saved));
            telemetry.addData(table.channel + " 待确认", pending == null ? "-" : summary(pending));
        }
    }

    private static String summary(Point p) {
        return String.format(Locale.US, "射向 %.1f° 目标 %.0f 放行 %.0f", p.angle, p.rpm, p.releaseRpm);
    }

    @Override public void init() {
        bot = new Robot(hardwareMap);
        telemetry.addLine("静态打表，手动摆车。INIT 左右选车头，按 START 后云台动作");
    }

    @Override public void init_loop() {
        if (left.rose(gamepad1.dpad_left)) heading = (heading + 90) % 360;
        if (right.rose(gamepad1.dpad_right)) heading = (heading + 270) % 360;
        telemetry.addData("车头", "%d° (0=+X, 90=+Y)，不同朝向分表", heading);
        telemetry.addData("轴偏移 mm (前,右)", "大 (%+.1f,%+.1f) 小 (%+.1f,%+.1f)",
                BIG_FORWARD_MM, BIG_RIGHT_MM, SMALL_FORWARD_MM, SMALL_RIGHT_MM);
        telemetry.addData("限位 / 小零偏", "大 ±%.1f° 小 ±%.1f° / %+.1f°",
                BIG_RANGE_DEG, SMALL_RANGE_DEG, SMALL_ZERO_OFFSET_DEG);
        telemetry.addLine("大球发射同时开小挡板，单测大球时请清空小球通道");
    }

    @Override public void start() {
        try {
            big = new Lane(true);
            small = new Lane(false);
            bot.start();
            aimChanged = getRuntime();
        } catch (IOException | RuntimeException e) {
            error = "初始化失败 " + e.getMessage();
        }
    }

    private void halt() {
        bot.intake.update(false, 0, false, false);
        bot.bigShooter.stop();
        bot.smallShooter.stop();
        active = feeding = false;
        waitRelease = true;
    }

    private void trial(double now) {
        // 两个肩键通常相差几个循环，首次放行前允许第二路加入。
        boolean join = active && !feeding && (!big.selected || big.requested())
                && (!small.selected || small.requested())
                && (big.selected != big.requested() || small.selected != small.requested());
        if (!active || join) {
            bot.intake.update(false, 0, false, false);
            big.selected = big.requested();
            small.selected = small.requested();
            if ((big.selected && big.blocked()) || (small.selected && small.blocked())) {
                halt();
                status = "已标记不可达";
                return;
            }
            if (big.selected) big.pending = null;
            if (small.selected) small.pending = null;
            started = now;
            stableSince = -1;
            bot.bigShooter.start();
            active = true;
        }
        if (big.selected != big.requested() || small.selected != small.requested()) {
            if (!feeding) status = "未供弹";
            else status = "确认命中后按 A 大 / X 小";
            halt();
            return;
        }
        if (big.selected) big.spin();
        if (small.selected) small.spin();
        if (feeding) return;
        status = "等待云台和转速";
        if (now - started >= 6) {
            halt();
            status = "超时，检查限位与转速，松手重试";
            return;
        }
        if (!big.ready() || !small.ready() || now - aimChanged < .5 || (small.selected && now - smallAimChanged < .5)) {
            stableSince = -1;
            return;
        }
        if (stableSince < 0) stableSince = now;
        if (now - stableSince < .12) return;
        Double volts = null;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double v = sensor.getVoltage();
            if (Double.isFinite(v) && v > 0 && (volts == null || v < volts)) volts = v;
        }
        big.capture(volts);
        small.capture(volts);
        bot.intake.update(false, 0, big.selected, small.selected);
        feeding = true;
        status = "供弹中，松手停止";
    }

    @Override public void loop() {
        if (error != null) {
            halt();
            telemetry.addLine(error);
            return;
        }
        boolean fire = big.requested() || small.requested();
        boolean idle = !active && !fire && !gamepad1.b;
        // 忙时也更新按键边沿，避免松开试射键时误保存。
        boolean bigHit = saveBig.rose(gamepad1.a), smallHit = saveSmall.rose(gamepad1.x);
        boolean changeLane = switchLane.rose(gamepad1.y);
        boolean leftClick = mark.rose(gamepad1.left_stick_button);
        boolean coarse = gamepad1.right_stick_button;
        dpad.read(gamepad1.dpad_up, gamepad1.dpad_down, gamepad1.dpad_left, gamepad1.dpad_right,
                gamepad1.back, coarse, idle, bigHit || smallHit || changeLane || leftClick);

        if (idle) {
            if (dpad.dc != 0 || dpad.dr != 0 || dpad.cornerKey || dpad.reload) {
                col = (col + dpad.dc + 5) % 6 + 1;
                row = (row + dpad.dr + 5) % 6 + 1;
                status = "已预瞄，请按坐标摆车";
                if (dpad.cornerKey) {
                    if (big.table.geometry.frontEdgeMm == null) status = "请先填写四边尺寸";
                    else corner = (corner + 1) % 5;
                }
                big.aim();
                small.aim();
                aimChanged = getRuntime();
            } else {
                Lane tuning = tuneBig ? big : small;
                if (bigHit || smallHit) {
                    if (bigHit) big.confirm(false);
                    if (error == null && smallHit) small.confirm(false);
                } else if (changeLane) {
                    tuneBig = !tuneBig;
                } else if (leftClick) {
                    if (coarse) bot.shovel.toggle();
                    else tuning.confirm(true);
                } else if (dpad.speed != 0 || dpad.angle != 0) {
                    tuning.adjust(dpad.speed, dpad.angle);
                }
            }
        }

        if (error != null) {
            halt();
            return;
        }
        bot.gimbal.aimForCalibration(big.deg, small.deg);
        if (!bot.gimbal.isSmallReachable()) smallAimChanged = getRuntime();
        if (gamepad1.b) {
            halt();
            big.pending = small.pending = null;
            status = "已取消";
        } else if (active || (fire && !waitRelease)) {
            trial(getRuntime());
        } else if (!fire) {
            waitRelease = false;
            bot.intake.update(gamepad1.right_trigger > .5, gamepad1.left_trigger, false, false);
        } else {
            bot.intake.update(false, 0, false, false);
        }
        Point p = big.current;
        telemetry.addData("点 " + p.id, "X %.2f in / Y %.2f in / 车头 %d°",
                p.forwardMm / 25.4, p.robotYIn(), heading);
        telemetry.addData("目标 (in)", "(%.1f, %.1f) | R3+L3 铲子%s",
                p.targetXIn, p.targetYIn, bot.shovel.isOpen() ? "已开" : "已收");
        telemetry.addData("D-pad", "%s | Y切换 | 上下转速 左右角度 R3粗调",
                tuneBig ? "大球" : "小球");
        telemetry.addLine(status);
        big.display();
        small.display();
        telemetry.addLine("Back+方向选格 单按Back换角 R3预瞄 L3标当前");
        telemetry.addLine("RB大 LB小 双键齐发 B取消 A存大 X存小 RT吸 LT退");
    }

    @Override public void stop() {
        if (bot != null) halt();
    }
}
