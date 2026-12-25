package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

// 单手柄。START 即连续供弹，两个云台固定朝车尾。手动搬车前先 STOP。
@TeleOp(name = "Tile RPM Test", group = "BIOBUZZ")
public class TileRpmTest extends OpMode {
    private static final int BIG_START = 4800, SMALL_START = 4600, STEP = 50;
    private static final double TICKS = 28.0;
    private DcMotorEx big1, big2, small, intake;
    private Servo bigGate, smallGate;
    private int bigRpm, smallRpm;
    private double filtered;
    private boolean lb, rb, lt, rt;

    private DcMotorEx motor(String name, boolean reversed, boolean velocity) {
        DcMotorEx m = hardwareMap.get(DcMotorEx.class, name);
        m.setPower(0);
        m.setDirection(reversed ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        m.setMode(velocity ? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        return m;
    }

    @Override public void init() {
        big1 = motor("bigshooter1", false, false);
        big2 = motor("bigshooter2", true, false);
        small = motor("smallshooter", false, true);
        intake = motor("intake", true, false);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        bigGate = hardwareMap.get(Servo.class, "bigblocker");
        smallGate = hardwareMap.get(Servo.class, "smallblocker");
        bigGate.setPosition(0.78);
        smallGate.setPosition(0.64);
        hardwareMap.get(Servo.class, "bts1").setPosition(0.5);
        hardwareMap.get(Servo.class, "bts2").setPosition(0.5);
        hardwareMap.get(Servo.class, "sts").setPosition(0.5);
        bigRpm = BIG_START;
        smallRpm = SMALL_START;
        filtered = 0;
        telemetry.addLine("云台朝车尾。START 立即双路连续发射，STOP 停机");
    }

    @Override public void start() {
        updateFlywheels();
        bigGate.setPosition(0.59);
        smallGate.setPosition(0.45);
        intake.setPower(1);
    }

    @Override public void loop() {
        boolean left = gamepad1.left_trigger > 0.5;
        boolean right = gamepad1.right_trigger > 0.5;
        if (gamepad1.left_bumper && !lb) bigRpm -= STEP;
        if (gamepad1.right_bumper && !rb) bigRpm += STEP;
        if (left && !lt) smallRpm -= STEP;
        if (right && !rt) smallRpm += STEP;
        lb = gamepad1.left_bumper;
        rb = gamepad1.right_bumper;
        lt = left;
        rt = right;
        bigRpm = Range.clip(bigRpm, 0, 6000);
        smallRpm = Range.clip(smallRpm, 0, 6000);
        updateFlywheels();
        telemetry.addLine("持续供弹 | G1 LB/RB 大球 -/+  LT/RT 小球 -/+");
        telemetry.addData("大球 目标/实际 RPM", "%d / %.0f", bigRpm, filtered);
        telemetry.addData("小球 目标/实际 RPM", "%d / %.0f", smallRpm, small.getVelocity() * 60 / TICKS);
    }

    private void updateFlywheels() {
        // 沿用 go 的大球反馈与前馈，小球用 SDK 速度控制。
        filtered += 0.4 * (-big2.getVelocity() * 60 / TICKS - filtered);
        double power = bigRpm == 0 ? 0 :
                Range.clip(0.00017 * bigRpm + 0.0019 * (bigRpm - filtered), -0.1, 1.0);
        big1.setPower(-power);
        big2.setPower(power);
        small.setVelocity(smallRpm * TICKS / 60);
    }

    @Override public void stop() {
        if (intake != null) intake.setPower(0);
        if (big1 != null) big1.setPower(0);
        if (big2 != null) big2.setPower(0);
        if (small != null) small.setPower(0);
        if (bigGate != null) bigGate.setPosition(0.78);
        if (smallGate != null) smallGate.setPosition(0.64);
    }
}
