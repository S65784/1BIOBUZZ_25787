package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

/** 只测 cz2。启动时不发位置指令，不控制 cz1、云台、飞轮或底盘。 */
@TeleOp(name = "ShovelCheck - cz2", group = "test")
public class ShovelCheck extends OpMode {
    private Servo cz2;
    private boolean lastA;
    private double target = Double.NaN;

    @Override
    public void init() {
        cz2 = hardwareMap.get(Servo.class, "cz2");
        telemetry.addData("cz2", cz2.getConnectionInfo());
        telemetry.addLine("1号 A 切换 0.30 / 0.65，2号 X / Y / B 与 ls 相同");
    }

    @Override
    public void loop() {
        boolean a = gamepad1.a;
        if (gamepad2.y) {
            target = 0.65;
            cz2.setPosition(target);
        } else if (gamepad2.b) {
            target = 0.30;
            cz2.setPosition(target);
        } else if (gamepad2.x) {
            target = 0.50;
            cz2.setPosition(target);
        } else if (a && !lastA) {
            target = target == 0.30 ? 0.65 : 0.30;
            cz2.setPosition(target);
        }
        lastA = a;
        telemetry.addData("cz2", cz2.getConnectionInfo());
        telemetry.addData("1号 A", a);
        telemetry.addData("cz2 指令", Double.isNaN(target) ? "尚未发送" : Double.toString(target));
        telemetry.addLine("2号 X 0.50 / Y 0.65 / B 0.30");
    }
}
