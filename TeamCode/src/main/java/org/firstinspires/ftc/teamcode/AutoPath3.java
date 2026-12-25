package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.BigShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.GimbalSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShovelSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.SmallShooterSubsystem;

/**
 * 沿用 AutoPath2 的路径和行驶时间上限，缩短停留和发射时间。
 * 超时就取消跟踪并跳过该段末尾的停留和发射，不修改机器人的实际定位。
 */
@Autonomous(name = "AutoPath3", group = "Autonomous")
public class AutoPath3 extends LinearOpMode {

    // 每条路径的最长行驶时间（秒）。按实车正常用时留出余量，可单独调小或调大。
    private static final double[] PATH_TIMEOUT_SEC = {
            2.5,  // Path 1
            4.5,  // Path 2
            2.0,  // Path 3
            4.0,  // Path 4
            1.5,  // Path 5
            3.0,  // Path 6
            2.0   // Path 7
    };

    private enum PathMode { OFF, INTAKE, FIRE }

    // Same target as the new manual program (big/small both use their default target).
    private static final double AUTO_TARGET_RPM = RobotConstants.BIG_RPM_INIT;
    private static final double FIRST_RPM = AUTO_TARGET_RPM - 50.0;

    // 机构动作时间（秒），不计入上方各段的行驶时间。
    private static final double FIRE_SECONDS = 1.2;
    private static final double FIRST_SPIN_UP_TIMEOUT_SEC = 2.5;
    private static final double RECOVERY_TIMEOUT_SEC = 0.8;
    private static final double FIRST_DWELL_SEC = 0.6;
    private static final double SECOND_SHOT_DELAY_SEC = 0.5;
    private static final double PATH3_DWELL_SEC = 1.2;
    private static final double PATH4_DWELL_SEC = 1.2;
    private static final double FOURTH_SHOT_DELAY_SEC = 0.5;
    private static final double SHOVEL_RETRACT_SEC = 0.2;

    private Follower follower;
    private BigShooterSubsystem shooter;
    private SmallShooterSubsystem smallShooter;
    private IntakeSubsystem intake;
    private ShovelSubsystem shovel;
    private GimbalSubsystem gimbal;

    /** What the intake and blockers are doing right now. */
    private PathMode pathMode = PathMode.OFF;

    private int pathNumber;
    private double pathElapsedSec;
    private String timedOutPaths = "";

    private double lastGimbalTime = 0.0;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 11.4, 270);
    private final Pose path1 = poseFactory.of(9, 11.4, 270);
    private final Pose path1Control1 = poseFactory.of(31.6481, 40.275, 0);
    private final Pose point2 = poseFactory.of(58.0923, 127.5027, 180);
    private final Pose point2Control1 = poseFactory.of(45.906, 44.4183, 0);
    private final Pose point2Control2 = poseFactory.of(6.0771, 106.5796, 0);
    private final Pose point2Control3 = poseFactory.of(30.382, 130.4417, 0);
    private final Pose point3 = poseFactory.of(48.6967, 127.9972, 91.492);
    private final Pose point3Control1 = poseFactory.of(47.1038, 111.3671, 0);
    private final Pose point4Start = poseFactory.of(44.6967, 126.9972, 90);
    private final Pose point4 = poseFactory.of(14.4473, 48.3502, 180);
    private final Pose point4Control1 = poseFactory.of(50.3752, 107.5738, 0);
    private final Pose point4Control2 = poseFactory.of(0, 107.8015, 0);
    private final Pose point4Control3 = poseFactory.of(54.3173, 76.1379, 0);
    private final Pose point4Control4 = poseFactory.of(29.5976, 46.5709, 0);
    private final Pose point5 = poseFactory.of(27.5313, 46.7924, -180.0);
    private final Pose point6 = poseFactory.of(31.4387, 123.3512, 82.2587);
    private final Pose point7 = poseFactory.of(14.0395, 94.6887, -0.3503);
    private final Pose point7Control1 = poseFactory.of(35.4948, 94.5576, 0);

    @Override
    public void runOpMode() {
        follower = Constants.create(hardwareMap);
        shooter = new BigShooterSubsystem(hardwareMap);
        smallShooter = new SmallShooterSubsystem(hardwareMap);
        intake = new IntakeSubsystem(hardwareMap);
        intake.setFeedPower(RobotConstants.AUTO_INTAKE_FEED_POWER);   // auto feed = 0.8
        shovel = new ShovelSubsystem(hardwareMap);
        gimbal = new GimbalSubsystem(hardwareMap);

        follower.setPose(start);
        follower.update();
        shooter.setTargetRpm(AUTO_TARGET_RPM);

        telemetry.addLine("AutoPath3 ready");
        telemetry.update();

        waitForStart();
        if (!opModeIsActive()) return;

        try {
            runRoute();
        } finally {
            stopDrive();
            intake.update(false, 0.0, false, false);
            shooter.stop();
            smallShooter.stop();
        }
    }

    private void runRoute() {
        lastGimbalTime = getRuntime();

        intake.startPosition();     // both blockers closed
        shovel.startPosition();     // closed
        shooter.start();            // clear the big-shooter speed filter
        gimbal.startPosition();
        gimbal.setAimMode(true);    // automatic aiming from the follower pose
        tick();

        // First shot before path1, 50 RPM lower than the rest of the route.
        shooter.setTargetRpm(FIRST_RPM);
        tick();
        waitForShooter(FIRST_SPIN_UP_TIMEOUT_SEC);
        fire();
        shooter.setTargetRpm(AUTO_TARGET_RPM);

        pathMode = PathMode.INTAKE;
        if (runPath(1, path1())) {
            hold(FIRST_DWELL_SEC);
        }
        if (runPath(2, path2())) {
            hold(SECOND_SHOT_DELAY_SEC);
            waitForShooter(RECOVERY_TIMEOUT_SEC);
            if (!opModeIsActive()) return;
            shovel.setOpen(true);
            fire();
        }

        pathMode = PathMode.INTAKE;
        if (runPath(3, path3())) {
            hold(PATH3_DWELL_SEC);
            waitForShooter(RECOVERY_TIMEOUT_SEC);
            fire();
        }

        pathMode = PathMode.INTAKE;
        if (runPath(4, path4())) {
            hold(PATH4_DWELL_SEC);
        }
        runPath(5, path5());

        boolean reachedPath6 = runPath(6, path6());
        if (!opModeIsActive()) return;
        // 即使第 6 段超时，也要收铲再进入停车段。
        shovel.setOpen(false);
        if (reachedPath6) {
            hold(FOURTH_SHOT_DELAY_SEC);
            waitForShooter(RECOVERY_TIMEOUT_SEC);
            fire();
            if (!opModeIsActive()) return;
            shovel.setOpen(false);
            hold(SHOVEL_RETRACT_SEC);
        }

        pathMode = PathMode.OFF;
        if (!runPath(7, path7())) return;
        shovel.setOpen(false);
        while (opModeIsActive()) {
            tick();
        }
    }

    /* ==================== one loop ==================== */

    private void tick() {
        double now = getRuntime();
        double dt = now - lastGimbalTime;
        if (dt < 1e-4) dt = 1e-4;
        lastGimbalTime = now;

        follower.update();
        shooter.update();
        smallShooter.update();

        Pose pose = follower.pose();
        gimbal.update(dt, pose.x(), pose.y(), Math.toDegrees(pose.heading()), true);

        boolean firing = pathMode == PathMode.FIRE;
        intake.update(
                pathMode == PathMode.INTAKE,
                0.0,
                firing,
                firing);
        showTelemetry();
    }

    /** 只有正常到达才返回 true。每次开始新路径时重新计时。 */
    private boolean runPath(int number, Path path) {
        if (!opModeIsActive()) return false;
        pathNumber = number;
        double timeoutSec = PATH_TIMEOUT_SEC[number - 1];
        double startSec = getRuntime();
        follower.follow(path);
        while (opModeIsActive()) {
            pathElapsedSec = getRuntime() - startSec;
            if (pathElapsedSec >= timeoutSec) {
                stopDrive();
                timedOutPaths += " P" + number;
                showTelemetry();
                return false;
            }
            tick();
            if (follower.atParametricEnd()) return true;
        }
        return false;
    }

    private void stopDrive() {
        follower.stop();
        // Pedro 3.0.2 在下一次 update 才会执行 IDLE 的底盘停机指令。
        follower.update();
    }

    /** Waits in place while the mechanisms keep running. */
    private void hold(double seconds) {
        double t0 = getRuntime();
        while (opModeIsActive() && getRuntime() - t0 < seconds) {
            tick();
        }
    }

    /** 两个飞轮都达到目标转速时提前结束等待。达到等待上限后仍按原流程发射。 */
    private void waitForShooter(double timeoutSec) {
        if (!opModeIsActive()) return;
        double t0 = getRuntime();
        tick();
        while (opModeIsActive()
                && (!shooter.isReady() || !smallShooter.isReady())
                && getRuntime() - t0 < timeoutSec) {
            tick();
        }
    }

    /** Runs the ball path in fire mode for FIRE_SECONDS, then closes both blockers again. */
    private void fire() {
        if (!opModeIsActive()) return;
        pathMode = PathMode.FIRE;
        double t0 = getRuntime();
        tick();
        while (opModeIsActive() && getRuntime() - t0 < FIRE_SECONDS) tick();
        pathMode = PathMode.OFF;
        tick();
    }

    private void showTelemetry() {
        Pose pose = follower.pose();
        telemetry.addData("x", pose.x());
        telemetry.addData("y", pose.y());
        telemetry.addData("heading", Math.toDegrees(pose.heading()));
        telemetry.addData("大炮台可达", gimbal.isBigReachable() ? "是" : "否");

        if (pathNumber > 0) {
            telemetry.addData("路径 / 用时上限", "P%d  %.2f / %.2f s",
                    pathNumber, pathElapsedSec, PATH_TIMEOUT_SEC[pathNumber - 1]);
        }
        telemetry.addData("超时跳过", timedOutPaths.isEmpty() ? "无" : timedOutPaths);
        if (follower.currentPath() != null) {
            telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
        }

        telemetry.addData("大球 RPM 目标/实际", "%.0f / %.0f",
                shooter.getTargetRpm(), shooter.getFilteredRpm());
        telemetry.addData("小球 RPM 目标/实际", "%.0f / %.0f",
                smallShooter.getTargetRpm(), smallShooter.getActualRpm());
        telemetry.addData("大/小炮台角度", "%.0f° / %.0f°",
                gimbal.getBigGimbalDeg(), gimbal.getSmallGimbalDeg());
        telemetry.addData("炮台相对车头/云台", "%.0f° / %.0f°",
                gimbal.getTargetRelativeDeg(), gimbal.getRelativeToMountDeg());
        telemetry.addData("铲子", "%s  cz1 %.3f / cz2 %.3f",
                shovel.isOpen() ? "开" : "关",
                shovel.getServo1Pos(), shovel.getServo2Pos());
        telemetry.addData("Mode", pathMode);
        telemetry.update();
    }

    /* ==================== paths ==================== */

    public Path path1() {
        return Paths.curve(start, path1Control1, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.curve(path1, point2Control1, point2Control2, point2Control3, point2)
                .reverseTangent();
    }

    public Path path3() {
        return Paths.curve(point2, point3Control1, point3).tangent();
    }

    public Path path4() {
        return Paths.curve(point4Start, point4Control1, point4Control2,
                point4Control3, point4Control4, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.line(point4, point5).reverseTangent();
    }

    public Path path6() {
        return Paths.line(point5, point6).tangent();
    }

    public Path path7() {
        return Paths.curve(point6, point7Control1, point7).reverseTangent();
    }
}
