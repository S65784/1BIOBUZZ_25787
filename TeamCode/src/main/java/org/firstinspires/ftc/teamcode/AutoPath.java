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
 * New seven-path autonomous route with both launchers and the new ball path.
 *
 * <p>Paths are followed in sequence until the parametric end. Ivy is not used here; the same
 * follower and path objects are run directly so the intake/shooter actions can be kept simple.
 * The gimbals use the same automatic aiming as TeleOp, driven by the follower pose.
 *
 * Routine:
 *   1. pre-shot before path1
 *   2. path1 with intake on, 1 s dwell at the end
 *   3. path2 with intake on; at the end fire while opening the shovel
 *   4. path3 with intake on; wait 2 s at the end, then fire
 *   5. path4 with intake on; wait 2 s at the end
 *   6. path5 and path6 with intake on; at the end of path6 fire and retract the shovel
 *   7. path7, the last leg
 *
 * The robot has no transit motor or ball sensors, so there is no four-ball early exit. Every shot
 * fires both launchers: both blockers open and both Shooter speed loops keep running.
 */
@Autonomous(name = "AutoPath", group = "Autonomous")
public class AutoPath extends LinearOpMode {

    private enum PathMode { OFF, INTAKE, FIRE }

    // Same target as the new manual program (big/small both use their default target).
    private static final double AUTO_TARGET_RPM = RobotConstants.BIG_RPM_INIT;
    private static final double FIRST_RPM = AUTO_TARGET_RPM - 50.0;
    private static final double FIRE_SECONDS = 1.5;
    private static final double SPIN_UP_TIMEOUT_SEC = 4.0;
    private static final double FIRST_DWELL_SEC = 1.0;
    private static final double SECOND_SHOT_DELAY_SEC = 0.6;
    private static final double FOURTH_SHOT_DELAY_SEC = 0.5;
    private static final double COLLECT_DWELL_SEC = 2.0;

    private Follower follower;
    private BigShooterSubsystem shooter;
    private SmallShooterSubsystem smallShooter;
    private IntakeSubsystem intake;
    private ShovelSubsystem shovel;
    private GimbalSubsystem gimbal;

    /** What the intake and blockers are doing right now. */
    private PathMode pathMode = PathMode.OFF;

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

        telemetry.addLine("AutoPath ready");
        telemetry.update();

        waitForStart();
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
        waitForShooter();
        fire();
        shooter.setTargetRpm(AUTO_TARGET_RPM);

        // Path1 and path2 with intake on. At the end of path2, fire and open the shovel.
        pathMode = PathMode.INTAKE;
        runPath(path1());
        hold(FIRST_DWELL_SEC);
        runPath(path2());
        hold(SECOND_SHOT_DELAY_SEC);
        waitForShooter();
        shovel.setServoPositions(RobotConstants.SHOVEL_OPEN,
                1.0 - RobotConstants.SHOVEL_OPEN);
        fire();

        // Path3 with intake on. Wait 2 s, then fire.
        pathMode = PathMode.INTAKE;
        runPath(path3());
        hold(COLLECT_DWELL_SEC);
        waitForShooter();
        fire();

        // Path4 with intake on and a 2 s dwell, then path5 and path6 without stopping intake.
        // At the end of path6, fire, then retract the shovel and give the servos time to move.
        pathMode = PathMode.INTAKE;
        runPath(path4());
        hold(COLLECT_DWELL_SEC);
        runPath(path5());
        runPath(path6());
        shovel.setServoPositions(RobotConstants.SHOVEL_CLOSED,
                1.0 - RobotConstants.SHOVEL_CLOSED);   // direct retract at path6 end
        hold(FOURTH_SHOT_DELAY_SEC);
        waitForShooter();
        fire();
        shovel.setServoPositions(RobotConstants.SHOVEL_CLOSED,
                1.0 - RobotConstants.SHOVEL_CLOSED);   // repeat after the shot
        hold(0.4);                // let cz1/cz2 finish retracting before path7

        // Path7: final parking leg, intake off.
        pathMode = PathMode.OFF;
        runPath(path7());
        shovel.setServoPositions(RobotConstants.SHOVEL_CLOSED,
                1.0 - RobotConstants.SHOVEL_CLOSED);   // final safety retract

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

    /** Follows a path until its parametric end. */
    private void runPath(Path path) {
        follower.follow(path);
        tick();
        while (opModeIsActive() && !follower.atParametricEnd()) {
            tick();
        }
    }

    /** Waits in place while the mechanisms keep running. */
    private void hold(double seconds) {
        double t0 = getRuntime();
        tick();
        while (opModeIsActive() && getRuntime() - t0 < seconds) {
            tick();
        }
    }

    /** Waits for both flywheels to reach target, but never longer than SPIN_UP_TIMEOUT_SEC. */
    private void waitForShooter() {
        double t0 = getRuntime();
        tick();
        while (opModeIsActive()
                && (!shooter.isReady() || !smallShooter.isReady())
                && getRuntime() - t0 < SPIN_UP_TIMEOUT_SEC) {
            tick();
        }
    }

    /** Runs the ball path in fire mode for FIRE_SECONDS, then closes both blockers again. */
    private void fire() {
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

        if (follower.currentPath() != null) {
            telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
            telemetry.addData("Path number", follower.pathIndex());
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
