package org.firstinspires.ftc.teamcode.calibration;

import com.google.gson.Gson;
import com.google.gson.GsonBuilder;

import java.io.*;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/** 27570 shot_records v2. 场地右 = 144 - Pinpoint Y，前 = Pinpoint X（英寸）。 */
final class ShotTable {
    private static final Gson JSON = new GsonBuilder().serializeNulls().setPrettyPrinting().create();
    private static final double TILE = 609.6;
    final int version = 2;
    final String kind = "biobuzz-shot-records";
    final String channel;
    final int headingDeg;
    final Geometry geometry;
    // 独立于工作台 geometry，避免零位、传动或瞄点改变后沿用旧指令。
    final double[] calibration;
    List<Point> points = new ArrayList<>();
    private transient final File root, file;

    static final class Geometry {
        double tileMm = TILE;
        double turretForwardMm, turretRightMm;
        Double leftEdgeMm, rightEdgeMm, rearEdgeMm, frontEdgeMm;
        String pitchUnits = "none";

        Geometry(boolean big, int heading) {
            double f = big ? BIG_FORWARD_MM : SMALL_FORWARD_MM;
            double r = big ? BIG_RIGHT_MM : SMALL_RIGHT_MM;
            // 按摆车朝向将机械尺寸旋转到工作台坐标系。
            double[] edges = {FRONT_MM, RIGHT_MM, REAR_MM, LEFT_MM};
            int i = heading / 90;
            double[] offsets = {f, r, -f, -r};
            turretForwardMm = offsets[i];
            turretRightMm = offsets[(i + 1) % 4];
            for (double v : edges) if (!(v > 0 && v < TILE)) return;
            if (FRONT_MM + REAR_MM >= TILE || LEFT_MM + RIGHT_MM >= TILE) return;
            frontEdgeMm = edges[i];
            rightEdgeMm = edges[(i + 1) % 4];
            rearEdgeMm = edges[(i + 2) % 4];
            leftEdgeMm = edges[(i + 3) % 4];
        }
    }

    static final class Point {
        String id;
        double x, y, rightMm, forwardMm;
        double targetXIn, targetYIn, distanceMm, baseAngleDeg;
        Double angle, rpm, batteryVoltage, pitch, releaseRpm, commandDeg;
        boolean blocked, inactive;
        int weight = 1;

        Point(int row, int col, int corner, Geometry g) {
            id = "" + row + col + corner;
            rightMm = (col - 1) * TILE + (corner == 0 ? TILE / 2 :
                    corner == 2 || corner == 3 ? TILE - g.rightEdgeMm : g.leftEdgeMm);
            forwardMm = (row - 1) * TILE + (corner == 0 ? TILE / 2 :
                    corner >= 3 ? TILE - g.frontEdgeMm : g.rearEdgeMm);
            x = rightMm / TILE;
            y = forwardMm / TILE;

            targetXIn = AIM_TARGET_X;
            targetYIn = robotYIn() < AIM_SWITCH_Y ? AIM_TARGET_Y_LOW : AIM_TARGET_Y_HIGH;
            double dx = targetXIn * 25.4 - forwardMm - g.turretForwardMm;
            double dy = rightMm + g.turretRightMm - (144 - targetYIn) * 25.4;
            distanceMm = Math.hypot(dx, dy);
            baseAngleDeg = Math.toDegrees(Math.atan2(dy, dx));
        }

        double robotYIn() { return 144 - rightMm / 25.4; }
    }

    ShotTable(File root, boolean big, int heading) throws IOException {
        this.root = root;
        channel = big ? "big" : "small";
        headingDeg = heading;
        geometry = new Geometry(big, heading);
        calibration = new double[] {
                AIM_TARGET_X, AIM_TARGET_Y_LOW, AIM_TARGET_Y_HIGH, AIM_SWITCH_Y,
                GIMBAL_MOUNT_OFFSET_DEG, AIM_ANGLE_SIGN, SERVO_TRAVEL_DEG, TICKS_PER_REV,
                big ? BIG_GEAR_RATIO : SMALL_GEAR_RATIO, big ? BIG_RANGE_DEG : SMALL_RANGE_DEG,
                big ? BIG_GIMBAL_SIGN : SMALL_GIMBAL_SIGN, big ? 0 : SMALL_ZERO_OFFSET_DEG
        };
        file = new File(root, channel + "/" + heading + "/shot_records.json");
        if (!file.exists()) return;
        try (Reader reader = new InputStreamReader(new FileInputStream(file), StandardCharsets.UTF_8)) {
            ShotTable old = JSON.fromJson(reader, ShotTable.class);
            if (old == null || !channel.equals(old.channel) || heading != old.headingDeg
                    || !java.util.Arrays.equals(calibration, old.calibration)
                    || !JSON.toJson(geometry).equals(JSON.toJson(old.geometry)) || old.points == null)
                throw new IOException(channel + " 旧表或参数不匹配，请先备份并移走旧表");
            for (Point p : old.points) {
                if (p == null || p.id == null || (!p.blocked && (p.angle == null || p.rpm == null)))
                    throw new IOException(channel + " 测点损坏");
            }
            points = old.points;
        }
    }

    Point get(String id) {
        for (Point p : points) if (p.id.equals(id)) return p;
        return null;
    }

    // 先完整写入同目录临时文件，替换成功后才更新内存。
    void save(Point p) throws IOException {
        ShotTable copy = new ShotTable(root,
                channel.equals("big"), headingDeg);
        Point old = copy.get(p.id);
        if (old != null) copy.points.remove(old);
        if (p.blocked || p.rpm != null) copy.points.add(p);
        File dir = file.getParentFile();
        if (!dir.isDirectory() && !dir.mkdirs()) throw new IOException("无法创建 " + dir);
        File tmp = new File(dir, "shot_records.tmp");
        try (FileOutputStream out = new FileOutputStream(tmp)) {
            out.write(JSON.toJson(copy).getBytes(StandardCharsets.UTF_8));
            out.getFD().sync();
        }
        if (!tmp.renameTo(file)) throw new IOException("无法替换 " + file);
        points = copy.points;
    }

    static double wrap(double deg) {
        return Math.toDegrees(Math.atan2(Math.sin(Math.toRadians(deg)), Math.cos(Math.toRadians(deg))));
    }
}
