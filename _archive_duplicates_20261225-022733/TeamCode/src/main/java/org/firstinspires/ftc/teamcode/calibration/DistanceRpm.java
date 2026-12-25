package org.firstinspires.ftc.teamcode.calibration;

import org.firstinspires.ftc.teamcode.common.GimbalGeometry;

import java.util.ArrayList;
import java.util.HashSet;
import java.util.TreeMap;
import java.util.Map;

import static org.firstinspires.ftc.teamcode.RobotConstants.*;

/** 单路距离表。格心编号与 06 一致，标定朝向固定为 0°。 */
public final class DistanceRpm {
    private final TreeMap<Double, Integer> samples = new TreeMap<>();
    private final double forwardMm, rightMm, maxRpm;
    private boolean invalid;
    private double distance = Double.NaN, base = Double.NaN, trim;

    public static double tileX(int id) { return (id / 100 - 0.5) * 24; }
    public static double tileY(int id) { return 144 - (id / 10 % 10 - 0.5) * 24; }

    public DistanceRpm(boolean big, int[][] rows) {
        forwardMm = big ? BIG_FORWARD_MM : SMALL_FORWARD_MM;
        rightMm = big ? BIG_RIGHT_MM : SMALL_RIGHT_MM;
        maxRpm = big ? BIG_MAX_RPM : SMALL_MAX_RPM;
        TreeMap<Double, ArrayList<Integer>> raw = new TreeMap<>();
        HashSet<Integer> ids = new HashSet<>();
        for (int[] row : rows) {
            int id = row[0], rpm = row[big ? 1 : 2];
            if (rpm == 0) continue;
            double x = tileX(id), y = tileY(id);
            double goalY = y < AIM_SWITCH_Y ? AIM_TARGET_Y_LOW : AIM_TARGET_Y_HIGH;
            double d = range(x, y, 0, goalY);
            if (id % 10 != 0 || x < 0 || x > 144 || y < 0 || y > 144 ||
                    rpm < 0 || rpm > maxRpm || !ids.add(id)) {
                invalid = true;
                return;
            }
            if (!raw.containsKey(d)) raw.put(d, new ArrayList<Integer>());
            raw.get(d).add(rpm);
        }
        // 先排序，再从组内最近距离算跨度，避免相邻点连锁合并。260/460 各占一票。
        while (!raw.isEmpty()) {
            double end = raw.firstKey() + RPM_MERGE_IN;
            double sumDistance = 0, sumRpm = 0;
            int count = 0;
            do {
                Map.Entry<Double, ArrayList<Integer>> group = raw.pollFirstEntry();
                for (int rpm : group.getValue()) {
                    sumDistance += group.getKey();
                    sumRpm += rpm;
                    count++;
                }
            } while (!raw.isEmpty() && raw.firstKey() <= end);
            samples.put(sumDistance / count, (int) Math.round(sumRpm / count));
        }
    }

    private double range(double x, double y, double heading, double goalY) {
        return new GimbalGeometry(AIM_TARGET_X - x, goalY - y, heading,
                forwardMm, rightMm).distanceIn();
    }

    public boolean ready() { return !invalid && samples.size() >= 2; }

    public void reset() {
        base = Double.NaN;
        trim = 0;
    }

    public double update(boolean auto, boolean valid, double x, double y, double heading,
                         double goalY, double current, double step) {
        distance = valid ? range(x, y, heading, goalY) : Double.NaN;
        if (!auto || !ready()) return current + step;
        if (Double.isFinite(distance)) {
            Map.Entry<Double, Integer> lo = samples.floorEntry(distance);
            Map.Entry<Double, Integer> hi = samples.ceilingEntry(distance);
            double rpm;
            if (lo == null) rpm = hi.getValue();
            else if (hi == null || lo.getKey().equals(hi.getKey())) rpm = lo.getValue();
            else rpm = lo.getValue() + (hi.getValue() - lo.getValue())
                    * (distance - lo.getKey()) / (hi.getKey() - lo.getKey());
            if (lo == null || hi == null || lo.getKey().equals(hi.getKey())
                    || Double.isNaN(base) || Math.abs(rpm - base) >= RPM_DEADBAND) base = rpm;
        }
        // 定位丢失时保持上次基准，首次定位前允许手调。
        if (Double.isNaN(base)) return current + step;
        if (step != 0) trim = Math.max(0, Math.min(maxRpm, base + trim + step)) - base;
        return base + trim;
    }

    public String status(boolean auto) {
        if (invalid) return "表错误，手动";
        if (!ready()) return "手动 " + samples.size() + "/2 点";
        if (!auto) return "手动";
        if (!Double.isFinite(distance)) return "无定位，保持";
        if (distance < samples.firstKey()) return "过近，取近端";
        if (distance > samples.lastKey()) return "过远，取远端";
        return "自动";
    }

    public String coverage() {
        if (!ready()) return status(true);
        return String.format("%d 组 %.2f–%.2f 格", samples.size(),
                samples.firstKey() / 24, samples.lastKey() / 24);
    }

    public double tiles() { return distance / 24; }
    public double trim() { return trim; }
}
