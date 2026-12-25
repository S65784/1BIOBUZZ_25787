//package org.firstinspires.ftc.teamcode.common;
//
//import static org.firstinspires.ftc.teamcode.RobotConstants.*;
//
///** 可直接在本机运行 main，无需 FTC 硬件或 Android。 */
//public final class GimbalGeometryTest {
//    private static void near(double expected, double actual) {
//        if (!(Math.abs(expected - actual) < 1e-8)) {
//            throw new AssertionError("expected " + expected + ", got " + actual);
//        }
//    }
//
//    public static void main(String[] args) {
//        // 目标在车尾方向一英寸，转轴向前一英寸，轴到目标应为两英寸。
//        near(2, new GimbalGeometry(-1, 0, 0, 25.4, 0).distanceIn());
//        near(45, new GimbalGeometry(-1, 0, 0, 0, 25.4).aimDeg());
//        near(-45, new GimbalGeometry(-1, 0, 0, 0, -25.4).aimDeg());
//
//        for (int h = 0; h <= 90; h++) {
//            double big = new GimbalGeometry(-48, 0, h, 8.5, 0).aimDeg();
//            double small = new GimbalGeometry(-48, 0, h, -10, 0).aimDeg();
//            near(-big, new GimbalGeometry(-48, 0, -h, 8.5, 0).aimDeg());
//            near(-small, new GimbalGeometry(-48, 0, -h, -10, 0).aimDeg());
//            if (h > 0 && !(big < h && h < small)) throw new AssertionError("heading " + h);
//        }
//
//        // 用独立的场地坐标正向投影，验证两路射线都经过同一目标。
//        for (int h = -180; h <= 180; h++) {
//            project(h, BIG_FORWARD_MM, BIG_RIGHT_MM);
//            project(h, SMALL_FORWARD_MM, SMALL_RIGHT_MM);
//            project(h, 35, -64);
//        }
//    }
//
//    private static void project(int heading, double forwardMm, double rightMm) {
//        double h = Math.toRadians(heading);
//        double x = forwardMm * Math.cos(h) + rightMm * Math.sin(h);
//        double y = forwardMm * Math.sin(h) - rightMm * Math.cos(h);
//        GimbalGeometry g = new GimbalGeometry(-36, 21, heading, forwardMm, rightMm);
//        double ray = Math.toRadians(heading + 180 - g.aimDeg());
//        near(-36 * 25.4, x + g.distanceIn() * 25.4 * Math.cos(ray));
//        near(21 * 25.4, y + g.distanceIn() * 25.4 * Math.sin(ray));
//    }
//}
