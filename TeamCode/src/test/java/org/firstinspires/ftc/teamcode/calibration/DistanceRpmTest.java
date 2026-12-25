//package org.firstinspires.ftc.teamcode.calibration;
//
//import static org.firstinspires.ftc.teamcode.RobotConstants.*;
//
///** 本机运行 main，无需连接机器人。 */
//public class DistanceRpmTest {
//    private static final int[][] DATA = {
//        {560,5450,5000}, {460,4850,4400}, {550,0,0}, {260,5000,4600}, {360,4800,4400}
//    };
//
//    private static void check(boolean ok) {
//        if (!ok) throw new AssertionError();
//    }
//
//    private static double at(DistanceRpm table, int id) {
//        return table.update(true, true, DistanceRpm.tileX(id), DistanceRpm.tileY(id),
//                0, AIM_TARGET_Y_LOW, 0, 0);
//    }
//
//    public static void main(String[] args) {
//        for (boolean big : new boolean[]{true,false}) {
//            DistanceRpm t = new DistanceRpm(big, DATA);
//            int near = big ? 4800 : 4400, mid = big ? 4925 : 4500, far = big ? 5450 : 5000;
//            check(t.ready());
//            check(at(t,350) == near && t.status(true).contains("过近"));
//            check(at(t,360) == near);
//            check(Math.abs(at(t,260) - mid) < 10);
//            t.reset();
//            check(Math.abs(at(t,460) - mid) < 10);
//            double interpolated = at(t,550);
//            check(interpolated > mid && interpolated < far);
//            check(at(t,560) == far);
//            check(at(t,660) == far && t.status(true).contains("过远"));
//            check(t.update(true,true,60,58,0,58,far,50) == near+50);
//            check(t.update(true,false,0,0,0,58,near+50,0) == near+50);
//            check(!new DistanceRpm(big,new int[][]{DATA[1],DATA[3]}).ready());
//            DistanceRpm live = new DistanceRpm(big,TILE_RPM);
//            System.out.println(live.coverage());
//            for (int[] row : TILE_RPM) {
//                live.reset();
//                System.out.printf("%d %.1f %s%n",row[0],at(live,row[0]),live.status(true));
//            }
//        }
//    }
//}
