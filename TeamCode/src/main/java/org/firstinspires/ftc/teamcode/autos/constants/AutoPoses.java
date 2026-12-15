package org.firstinspires.ftc.teamcode.autos.constants;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

/** Autonomous waypoints in Pedro field coordinates, with headings specified in degrees. */
public final class AutoPoses {
    private static final PoseFactory poseFactory = PoseFactory.degrees();

    // Blue shooting and Garden
    public static final Pose Start_Pose_Close = poseFactory.of(85, 7.5,90);
    public static final Pose Start_Pose_Far = poseFactory.of(89.5, 136.5, -90);
    public static final Pose BLUE_SHOT_A = poseFactory.of(89.5, 123, -90);
    public static final Pose BLUE_GARDEN_START = poseFactory.of(105, 135, 20);
    public static final Pose BLUE_GARDEN_END = poseFactory.of(132, 135, 20);
    public static final Pose BLUE_GARDEN_END1 = poseFactory.of(134, 136, 0);

    public static final Pose BLUE_GARDEN_TO_B_VIA_1 = poseFactory.of(114, 118, 0);
    public static final Pose BLUE_GARDEN_TO_B_VIA_2 = poseFactory.of(114, 40, 90);
    public static final Pose BLUE_GARDEN_TO_B_VIA_3 = poseFactory.of(96, 30, 90);
    public static final Pose BLUE_SHOT_B = poseFactory.of(89.5, 25, 90);
    public static final Pose BLUE_LIMELIGHT_SHOT_A_APPROACH = poseFactory.of(89.5, 130, -90);
    public static final Pose BLUE_HIVE_CROSSING = poseFactory.of(72, 28, -90);
    public static final Pose BLUE_FAR_SHOT_A_APPROACH = poseFactory.of(89.5, 118, -90);

    // Blue Flowers and Loading Zone
    public static final Pose BLUE_BOTTOM_FLOWER_TURN = poseFactory.of(84, 28, 90);
    public static final Pose BLUE_BOTTOM_FLOWER_APPROACH = poseFactory.of(95, 30, -90);
    // y from 18 to 30
    public static final Pose BLUE_BOTTOM_FLOWER_PICKUP = poseFactory.of(95, 17, -90);
    public static final Pose BLUE_BOTTOM_FLOWER_RETREAT = poseFactory.of(95, 24, -90);
    public static final Pose BLUE_LOADING_ZONE = poseFactory.of(133, 46, 90);
    public static final Pose BLUE_LOADING_VIA = poseFactory.of(114, 36, 90);
    public static final Pose BLUE_FAR_LOADING_ZONE = poseFactory.of(133, 44, 90);
    public static final Pose BLUE_EAST_FLOWER_APPROACH = poseFactory.of(114, 96, 0);
    public static final Pose BLUE_EAST_FLOWER_PICKUP = poseFactory.of(126, 96, 0);

    // Red counterparts use the same routes rotated 180 degrees about field center.
    public static final Pose START_POSE_CLOSE_RED = rotateToRed(Start_Pose_Close);
    public static final Pose START_POSE_FAR_RED = rotateToRed(Start_Pose_Far);
    public static final Pose RED_SHOT_A = rotateToRed(BLUE_SHOT_A);
    public static final Pose RED_GARDEN_START = rotateToRed(BLUE_GARDEN_START);
    public static final Pose RED_GARDEN_END = rotateToRed(BLUE_GARDEN_END);
    public static final Pose RED_GARDEN_END1 = rotateToRed(BLUE_GARDEN_END1);
    public static final Pose RED_GARDEN_TO_B_VIA_1 = rotateToRed(BLUE_GARDEN_TO_B_VIA_1);
    public static final Pose RED_GARDEN_TO_B_VIA_2 = rotateToRed(BLUE_GARDEN_TO_B_VIA_2);
    public static final Pose RED_SHOT_B = rotateToRed(BLUE_SHOT_B);
    public static final Pose RED_LIMELIGHT_SHOT_A_APPROACH = rotateToRed(BLUE_LIMELIGHT_SHOT_A_APPROACH);
    public static final Pose RED_HIVE_CROSSING = rotateToRed(BLUE_HIVE_CROSSING);
    public static final Pose RED_FAR_SHOT_A_APPROACH = rotateToRed(BLUE_FAR_SHOT_A_APPROACH);
    public static final Pose RED_TOP_FLOWER_TURN = rotateToRed(BLUE_BOTTOM_FLOWER_TURN);
    public static final Pose RED_TOP_FLOWER_APPROACH = rotateToRed(BLUE_BOTTOM_FLOWER_APPROACH);
    public static final Pose RED_TOP_FLOWER_PICKUP = rotateToRed(BLUE_BOTTOM_FLOWER_PICKUP);
    public static final Pose RED_TOP_FLOWER_RETREAT = rotateToRed(BLUE_BOTTOM_FLOWER_RETREAT);
    public static final Pose RED_LOADING_ZONE = rotateToRed(BLUE_LOADING_ZONE);
    public static final Pose RED_LOADING_VIA = rotateToRed(BLUE_LOADING_VIA);
    public static final Pose RED_FAR_LOADING_ZONE = rotateToRed(BLUE_FAR_LOADING_ZONE);
    public static final Pose RED_WEST_FLOWER_APPROACH = rotateToRed(BLUE_EAST_FLOWER_APPROACH);
    public static final Pose RED_WEST_FLOWER_PICKUP = rotateToRed(BLUE_EAST_FLOWER_PICKUP);

    // Park and Preshoot paths
    public static final Pose PARK_BLUE_START = poseFactory.of(84, 7.5, 90);
    public static final Pose PARK_BLUE_END = poseFactory.of(130, 23.5, 180);
    public static final Pose PARK_BLUE_CONTROL = poseFactory.of(79, 34.5, 0);
    public static final Pose PARK_RED_START = poseFactory.of(60, 136.5, -90);
    public static final Pose PARK_RED_END = poseFactory.of(10.5, 120.5, 0);
    public static final Pose PARK_RED_CONTROL = poseFactory.of(63, 111, 0);
    public static final Pose PRESHOOT_BLUE_END = poseFactory.of(132, 52.5, 0);
    public static final Pose PRESHOOT_BLUE_CONTROL_1 = poseFactory.of(141.5, 129, 0);
    public static final Pose PRESHOOT_BLUE_CONTROL_2 = poseFactory.of(111.5, 58, 0);
    public static final Pose PRESHOOT_RED_START = poseFactory.of(54.5, 7.5, 90);
    public static final Pose PRESHOOT_RED_END = poseFactory.of(12, 91.5, 0);
    public static final Pose PRESHOOT_RED_CONTROL_1 = poseFactory.of(2.5, 15, 0);
    public static final Pose PRESHOOT_RED_CONTROL_2 = poseFactory.of(32.5, 86, 0);

    // Path test
    public static final Pose AUTO_TEST_START = poseFactory.of(31, 8, 90);
    public static final Pose AUTO_TEST_WAYPOINT = poseFactory.of(31, 24.5, 90);
    public static final Pose AUTO_TEST_END = poseFactory.of(10.5, 82.5, 109.4092);

    private static Pose rotateToRed(Pose bluePose) {
        return new Pose(144 - bluePose.x(), 144 - bluePose.y(),
                Math.IEEEremainder(bluePose.heading() + Math.PI, 2 * Math.PI));
    }

    private AutoPoses() {}
}
