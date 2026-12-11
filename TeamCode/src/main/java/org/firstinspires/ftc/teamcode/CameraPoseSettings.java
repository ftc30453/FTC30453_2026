package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;

/*
 * Settings for "Camera Pose Finder" (CameraPoseFinder.java), editable live from the dashboard's
 * Configuration panel ("CameraPoseSettings").
 *
 * PART 1 - where you put the robot (measure with a tape measure, in inches):
 *
 *     hive tag cluster (4 tags in a row)          seen from above:
 *     [30][31][32][33]   <- tag row center                [tags]
 *            |                                              |  ROBOT_DISTANCE_IN
 *            | ROBOT_DISTANCE_IN (floor, straight out)      |
 *            v                                          [ robot ]  <- shooter end toward the tags
 *         robot center   (+ ROBOT_SIDEWAYS_IN if it's off to the right, as you look at the tags)
 *
 *   ROBOT_DISTANCE_IN  floor distance from the tags' face straight out to the robot's CENTER
 *   ROBOT_SIDEWAYS_IN  how far the robot center is to the RIGHT of the middle of the tag row, as
 *                      you stand behind the robot looking at the tags (left = negative). 0 = centered.
 *   TAG_HEIGHT_IN      floor to the middle of the tag row (the center of the 4 tags)
 *   BACK_TO_TAGS       true = the robot's back (shooter + camera end) faces the tags, square on.
 *                      false = its front faces them.
 *   The robot must be square to the tags (its sides at right angles to the tag row).
 *
 * PART 2 - the answer: the finder shows six numbers. Copy them here so the code that sets up the
 * camera (setCameraPose) can use them. They are in the SDK's robot axes: x = right, y = forward,
 * z = up from the floor, measured from the robot's center; yaw 0 = camera faces forward,
 * 180 = faces backward; pitch -90 = camera level; roll 0 = upright.
 */
@Config
public class CameraPoseSettings {
    // ---- Part 1: where the robot is ----
    public static double ROBOT_DISTANCE_IN = 48;
    public static double ROBOT_SIDEWAYS_IN = 0;
    public static double TAG_HEIGHT_IN = 20;
    public static boolean BACK_TO_TAGS = true;

    // Only use frames that found at least this many percent of the cluster's 4 tags
    public static int MIN_PERCENT_OF_CLUSTER = 50;

    // ---- Part 2: the camera on the robot (paste the finder's answer here) ----
    public static double CAMERA_X_IN = 0;        // right +
    public static double CAMERA_Y_IN = -8;       // forward + (the camera is at the back: negative)
    public static double CAMERA_Z_IN = 10;       // height of the lens above the floor
    public static double CAMERA_YAW_DEG = 180;   // faces backward
    public static double CAMERA_PITCH_DEG = -90; // level
    public static double CAMERA_ROLL_DEG = 0;    // upright
}
