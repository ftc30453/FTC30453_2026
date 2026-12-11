package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;

/*
 * Every number you'd want to tune in the autos, in one place.
 *
 * Two ways to change them:
 *   - Here in the code, then deploy (permanent).
 *   - Live from the dashboard (http://192.168.43.1:8080/dash): Configuration panel ->
 *     "AutoSettings". Takes effect the next time the auto uses it; goes back to the values here
 *     when the robot restarts, so copy good ones into this file.
 *
 * Positions are in blue coordinates (red autos turn them 180 degrees automatically):
 *   column 1-6 red side -> blue side, row 1-6 audience -> far wall (whole numbers = tile centers)
 * Headings are as the code counts them: 0 = facing the far wall (shooter, on the robot's back,
 * points at the audience / down into the hive from the top). The IMU reads turns backwards on
 * this robot, so a positive heading in code really turns the robot clockwise (see TURN_REVERSED).
 *
 * Shooter speeds are in encoder ticks per second (x 60 / 28 = rpm); see also shooter.java.
 */
@Config
public class AutoSettings {

    // ================= Shooting (every auto) =================
    // Feeder ("windmill") power while shooting. Teleop's feeder runs at full power.
    public static double FEEDER_POWER = 0.7;
    // How long one shot feeds; the first shot of a match feeds longer to empty the preload
    public static long FEED_MS = 3000;
    public static long FIRST_SHOT_FEED_MS = 6000;
    // The feeder runs in bursts: on FEED_PULSE_MS, off FEED_PAUSE_MS (the Wait autos use
    // WAIT_BALL_GAP_MS instead). Longer pause = balls come out more slowly.
    public static long FEED_PULSE_MS = 150;
    public static long FEED_PAUSE_MS = 150;
    // Wait at most this long for the shooter to reach its speed before feeding
    public static long SHOOTER_SPINUP_MS = 2000;
    // If a ball slowed the wheel and it isn't back at speed after this long, feed anyway
    public static long SPEED_WAIT_MAX_MS = 1000;
    // Prime: run the feeder nonstop at the start of a shot until the first ball reaches the wheel
    // (the wheel slows), then switch to bursts. Gets the first ball out ~1 s sooner.
    public static boolean PRIME_FEEDER = true;
    // ...but stop priming after this long even if no ball arrived
    public static long PRIME_MAX_MS = 1500;

    // ================= Wait autos (Blue 4,1 / Red 3,6) =================
    // true: spin the shooter up and shoot as soon as the camera sees our hive's AprilTag (the
    // shooter stays off until then; the robot is already in place).
    // false: always wait until WAIT_DEADLINE_MS before shooting.
    public static boolean WAIT_SHOOT_WHEN_TAG_SEEN = true;
    // By this time after Play: shoot from the start (tag seen, or no camera), or, if the camera
    // works but never saw the tag, go and take the side shot
    public static long WAIT_DEADLINE_MS = 15000;
    // When waiting for the deadline, start the shooter this much earlier so it is up to speed
    public static long WAIT_SPINUP_MS = 2000;
    // Gap between feeder bursts in the Wait autos (the other autos use FEED_PAUSE_MS)
    public static long WAIT_BALL_GAP_MS = 300;

    // Side shot (the Wait autos' shot when the tag isn't seen): under the hive up column 4, over to
    // (SIDE_SHOT_COL, SIDE_SHOT_ROW), turned to SIDE_SHOT_HEADING so the shooter points back at the
    // hive. From (4.7, 5) the hive is down and to the left; 40 aims the shooter about there.
    public static double SIDE_SHOT_COL = 4.7;
    public static double SIDE_SHOT_ROW = 5;
    public static double SIDE_SHOT_HEADING = 40;
    public static double SIDE_SHOT_SPEED = shooter.CLOSE_SHOT_SPEED;

    // ================= Full autos (Blue 4,6 / 5,6, Red 3,1 / 2,1): second shot =================
    // How long to look for the hive tag at the second shooting spot
    public static long TAG_LOOK_MS = 500;
    // Only go under the hive to shoot from the top if deciding before this (ms after Play)
    public static long OTHER_SIDE_LATEST_MS = 21000;
    // Stop feeding this long before auto ends at 30 s
    public static long AUTO_END_MARGIN_MS = 300;

    // ================= Park =================
    // PARK points need the robot at least partly in our LOADING ZONE (a 12 x 24 in strip against
    // the blue wall, rows ~1.5 to 2.5; column ~6 and up). Keep the column at 5.9 or less so the
    // robot's corners clear the wall while it turns.
    // Full autos
    public static double PARK_COL = 5.7;
    public static double PARK_ROW = 2.7;
    // Wait autos
    public static double WAIT_PARK_COL = 5.7;
    public static double WAIT_PARK_ROW = 1.8;
    // Which way it faces when parked: -90 points the shooter at our drivers
    public static double PARK_HEADING = -90;
    // The spot it drives through first, near the bottom shooting position
    public static double APPROACH_COL = 3.8;
    public static double APPROACH_ROW = 1.5;

    // ================= Recording =================
    // Record the camera during every auto (a picture every 0.5 s; pull_recordings.py copies them)
    public static boolean RECORD_AUTO = true;
}
