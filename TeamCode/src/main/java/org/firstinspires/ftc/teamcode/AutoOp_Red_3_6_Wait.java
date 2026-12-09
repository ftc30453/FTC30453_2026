package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

// Red, starting at tile (3, 6) on the top row: AutoOp_Blue_4_1_Wait turned 180 degrees.
// Watches for the red hive's AprilTag (AutoBase.waitRoute):
//   - tag seen: shoots from where it starts right away (AutoSettings.WAIT_SHOOT_WHEN_TAG_SEEN),
//     then parks in the red loading zone (AutoSettings.WAIT_PARK_COL / WAIT_PARK_ROW, turned 180).
//   - no camera configured: shoots at AutoSettings.WAIT_DEADLINE_MS (15 s), then parks.
//   - tag NOT seen by the deadline: goes under the hive and takes the side shot
//     (AutoSettings.SIDE_SHOT_*, turned 180 on red). No time to park after.
// Every number is in AutoSettings.java.
@Autonomous(name = "AutoOp Red (3,6) Wait 15s", group = "Linear OpMode")
public class AutoOp_Red_3_6_Wait extends AutoBase {

    // Blue coordinates; on red (4, 1) becomes (3, 6)
    @Override protected double startCol() { return 4; }
    @Override protected double startRow() { return 1; }
    @Override protected boolean isRed() { return true; }
    // Shooter toward the hive, same as the blue Wait auto (on red this becomes 0)
    @Override protected double startHeadingDeg() { return 180; }
    @Override protected long feedPauseMs() { return AutoSettings.WAIT_BALL_GAP_MS; }
    @Override protected boolean usesTagCamera() { return true; }
    // Its own park spot
    @Override protected double parkCol() { return AutoSettings.WAIT_PARK_COL; }
    @Override protected double parkRow() { return AutoSettings.WAIT_PARK_ROW; }

    @Override
    protected void runRoute() {
        waitRoute();
    }
}
