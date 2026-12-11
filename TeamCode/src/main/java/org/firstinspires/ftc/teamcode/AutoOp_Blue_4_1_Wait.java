package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

// Blue, starting at tile (4, 1) on the bottom row, facing the hive. Watches for the blue hive's
// AprilTag (AutoBase.waitRoute):
//   - tag seen: shoots from where it starts right away (AutoSettings.WAIT_SHOOT_WHEN_TAG_SEEN),
//     then parks in the loading zone at AutoSettings.WAIT_PARK_COL / WAIT_PARK_ROW.
//   - no camera configured: shoots at AutoSettings.WAIT_DEADLINE_MS (15 s), then parks.
//   - tag NOT seen by the deadline: goes under the hive and takes the side shot from
//     (4.7, 5) turned 40 (AutoSettings.SIDE_SHOT_*). No time to park after.
// Every number is in AutoSettings.java.
//
// Place the robot with its shooter end toward the hive: that is heading 180 (startHeadingDeg
// below), so the robot never has to turn.
@Autonomous(name = "AutoOp Blue (4,1) Wait 15s", group = "Linear OpMode")
public class AutoOp_Blue_4_1_Wait extends AutoBase {

    @Override protected double startCol() { return 4; }
    @Override protected double startRow() { return 1; }
    @Override protected boolean isRed() { return false; }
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
