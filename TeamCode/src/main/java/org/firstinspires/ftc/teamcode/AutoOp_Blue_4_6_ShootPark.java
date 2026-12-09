package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

// Blue, starting at tile (4, 6) like AutoOp_Blue_4_6, placed the same way (shooter toward the hive).
// Shoots the preloaded balls once, picks up the balls at (6, 6), then parks at (5.75, 2.75)
// facing 90. No second shot. Settings (shooter power, feed time, driving) are in AutoBase.
@Autonomous(name = "AutoOp Blue (4,6) Shoot + Park", group = "Linear OpMode")
public class AutoOp_Blue_4_6_ShootPark extends AutoBase {

    @Override protected double startCol() { return 4; }
    @Override protected double startRow() { return 6; }
    @Override protected boolean isRed() { return false; }

    @Override
    protected void runRoute() {
        shootOnceAndPark(this);
    }

    // Shared with AutoOp_Red_3_1_ShootPark. Blue coordinates; AutoBase turns them for red.
    static void shootOnceAndPark(AutoBase auto) {
        // Spin up while settling on the start tile, then shoot the preload (twice the normal feed time)
        auto.startShooter();
        auto.goToTile(4, 6, 0);
        auto.shoot(AutoSettings.FIRST_SHOT_FEED_MS);

        // Intake, same as the full auto. The intake starts on the way, so it is already running
        // when the robot arrives 6 inches short of (6, 6). Then it creeps forward onto the balls
        // and intakes briefly. The intake keeps running for a bit once the robot drives away.
        auto.startIntake();
        auto.goToTile(6, 5.75, 0);
        auto.creepToTile(6, INTAKE_ROW, 0);
        auto.intake();
        auto.goToTile(5.6, 6, 0);

        // Down the right side, around the hive, same path as the full auto. Column 5.6 keeps the
        // robot clear of the post on the right wall.
        auto.passTile(5.6, 5, 0);


        // Park, same spot and final heading as the full auto
        auto.goToTile(5.75, 2.75, 0);
        // End with the shooter (robot's back) toward our drivers. The IMU reads turns backwards (see TURN_REVERSED), so in code -90 really faces the red side, shooter toward the blue drivers (mirrored on red).
        auto.goToTile(5.75, 2.75, -90);
    }
}
