package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

// Red, starting at tile (3, 1) like AutoOp_Red_3_1: AutoOp_Blue_4_6_ShootPark turned 180 degrees.
// Shoots the preloaded balls once, picks up the balls at (1, 1), then parks at (1.25, 4.25).
// No second shot.
@Autonomous(name = "AutoOp Red (3,1) Shoot + Park", group = "Linear OpMode")
public class AutoOp_Red_3_1_ShootPark extends AutoBase {

    // Blue coordinates; on red (4, 6) becomes (3, 1)
    @Override protected double startCol() { return 4; }
    @Override protected double startRow() { return 6; }
    @Override protected boolean isRed() { return true; }

    @Override
    protected void runRoute() {
        AutoOp_Blue_4_6_ShootPark.shootOnceAndPark(this);
    }
}
