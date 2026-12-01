package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;


import java.util.List;

/*
 * Sets up AprilTag aiming. The motors stay off unless A is held.
 *
 *   Point the camera at a hive: the screen lists what it sees. The hive's tags come as clusters
 *   ("RED SCORING", "BLUE AUDIENCE"...), other tags by ID. "Red / Blue hive seen" is what the
 *   autos use to decide whether the tag was seen.
 *   Hold A with a tag off to one side: the robot must turn to bring it to the middle, and stop.
 *   If it turns away from the tag, set AIM_TURN_REVERSED = true in TagAimer.
 */
@TeleOp(name = "AprilTag Test", group = "Test")
public class AprilTagTest extends LinearOpMode {

    @Override
    public void runOpMode() {

        DcMotor lf = hardwareMap.get(DcMotor.class, "front_left");
        DcMotor rf = hardwareMap.get(DcMotor.class, "front_right");
        DcMotor lr = hardwareMap.get(DcMotor.class, "back_left");
        DcMotor rr = hardwareMap.get(DcMotor.class, "back_right");

        // Same directions as AutoBase
        rf.setDirection(DcMotor.Direction.REVERSE);
        rr.setDirection(DcMotor.Direction.REVERSE);

        TagAimer aimer = new TagAimer(hardwareMap);

        telemetry.addLine(aimer.hasCamera() ? "Camera found. Press START."
                : "No camera: add \"Webcam 1\" to the Robot Controller configuration.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            // Hive tags show up as clusters (e.g. "BLUE AUDIENCE cluster"), other tags as single IDs
            List<TagAimer.Sighting> seen = aimer.sightings();
            TagAimer.Sighting closest = null;

            telemetry.addLine("Hold A = turn toward what's closest to center");
            telemetry.addData("Camera", aimer.hasCamera() ? "found" : "NOT FOUND");
            telemetry.addData("In view", seen.size());

            for (TagAimer.Sighting s : seen) {
                telemetry.addData("  " + s.label, "%.1f deg %s%s", s.bearing, s.bearing > 0 ? "left" : "right",
                        s.red ? "  (red hive)" : s.blue ? "  (blue hive)" : "");
                if (closest == null || Math.abs(s.bearing) < Math.abs(closest.bearing)) {
                    closest = s;
                }
            }
            telemetry.addData("Red hive seen", aimer.bearingToHive(true) != null);
            telemetry.addData("Blue hive seen", aimer.bearingToHive(false) != null);

            double turn = 0;
            if (gamepad1.a && closest != null) {
                turn = aimer.turnPower(closest.bearing);
            }
            lf.setPower(turn);
            lr.setPower(turn);
            rf.setPower(-turn);
            rr.setPower(-turn);

            telemetry.addData("Turn power", "%.2f", turn);
            telemetry.update();

            idle();
        }
    }
}
