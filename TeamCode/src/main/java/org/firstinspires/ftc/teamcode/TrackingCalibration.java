package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;

/*
 * Measures the two numbers in DriveCalibration on the real robot, so the dashboard's live
 * location (and the autos' driving) match where the robot really goes.
 *
 * You need: a tape measure, and a mark on the floor (a tile seam works). Use a long distance:
 * the longer the test, the smaller the error. 48 in (2 tiles) is the default.
 *
 * 1. FORWARD: line the robot up on the mark, press A. Drive straight forward exactly the test
 *    distance (D-pad UP drives slowly, or push it by hand: the motors float). Press X.
 * 2. STRAFE: line it up again, press A. Strafe sideways exactly the test distance
 *    (D-pad LEFT/RIGHT, or push). Press B.
 * 3. CHECK: line it up again, press A. Drive anywhere with the sticks (turns too), then bring it
 *    back to the same mark facing the same way. "Tracking error" is how far the tracking thinks
 *    it is from the mark: a few inches after a long drive is good.
 *    The check already uses the new numbers from steps 1 and 2.
 * 4. Put the numbers it shows into DriveCalibration.java and deploy again.
 *
 * Bumpers change the test distance. The dashboard shows the robot live while you do this.
 */
@TeleOp(name = "Tracking Calibration", group = "Test")
public class TrackingCalibration extends LinearOpMode {

    private static final double SLOW_POWER = 0.25;
    private static final double STICK_POWER = 0.5;
    // Where the "mark" is drawn on the dashboard: mid-field, facing the far wall
    private static final double[] MARK = {72, 72, 0};

    private DcMotor lf, rf, lr, rr;

    @Override
    public void runOpMode() {
        lf = hardwareMap.get(DcMotor.class, "front_left");
        rf = hardwareMap.get(DcMotor.class, "front_right");
        lr = hardwareMap.get(DcMotor.class, "back_left");
        rr = hardwareMap.get(DcMotor.class, "back_right");
        // Same as driver.java and AutoBase
        rf.setDirection(DcMotor.Direction.REVERSE);
        rr.setDirection(DcMotor.Direction.REVERSE);
        for (DcMotor m : new DcMotor[]{lf, rf, lr, rr}) {
            m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);   // easy to push by hand
        }

        IMU imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                RevHubOrientationOnRobot.UsbFacingDirection.UP)));
        imu.resetYaw();

        BeeOdometry odometry = new BeeOdometry(hardwareMap, MARK);
        BeeDashboard.startLog("TrackingCalibration");

        double testInches = 48;
        double measuredTicksPerInch = Double.NaN;
        double measuredStrafeEfficiency = Double.NaN;
        String lastResult = "Line up on the mark and press A to start.";

        int zeroLf = lf.getCurrentPosition(), zeroRf = rf.getCurrentPosition();
        int zeroLr = lr.getCurrentPosition(), zeroRr = rr.getCurrentPosition();
        boolean aWas = false, xWas = false, bWas = false, lbWas = false, rbWas = false;

        telemetry.addLine("Tracking Calibration: press START. Instructions are at the top of TrackingCalibration.java.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            // ---- Driving: D-pad = slow and straight, sticks = normal ----
            // Same signs as driver.java: the robot's real front is the motors' back.
            double y, x, turn;
            if (gamepad1.dpad_up || gamepad1.dpad_down || gamepad1.dpad_left || gamepad1.dpad_right) {
                y = gamepad1.dpad_up ? -SLOW_POWER : gamepad1.dpad_down ? SLOW_POWER : 0;
                x = gamepad1.dpad_right ? -SLOW_POWER : gamepad1.dpad_left ? SLOW_POWER : 0;
                turn = 0;
            } else {
                y = deadzone(gamepad1.left_stick_y) * STICK_POWER;
                x = -deadzone(gamepad1.left_stick_x) * STICK_POWER;
                turn = deadzone(gamepad1.right_stick_x) * STICK_POWER * 0.6;
            }
            double fl = y + x + turn, bl = y - x + turn, fr = y - x - turn, br = y + x - turn;
            double max = Math.max(1, Math.max(Math.max(Math.abs(fl), Math.abs(fr)), Math.max(Math.abs(bl), Math.abs(br))));
            lf.setPower(fl / max);
            lr.setPower(bl / max);
            rf.setPower(fr / max);
            rr.setPower(br / max);

            // ---- Buttons ----
            if (gamepad1.right_bumper && !rbWas) testInches = Math.min(120, testInches + 12);
            if (gamepad1.left_bumper && !lbWas) testInches = Math.max(12, testInches - 12);
            rbWas = gamepad1.right_bumper;
            lbWas = gamepad1.left_bumper;

            // Encoder counts since A, same math as AutoBase / BeeOdometry
            double dLf = lf.getCurrentPosition() - zeroLf, dRf = rf.getCurrentPosition() - zeroRf;
            double dLr = lr.getCurrentPosition() - zeroLr, dRr = rr.getCurrentPosition() - zeroRr;
            double forwardTicks = -(dLf + dRf + dLr + dRr) / 4.0;   // minus: DRIVE_REVERSED
            double strafeTicks = -(dLf - dRf - dLr + dRr) / 4.0;

            if (gamepad1.a && !aWas) {
                zeroLf = lf.getCurrentPosition(); zeroRf = rf.getCurrentPosition();
                zeroLr = lr.getCurrentPosition(); zeroRr = rr.getCurrentPosition();
                odometry.setPose(MARK);
                BeeDashboard.reset();
                lastResult = "Zeroed on the mark. Now drive the test (forward / strafe / loop).";
            }
            if (gamepad1.x && !xWas) {
                if (Math.abs(forwardTicks) / DriveCalibration.TICKS_PER_INCH < testInches / 2) {
                    lastResult = "FORWARD not saved: drive the full test distance after pressing A.";
                } else {
                    measuredTicksPerInch = Math.abs(forwardTicks) / testInches;
                    odometry.ticksPerInch = measuredTicksPerInch;
                    lastResult = String.format("FORWARD saved: TICKS_PER_INCH = %.2f", measuredTicksPerInch);
                }
            }
            if (gamepad1.b && !bWas) {
                double tpi = Double.isNaN(measuredTicksPerInch) ? DriveCalibration.TICKS_PER_INCH : measuredTicksPerInch;
                double counted = Math.abs(strafeTicks) / tpi;
                if (counted < testInches / 2) {
                    lastResult = "STRAFE not saved: strafe the full test distance after pressing A.";
                } else {
                    measuredStrafeEfficiency = testInches / counted;
                    odometry.strafeEfficiency = measuredStrafeEfficiency;
                    lastResult = String.format("STRAFE saved: STRAFE_EFFICIENCY = %.3f", measuredStrafeEfficiency);
                }
            }
            aWas = gamepad1.a;
            xWas = gamepad1.x;
            bWas = gamepad1.b;

            odometry.update(false);
            double errX = odometry.x - MARK[0], errY = odometry.y - MARK[1];
            double errHeading = odometry.heading - MARK[2];

            // ---- Telemetry ----
            double tpiNow = odometry.ticksPerInch;
            telemetry.addLine(lastResult);
            telemetry.addLine("A = zero on mark   X = save forward   B = save strafe   bumpers = distance");
            telemetry.addData("Test distance", "%.0f in (%.1f tiles)", testInches, testInches / 24);
            telemetry.addData("Since A: forward", "%.1f in", forwardTicks / tpiNow);
            telemetry.addData("Since A: strafe", "%.1f in (right +)", strafeTicks / tpiNow * odometry.strafeEfficiency);
            telemetry.addData("Tracking error from mark", "%.1f in  (x %+.1f, y %+.1f), heading %+.0f",
                    Math.hypot(errX, errY), errX, errY, errHeading);
            telemetry.addLine();
            telemetry.addLine("Put in DriveCalibration.java:");
            telemetry.addData("  TICKS_PER_INCH", Double.isNaN(measuredTicksPerInch)
                    ? String.format("%.2f (not measured yet)", DriveCalibration.TICKS_PER_INCH)
                    : String.format("%.2f  (was %.2f)", measuredTicksPerInch, DriveCalibration.TICKS_PER_INCH));
            telemetry.addData("  STRAFE_EFFICIENCY", Double.isNaN(measuredStrafeEfficiency)
                    ? String.format("%.3f (not measured yet)", DriveCalibration.STRAFE_EFFICIENCY)
                    : String.format("%.3f  (was %.3f)", measuredStrafeEfficiency, DriveCalibration.STRAFE_EFFICIENCY));
            telemetry.update();

            BeeDashboard.send("CALIBRATION", odometry.x, odometry.y, odometry.heading,
                    String.format("err %.1f in", Math.hypot(errX, errY)));
        }
    }

    private static double deadzone(double stick) {
        return Math.abs(stick) < 0.1 ? 0 : stick;
    }
}
