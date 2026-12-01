package org.firstinspires.ftc.teamcode;



import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.Telemetry;
public class driver {
    private final Telemetry telemetry;
    // Mecanum drive motors
    private final DcMotorEx frontLeft;
    private final DcMotorEx frontRight;
    private final DcMotorEx backLeft;
    private final DcMotorEx backRight;
    private static final double TICKS_PER_REV = 537.7;
    // goBILDA 312 rpm drive motors: full speed in encoder ticks per second
    private static final double MAX_TICKS_PER_SEC = TICKS_PER_REV * 312 / 60.0;
    // IMU for field-centric driving
    private final IMU imu;
    // Camera: Back records. Hold-A AprilTag aiming is commented out in drive().
    private final TagAimer aimer;
    // Press Start to switch between robot view and field view. Starts in field view.
    private boolean fieldCentric = true;
    private boolean viewButtonWasDown = false;
    // Set to true if, in field view, the robot drives the wrong way after it has turned
    private static final boolean FIELD_HEADING_REVERSED = false;
    // Sticks closer to the middle than this count as centered, so a stick that doesn't spring
    // all the way back (stick drift) can't creep the robot. Raise it if the robot still creeps.
    private static final double STICK_DEADZONE = 0.1;
    // Turning speed with the right stick all the way over (1.0 = full speed). Lower = slower turning.
    private static final double TURN_SPEED = 0.6;
    private long lastLoopTime = System.nanoTime();
    private double loopHz = 0;
    private double loopMs = 0;
    public driver(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;


        // Hardware mapping
        frontLeft = hardwareMap.get(DcMotorEx.class, "front_left");
        frontRight = hardwareMap.get(DcMotorEx.class, "front_right");
        backLeft = hardwareMap.get(DcMotorEx.class, "back_left");
        backRight = hardwareMap.get(DcMotorEx.class, "back_right");
        frontRight.setDirection(DcMotorEx.Direction.REVERSE);
        backRight.setDirection(DcMotorEx.Direction.REVERSE);
//        frontLeft.setDirection(DcMotorEx.Direction.REVERSE);
//        backLeft.setDirection(DcMotorEx.Direction.REVERSE);
        // Reverse right side motors so all wheels move
        // forward when given positive power
        frontLeft.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        frontRight.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        backLeft.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        backRight.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);

        // Get built-in IMU from the Control Hub
        imu = hardwareMap.get(IMU.class, "imu");

        // Tell the IMU how the Control Hub is mounted
        // Change these if your hub is mounted differently
        IMU.Parameters parameters = new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                        RevHubOrientationOnRobot.UsbFacingDirection.UP
                )
        );

        imu.initialize(parameters);

        aimer = new TagAimer(hardwareMap);

        // Live position for the dashboard (starts where the last auto ended)
        odometry = new BeeOdometry(hardwareMap);
        BeeDashboard.startLog("Teleop");   // new match log file for this teleop
    }

    // Where the robot is, from the wheel encoders and IMU (shown on telemetry and the dashboard)
    private final BeeOdometry odometry;

    public void drive(Gamepad gamepad) {
        long currentLoopTime = System.nanoTime();

        loopMs = (currentLoopTime - lastLoopTime) / 1_000_000.0;
        loopHz = 1000.0 / loopMs;

        lastLoopTime = currentLoopTime;

        // =====================================
        // IMU RESET
        // Press Y to reset heading.
        // Do this before a match when the robot
        // is facing away from the driver station.
        // =====================================

        if (gamepad.y) {
            imu.resetYaw();
        }

        // =====================================
        // VIEW TOGGLE
        // Press Start to switch between
        // robot view (stick forward = robot's front)
        // and field view (stick forward = away from driver station).
        // Field view needs Y pressed once with the robot facing away from you.
        // =====================================

        if (gamepad.start && !viewButtonWasDown) {
            fieldCentric = !fieldCentric;
        }
        viewButtonWasDown = gamepad.start;
        telemetry.addData("View", fieldCentric ? "FIELD (Start = robot view)" : "ROBOT (Start = field view)");

        // Press Back to start or stop recording the camera
        aimer.updateRecording(gamepad.back);
        if (aimer.hasCamera()) {
            telemetry.addData("Camera recording", aimer.isRecording()
                    ? "ON, " + aimer.recordedFrames() + " frames" : "off (Back = start)");
        }

        // =====================================
        // DRIVER INPUT VARIABLES
        // y  = forward/backward
        // x  = strafe left/right
        // rx = rotate
        // =====================================

        double y;
        double x;
        double rx;

        // =====================================
        // DPAD PRECISION MODE
        // Field-centric movement at 50% speed
        // Overrides joystick controls
        // =====================================

        if (gamepad.dpad_up) {

            // Move away from driver station
            y = -0.5;
            x = 0;
            rx = 0;

        } else if (gamepad.dpad_down) {

            // Move toward driver station
            y = 0.5;
            x = 0;
            rx = 0;

        } else if (gamepad.dpad_left) {

            // Move left on the field
            y = 0;
            x = 0.5;
            rx = 0;

        } else if (gamepad.dpad_right) {

            // Move right on the field
            y = 0;
            x = -0.5;
            rx = 0;

        } else {

            // Normal joystick driving

            // Negative because FTC stick Y is backwards
            y = deadzone(gamepad.left_stick_y);
            x = -deadzone(gamepad.left_stick_x);


            // Right stick X rotates
            rx = deadzone(gamepad.right_stick_x) * TURN_SPEED;

            // AprilTag aiming is turned off: remove the // on the lines below to turn it back on.
//            // Hold A to turn toward the hive's AprilTag. The left stick still drives.
//            if (gamepad.a && (aimer.canAim(true) || aimer.canAim(false))) {
//                Double bearing = aimer.bearingToEitherHive();
//                if (bearing != null) {
//                    rx = aimer.turnPower(bearing);
//                }
//                telemetry.addData("Aim", bearing != null ? "tag in view" : "no hive tag in view");
//            }
        }

        // =====================================
        // GET ROBOT HEADING FROM IMU
        // Heading is measured in radians
        // =====================================

        double heading =
                imu.getRobotYawPitchRollAngles()
                        .getYaw(AngleUnit.RADIANS);
        if (FIELD_HEADING_REVERSED) {
            heading = -heading;
        }

        telemetry.addData("Heading", heading);
        // =====================================
        // FIELD-CENTRIC TRANSFORMATION
        //
        // Converts joystick direction from
        // field coordinates to robot coordinates.
        //
        // Example:
        // Robot facing right:
        // Stick forward still moves away from
        // driver station.
        // =====================================

        double rotX =
                x * Math.cos(-heading)
                        - y * Math.sin(-heading);

        double rotY =
                x * Math.sin(-heading)
                        + y * Math.cos(-heading);

        // =====================================
        // Mecanum DRIVE EQUATIONS
        //
        // Combines:
        // Forward/Backward
        // Strafing
        // Rotation
        // =====================================

//        double frontLeftPower  = rotY + rotX + rx;
//        double backLeftPower   = rotY - rotX + rx;
//        double frontRightPower = rotY - rotX - rx;
//        double backRightPower  = rotY + rotX - rx;

        // Field view drives with the turned stick, robot view with the stick as it is
        if (fieldCentric) {
            x = rotX;
            y = rotY;
        }

        double frontLeftPower  = y + x + rx;
        double backLeftPower   = y - x + rx;
        double frontRightPower = y - x - rx;
        double backRightPower  = y + x - rx;
        // =====================================
        // NORMALIZATION
        //
        // Keeps motor powers between
        // -1 and +1
        // =====================================

        double max = Math.max(
                Math.max(
                        Math.abs(frontLeftPower),
                        Math.abs(frontRightPower)),
                Math.max(
                        Math.abs(backLeftPower),
                        Math.abs(backRightPower))
        );

        if (max > 1.0) {
            frontLeftPower /= max;
            frontRightPower /= max;
            backLeftPower /= max;
            backRightPower /= max;
        }

        // =====================================
        // SEND POWER TO MOTORS
        // =====================================
        frontLeft.setPower(frontLeftPower);
        frontRight.setPower(frontRightPower);
        backLeft.setPower(backLeftPower);
        backRight.setPower(backRightPower);
        // Real wheel speeds from the encoders, on the same -1..1 scale as motor power
        // (1 = full speed), so they read like the power numbers did. Two lines: front and back.
        telemetry.addData("Front speed", "FL %+.2f   FR %+.2f",
                realSpeed(frontLeft), realSpeed(frontRight));
        telemetry.addData("Back speed", "BL %+.2f   BR %+.2f",
                realSpeed(backLeft), realSpeed(backRight));

// Driver inputs
        telemetry.addData("Joystick Y", y);
        telemetry.addData("Joystick X", x);
        telemetry.addData("Turn", rx);

// Field-centric diagnostics
        telemetry.addData("Heading (deg)", Math.toDegrees(heading));
        telemetry.addData("RotX", rotX);
        telemetry.addData("RotY", rotY);
        //loop speed read
        telemetry.addData("Loop Time ms", loopMs);
        telemetry.addData("Loop Rate Hz", loopHz);

        // Live location: Driver Station line, plus the field drawing on the dashboard
        odometry.update(gamepad.y);
        telemetry.addData("Location", "col %.2f  row %.2f  heading %.0f%s",
                odometry.col(), odometry.row(), odometry.heading,
                odometry.startedFromAuto ? "" : " (start guessed: run an auto first)");
        BeeDashboard.send("TELEOP", odometry.x, odometry.y, odometry.heading, null);

        // No telemetry.update() here: the teleop calls it once per loop, after the shooter has
        // added its lines too. Updating here as well made the screen flip between the two.
    }

    // A wheel's real speed as a fraction of full speed (-1..1), like motor power
    private static double realSpeed(DcMotorEx motor) {
        return motor.getVelocity() / MAX_TICKS_PER_SEC;
    }

    // 0 inside STICK_DEADZONE, so stick drift doesn't move the robot
    private static double deadzone(double stick) {
        return Math.abs(stick) < STICK_DEADZONE ? 0 : stick;
    }
}