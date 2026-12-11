package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/*
 * Field coordinates are TILES, matching the flowchart grid:
 *   column 1..6 left to right (red side to blue side),
 *   row    1..6 bottom to top (audience side to far wall).
 * A whole number is the CENTER of that tile, so (4, 6) is the center of column 4, top row.
 *
 * Heading in degrees: 0 = facing the far wall (up on the flowchart), 90 = facing left (red side),
 * 180 = facing the audience (down, toward the hive), -90 = facing right (blue side).
 *
 * The shared autonomous routine. Each start position is its own small OpMode file that extends this
 * class and says where the robot starts and which alliance it is on (AutoOp_Blue_4_6, AutoOp_Blue_5_6, AutoOp_Red_3_1, AutoOp_Red_2_1).
 * AutoOp_Blue_4_1_Wait also replaces the route with its own.
 * All the settings below live only here, so they are changed once for every start.
 *
 * The route is written for BLUE. On RED the field is the same turned 180 degrees, so every tile
 * (col, row) becomes (7 - col, 7 - row) and every heading turns 180 degrees.
 */
public abstract class AutoBase extends LinearOpMode {

    // Each start file fills these in. Start positions are in blue coordinates (see above):
    // the robot is placed there facing the hive (heading 180), or turned 180 degrees on red.
    protected abstract double startCol();
    protected abstract double startRow();
    protected abstract boolean isRed();

    // Which way the robot faces when placed, in blue coordinates. The main route starts facing 0.
    // A start file placed another way (the Wait autos face 180, shooter toward the hive) overrides
    // this, or odometry thinks the robot is turned around and drives the wrong way.
    protected double startHeadingDeg() { return 0; }

    // Blue route coordinates -> real field coordinates
    private double fieldCol(double col) {
        return isRed() ? 7 - col : col;
    }

    private double fieldRow(double row) {
        return isRed() ? 7 - row : row;
    }

    private double fieldHeading(double heading) {
        return isRed() ? (heading + 180) % 360 : heading;
    }

    private DcMotor lf, rf, lr, rr;
    private DcMotor intakemotor;
    private DcMotorEx shootmotor;
    private CRServo feeder, leftIntake, rightIntake;
    private IMU imu;

    private static final double TILE_INCHES = 24;

    // Robot pose (in inches from the bottom-left field corner, and degrees), set from the start
    // position when the OpMode runs
    private double startHeading;
    private double x;
    private double y;
    private double heading;

    // Previous encoder readings
    private double prevLf = 0;
    private double prevRf = 0;
    private double prevLr = 0;
    private double prevRr = 0;

    // Encoder ticks -> inches. Set in DriveCalibration (measure with the Tracking Calibration OpMode).
    private final double ticksPerInch = DriveCalibration.TICKS_PER_INCH;
    private final double strafeEfficiency = DriveCalibration.STRAFE_EFFICIENCY;

    // The robot's real front is the motors' back, same as driver.java (which flips stick Y and X
    // but not turning). Drive and strafe powers are reversed; turning is not.
    private static final boolean DRIVE_REVERSED = true;

    // The back-left and back-right ENCODER cables used to be plugged into each other's ports
    // (Odometry Test turn check: SWAPPED kept Strafe at 1.9, REVERSED climbed to 130).
    // The cables were put back on their own ports, so this is false now (true = cables crossed).
    private static final boolean BACK_ENCODERS_SWAPPED = false;

    // Set to true if Odometry Test's "Total turn since A" goes NEGATIVE while holding D-pad LEFT.
    // Then the robot turns the opposite way to how the IMU measures it, and the auto would spin forever.
    private static final boolean TURN_REVERSED = true;

    // AprilTag aiming is turned off: remove the // on the aimer lines below, the aimer line in
    // runOpMode(), the aimAtHive() call in shoot() and the aimAtHive() method to turn it back on.
//    // Finds the hive's AprilTag so the robot can line up before each shot
//    private TagAimer aimer;

    @Override
    public void runOpMode() {

        lf = hardwareMap.get(DcMotor.class, "front_left");
        rf = hardwareMap.get(DcMotor.class, "front_right");
        lr = hardwareMap.get(DcMotor.class, "back_left");
        rr = hardwareMap.get(DcMotor.class, "back_right");

        // Right side motors are mounted mirrored (same as driver.java)
        rf.setDirection(DcMotor.Direction.REVERSE);
        rr.setDirection(DcMotor.Direction.REVERSE);

        shootmotor = hardwareMap.get(DcMotorEx.class, "shooter");
        intakemotor = hardwareMap.get(DcMotor.class, "intake_motor");

        // Same shooter setup as teleop's shooter: with RUN_USING_ENCODER, the power sets a speed that is held steady
        shootmotor.setDirection(DcMotor.Direction.FORWARD);
        shootmotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shootmotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        shooter.applyTunedPidf(shootmotor);   // tuned speed controller, same as teleop
        feeder = hardwareMap.get(CRServo.class, "feeder_motor");
        leftIntake = hardwareMap.get(CRServo.class, "left_intake");
        rightIntake = hardwareMap.get(CRServo.class, "right_intake");

        // Same directions as teleop's intaker, so power 1 pulls balls in
        intakemotor.setDirection(DcMotor.Direction.FORWARD);
        leftIntake.setDirection(CRServo.Direction.REVERSE);
        rightIntake.setDirection(CRServo.Direction.FORWARD);

        // Lock depollen arm in stowed position (0.18) for the duration of autonomous
        DepollenArm depollenArm = new DepollenArm(hardwareMap, telemetry);

        imu = hardwareMap.get(IMU.class, "imu");

        // Same hub mounting as driver.java
        IMU.Parameters parameters = new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                        RevHubOrientationOnRobot.UsbFacingDirection.UP )
        );

        imu.initialize(parameters);
        imu.resetYaw();

        // Where the robot is placed before INIT, facing the hive
        x = tileToInches(fieldCol(startCol()));
        y = tileToInches(fieldRow(startRow()));
        startHeading = fieldHeading(startHeadingDeg());
        heading = startHeading;

        lf.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rf.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        lr.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        rr.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        lf.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rf.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        lr.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rr.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Stop hard at each target instead of coasting past it
        lf.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rf.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        lr.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rr.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

//        aimer = new TagAimer(hardwareMap);

        // The camera starts now, during INIT, so it is ready by the time it's needed (it takes a
        // second or two): for autos that look for the hive's AprilTag, and for recording
        if (usesTagCamera() || AutoSettings.RECORD_AUTO) {
            tagCamera = new TagAimer(hardwareMap);
            if (usesTagCamera()) {
                telemetry.addData("Camera", tagCamera.canAim(isRed())
                        ? "ready, looking for the " + (isRed() ? "red" : "blue") + " hive tag"
                        : "NOT FOUND (\"Webcam 1\" in the config?) - will shoot without it");
            }
            if (AutoSettings.RECORD_AUTO) {
                telemetry.addData("Recording", tagCamera.hasCamera() ? "will record this auto" : "no camera");
            }
            telemetry.update();
        }

        BeeDashboard.startLog(getClass().getSimpleName());   // new match log file for this auto
        sendDashboard("ready");

        waitForStart();
        startedAt = System.currentTimeMillis();
        BeeDashboard.logEvent("AUTO", x, y, realHeading(), "play");
        if (AutoSettings.RECORD_AUTO && tagCamera != null) {
            tagCamera.startRecording();
        }

        if (opModeIsActive()) {
            runRoute();
        }

        // Teleop's dashboard picks up from where the auto ended
        BeeOdometry.lastAutoPose = new double[]{x, y, realHeading()};
        sendDashboard("done");
        MatchLogger.stop();
        if (tagCamera != null) {
            tagCamera.stopRecording();
        }
    }

    // Recording: AutoSettings.RECORD_AUTO records the camera during every auto, a picture every
    // 0.5 s from Play to the end, saved on the Control Hub like teleop's Back-button recording.
    // robot_detector\pull_recordings.py copies them to the computer.

    // The IMU reads turns backwards on this robot (TURN_REVERSED), so the heading the route uses
    // is mirrored around the start heading. This is the robot's real heading, for the dashboard.
    private double realHeading() {
        double h = 2 * startHeading - heading;
        while (h > 180) h -= 360;
        while (h <= -180) h += 360;
        return h;
    }

    // Send the robot's position and shooter speed to the dashboard (BeeDashboard)
    protected void sendDashboard(String status) {
        // Every auto loop comes through here, so this is also where the recording saves its pictures
        if (tagCamera != null) {
            tagCamera.recordTick();
        }
        BeeDashboard.shooterSpeed = shootmotor.getVelocity();
        BeeDashboard.shooterTarget = shooterStartedAt >= 0 ? shotSpeed : 0;
        BeeDashboard.send("AUTO", x, y, realHeading(), status);
    }

    // When Play was pressed
    private long startedAt;

    protected long msSinceStart() {
        return System.currentTimeMillis() - startedAt;
    }

    // ---- Hive AprilTag (the Wait autos use it) ----
    // A start file returns true to start the camera during INIT (see TagAimer for the setup)
    protected boolean usesTagCamera() { return false; }
    protected TagAimer tagCamera;

    // Waits until the camera sees this alliance's hive tag, or until giveUpAtMs after Play.
    // Returns true if it saw the tag, false if it gave up or there is no camera.
    protected boolean waitForHiveTag(long giveUpAtMs) {
        if (tagCamera == null || !tagCamera.canAim(isRed())) {
            return false;
        }
        while (opModeIsActive() && msSinceStart() < giveUpAtMs) {
            Double bearing = tagCamera.bearingToHive(isRed());
            if (bearing != null) {
                telemetry.addData("Hive tag", "SEEN, %.1f deg off center - shooting", bearing);
                telemetry.update();
                sendDashboard("tag seen");
                return true;
            }
            telemetry.addData("Hive tag", "looking... gives up in %.1f s",
                    (giveUpAtMs - msSinceStart()) / 1000.0);
            telemetry.update();
            sendDashboard("looking for tag");
            sleep(20);
        }
        return false;
    }

    // The route. A start file can replace it with its own (see AutoOp_Blue_4_1_Wait).
    protected void runRoute() {
        // The shooter is on the robot's back end, so the robot faces 0 (away from the hive) to
        // shoot down into the hive from the top, and 180 to shoot up into it from the bottom.

        // 00 start on the top row facing the hive (the start file says which tile)
        // The shooter spins up while the robot drives and turns, instead of after it arrives.
        startShooter();
        // 01 move to (4, 6)

        // turn around so the shooter faces the hive
        goToTile(4, 6, 0);
        // 02 first shot: feeds for twice as long, to empty the preloaded balls
        shoot(AutoSettings.FIRST_SHOT_FEED_MS);

        // The intake starts on the way, so it is already running when the robot arrives.
        startIntake();
        // 03 + 04 go on a diagonal (the floor is clear) to 6 inches short of (6, 6)
        goToTile(6, 5.75, 0);
        // 05 intake: creep forward onto the balls, past the middle of (6, 6) to
        // INTAKE_WALL_GAP_IN from the wall, then intake briefly. The intake keeps running for
        // INTAKE_AFTER_LEAVE_MS once the robot drives away.
        creepToTile(6, INTAKE_ROW, 0);
        intake();

        // 06 down the right side, around the hive. Column 5.6 keeps the robot clear of the post on
        // the right wall. At (5.5, 2) there is room on every side to turn around.
        passTile(5.6, 5, 0);
        goToTile(5.5, 2, 0);
        goToTile(5.5, 2, 0);
        // 07 second shot from (4, 1), facing 180 so the shooter points up at the hive.
        // The shooter spins up on the way.
        startShooter();
        goToTile(3.8, 1.5, 180);
        goToTile(3.85, 1, 180);
        stopIntake();

        // If the camera can't see our hive's AprilTag from here, shoot from the other side (the
        // top) instead. There's no time to park after that, so only if it's early enough.
        if (hiveTagMissing(AutoSettings.TAG_LOOK_MS) && msSinceStart() < AutoSettings.OTHER_SIDE_LATEST_MS) {
            shootFromOtherSide(4, 6, 0, shooter.FAR_SHOT_SPEED, AutoSettings.FEED_MS);
            return;
        }
        shoot();

        // 08 park
        park();
    }

    // ---- The Wait autos' route (AutoOp_Blue_4_1_Wait, AutoOp_Red_3_6_Wait) ----
    // The robot starts in its shooting spot, facing the hive. It watches for our hive's AprilTag:
    //   - tag seen: with WAIT_SHOOT_WHEN_TAG_SEEN it shoots right away (the shooter spins from
    //     Play), otherwise at WAIT_DEADLINE_MS; then parks.
    //   - no camera configured: shoots at WAIT_DEADLINE_MS, then parks (as before cameras).
    //   - the camera works but never saw the tag by WAIT_DEADLINE_MS: goes under the hive and
    //     takes the side shot (SIDE_SHOT_COL / ROW / HEADING / SPEED). No time to park after.
    // All the numbers are in AutoSettings.
    protected void waitRoute() {
        boolean shootWhenSeen = AutoSettings.WAIT_SHOOT_WHEN_TAG_SEEN && hasTagCamera();
        // With shootWhenSeen the shooter stays off until the tag is seen; shoot() then spins it up.
        // Otherwise it spins up WAIT_SPINUP_MS before the deadline.
        boolean spinning = false;
        boolean sawTag = false;
        while (opModeIsActive() && msSinceStart() < AutoSettings.WAIT_DEADLINE_MS) {
            if (!sawTag && seesHiveTag()) {
                sawTag = true;
            }
            if (shootWhenSeen && sawTag) {
                break;   // in place and the tag is seen: spin up and shoot now
            }
            if (!shootWhenSeen && !spinning
                    && msSinceStart() >= AutoSettings.WAIT_DEADLINE_MS - AutoSettings.WAIT_SPINUP_MS) {
                startShooter();
                spinning = true;
            }
            telemetry.addData("Deadline in", "%.1f s", (AutoSettings.WAIT_DEADLINE_MS - msSinceStart()) / 1000.0);
            telemetry.addData("Hive tag", !hasTagCamera() ? "no camera - will shoot from here at the deadline"
                    : sawTag ? "SEEN - will shoot from here"
                    : "not seen yet (if not by the deadline: side shot)");
            telemetry.update();
            sendDashboard(sawTag ? "waiting, tag seen" : "waiting");
            sleep(20);
        }

        if (hasTagCamera() && !sawTag) {
            // The camera works but never saw the tag from here: side shot from the other side
            shootFromOtherSide(AutoSettings.SIDE_SHOT_COL, AutoSettings.SIDE_SHOT_ROW,
                    AutoSettings.SIDE_SHOT_HEADING, AutoSettings.SIDE_SHOT_SPEED, AutoSettings.FIRST_SHOT_FEED_MS);
            return;
        }
        sendDashboard("tag seen, shooting");
        shoot(AutoSettings.FIRST_SHOT_FEED_MS);
        park();
    }

    // ---- Shot from the other side ----
    // Timing settings (TAG_LOOK_MS, OTHER_SIDE_LATEST_MS, AUTO_END_MARGIN_MS) are in AutoSettings.

    // From the bottom row near (4, 1): drive straight up column 4 UNDER the hive structure to
    // (4, row), step over to column `col` if it isn't 4, turn to `heading`, and shoot at the given
    // shooter speed, feeding for feedMs or as long as auto has left. The shooter spins at that
    // speed on the way. Used by the full route ((4, 6) facing 0, far shot) and the Wait autos'
    // side shot ((4.7, 5) turned 40, see AutoSettings).
    //
    // The hives hang overhead from pivots 43.95 in up (Competition Manual 9.6); only the frame's two
    // legs stand on the floor, 49.46 in apart. Column 4 (column 3 on red) runs between the blue
    // (red) leg and the middle, leaving about 3 in each side of an 18 in robot. Keep the robot short
    // enough to fit under a hanging CELL. Row 5 and up is past the frame, so stepping sideways
    // there is clear.
    protected void shootFromOtherSide(double col, double row, double heading, double speed, long feedMs) {
        telemetry.addData("Hive tag", "NOT SEEN - going under the hive to shoot from the other side");
        telemetry.update();
        setShotSpeed(speed);
        startShooter();
        // Out to row 2 first: at row 1 the robot's corners would hit the wall while turning
        goToTile(4, 2, 180);
        goToTile(4, 2, 0);           // turn around, below the hive frame
        goToTile(4, row, 0);         // straight up column 4, under the hive
        if (col != 4) {
            goToTile(col, row, 0);   // step sideways, past the frame
        }
        if (heading != 0) {
            goToTile(col, row, heading);   // turn the shooter toward the hive
        }
        long left = 30000 - AutoSettings.AUTO_END_MARGIN_MS - msSinceStart();
        if (left > 500) {
            shoot(Math.min(feedMs, left));
        } else {
            stopShooter();
        }
    }

    // True when a camera is configured that can look for this alliance's hive tags
    protected boolean hasTagCamera() {
        return tagCamera != null && tagCamera.canAim(isRed());
    }

    // True when the camera sees this alliance's hive tag right now
    protected boolean seesHiveTag() {
        return hasTagCamera() && tagCamera.bearingToHive(isRed()) != null;
    }

    // True if the camera is working but can't see this alliance's hive tag within lookMs.
    // No camera (or none configured) = false, so the auto carries on as normal.
    protected boolean hiveTagMissing(long lookMs) {
        if (tagCamera == null || !tagCamera.canAim(isRed())) {
            return false;
        }
        return !waitForHiveTag(msSinceStart() + lookMs);
    }

    // The park every auto that shoots from the bottom row uses (this route and the Wait autos).
    // PARK points need the robot at least partly in our LOADING ZONE (Competition Manual 10.5.4):
    // a 12 x 24 in strip against the blue wall, rows ~1.5 to 2.5 (on red: the red wall, rows
    // ~4.5 to 5.5). This parks in the middle of the zone's length, several inches into it
    // (it used to be (5.75, 1.2), which only just touched the zone's corner). Column 5.9 still
    // leaves room to turn without the robot's corners hitting the wall.
    // From near (4, 1): up to the approach spot, straight across that row to the park column,
    // then straight up (or down) to the park row without turning, then turn so the shooter faces
    // our drivers. Going across first keeps the robot clear of the hive frame's leg, which a
    // diagonal straight to a higher park row (like 2.7) would clip. The spots are in
    // AutoSettings.java (also editable live from the dashboard).
    protected void park() {
        goToTile(AutoSettings.APPROACH_COL, AutoSettings.APPROACH_ROW, 180);
        passTile(parkCol(), AutoSettings.APPROACH_ROW, 180);
        goToTile(parkCol(), parkRow(), 180);
        // End with the shooter (robot's back) toward our drivers. The IMU reads turns backwards (see TURN_REVERSED), so in code -90 really faces the red side, shooter toward the blue drivers (mirrored on red).
        goToTile(parkCol(), parkRow(), AutoSettings.PARK_HEADING);
    }

    // The park spot: the full autos' by default; the Wait autos return their own (AutoSettings)
    protected double parkCol() { return AutoSettings.PARK_COL; }
    protected double parkRow() { return AutoSettings.PARK_ROW; }

    private static double tileToInches(double tile) {
        return (tile - 0.5) * TILE_INCHES;
    }

    // Drive to a tile and stop there (for shooting, intaking, parking, or turning in place).
    // Tiles and headings are in blue route coordinates; on red they are turned 180 degrees.
    public void goToTile(double col, double row, double targetHeading) {
        goToPosition(tileToInches(fieldCol(col)), tileToInches(fieldRow(row)), fieldHeading(targetHeading), true);
    }

    // Drive through a tile without stopping, for the corners of a path. Saves the time of
    // slowing down, settling and speeding up again.
    public void passTile(double col, double row, double targetHeading) {
        goToPosition(tileToInches(fieldCol(col)), tileToInches(fieldRow(row)), fieldHeading(targetHeading), false);
    }

    private int frontLeftTicks() {
        return lf.getCurrentPosition();
    }

    private int frontRightTicks() {
        return rf.getCurrentPosition();
    }

    // With the cables swapped, each back wheel's encoder is read through the other back motor.
    // The sign flips too, because only the right motor is set to REVERSE.
    private int backLeftTicks() {
        return BACK_ENCODERS_SWAPPED ? -rr.getCurrentPosition() : lr.getCurrentPosition();
    }

    private int backRightTicks() {
        return BACK_ENCODERS_SWAPPED ? -lr.getCurrentPosition() : rr.getCurrentPosition();
    }

    public void updatePose() {

        heading = startHeading + imu.getRobotYawPitchRollAngles()
                .getYaw(AngleUnit.DEGREES);

        double lfPos = frontLeftTicks();
        double rfPos = frontRightTicks();
        double lrPos = backLeftTicks();
        double rrPos = backRightTicks();

        double dLf = lfPos - prevLf;
        double dRf = rfPos - prevRf;
        double dLr = lrPos - prevLr;
        double dRr = rrPos - prevRr;

        prevLf = lfPos;
        prevRf = rfPos;
        prevLr = lrPos;
        prevRr = rrPos;

        double forwardTicks =
                (dLf + dRf + dLr + dRr) / 4.0;

        double strafeTicks =
                (dLf - dRf - dLr + dRr) / 4.0;

        double forward = forwardTicks / ticksPerInch;
        double strafe = strafeTicks / ticksPerInch * strafeEfficiency;

        if (DRIVE_REVERSED) {
            forward = -forward;
            strafe = -strafe;
        }

        double headingRad = Math.toRadians(heading);

        x += strafe * Math.cos(headingRad)
                - forward * Math.sin(headingRad);

        y += strafe * Math.sin(headingRad)
                + forward * Math.cos(headingRad);
    }

    // Top drive power. creepToTile() lowers it for the slow push forward while intaking.
    private static final double DRIVE_MAX_POWER = 0.6;
    private double driveSpeedLimit = DRIVE_MAX_POWER;

    // Last drive powers sent, kept between moves so passing through a waypoint doesn't jerk
    private double lastForward = 0;
    private double lastStrafe = 0;
    private double lastTurn = 0;

    public void goToPosition(
            double targetX,
            double targetY,
            double targetHeading,
            boolean stopThere) {

        double kP = 0.04;           // drive power per inch of error (full speed beyond ~15 in)
        double kH = 0.012;          // turn power per degree of error
        double maxPower = driveSpeedLimit;
        double maxTurn = 0.4;
        double minPower = 0.12;     // enough to keep the robot creeping in the last few inches
        double minTurn = 0.08;      // same for turning, so the last few degrees don't stall
        double turnFirstDeg = 15;   // more than this off: turn in place before driving
        double maxRampPerSec = 2.0; // how fast power may change, so starts and stops don't jerk

        // Done when this close...
        double doneInches = 1.5;
        double doneDegrees = 3;
        // ...or when nearly there and the robot has stopped moving (friction won't let it creep closer)
        double closeInches = 3;
        double closeDegrees = 6;
        long stoppedMs = 300;

        // Passing through: keep at least this much power and move on once this close
        double passPower = 0.35;
        double passInches = 4;
        if (!stopThere) {
            minPower = passPower;
        }

        // Where it's heading, for the match log's auto path accuracy
        BeeDashboard.goalX = targetX;
        BeeDashboard.goalY = targetY;

        long startTime = System.currentTimeMillis();
        long lastLoopTime = startTime;
        long stillSince = startTime;
        double lastX = x;
        double lastY = y;
        double lastHeading = heading;
        double lastHeadingError = 0;

        while (opModeIsActive()) {

            updatePose();
            stopIntakeWhenDone();

            double dx = targetX - x;
            double dy = targetY - y;

            double distance = Math.hypot(dx, dy);

            double headingError =
                    targetHeading - heading;

            while (headingError > 180)
                headingError -= 360;

            while (headingError < -180)
                headingError += 360;

            // About 180 degrees off, turning left and right are equally short, and IMU noise
            // flips between them every loop, which makes the robot shake. Keep turning the way it started.
            if (Math.abs(headingError) > 150 && headingError * lastHeadingError < 0) {
                headingError -= 360 * Math.signum(headingError);
            }
            lastHeadingError = headingError;

            if (!stopThere && distance < passInches && Math.abs(headingError) < turnFirstDeg) {
                return;   // keep the motors running into the next move
            }

            if (distance < doneInches && Math.abs(headingError) < doneDegrees) {
                break;
            }

            // Restart the "stopped" clock whenever the robot moves more than a hair
            long now = System.currentTimeMillis();
            if (Math.hypot(x - lastX, y - lastY) > 0.25 || Math.abs(heading - lastHeading) > 1) {
                stillSince = now;
                lastX = x;
                lastY = y;
                lastHeading = heading;
            }
            if (distance < closeInches && Math.abs(headingError) < closeDegrees
                    && now - stillSince > stoppedMs) {
                break;
            }

            if (now - startTime > 5000) {
                break;
            }

            // Turn the field direction to the target into the robot's own forward / strafe
            double headingRad =
                    Math.toRadians(heading);

            double forward =
                    (-dx * Math.sin(headingRad) + dy * Math.cos(headingRad)) * kP;

            double strafe =
                    (dx * Math.cos(headingRad) + dy * Math.sin(headingRad)) * kP;

            double drive = Math.hypot(forward, strafe);
            if (drive > maxPower) {
                forward *= maxPower / drive;
                strafe *= maxPower / drive;
            } else if (distance >= 1.0 && drive < minPower) {
                forward *= minPower / drive;
                strafe *= minPower / drive;
            }

            // Big turns happen in place first. Turning while driving makes the robot swing
            // in an arc, and its corners can hit the wall.
            if (Math.abs(headingError) > turnFirstDeg) {
                forward = 0;
                strafe = 0;
            }

            // A positive turn in mecanumDrive spins clockwise, which lowers the heading
            double turn = Math.max(-maxTurn, Math.min(maxTurn, -headingError * kH));
            if (Math.abs(headingError) >= doneDegrees && Math.abs(turn) < minTurn) {
                turn = -Math.signum(headingError) * minTurn;
            }
            if (TURN_REVERSED) {
                turn = -turn;
            }

            // Ramp power instead of jumping, so the robot doesn't rock at starts and stops
            double maxStep = maxRampPerSec * (now - lastLoopTime) / 1000.0;
            lastLoopTime = now;
            forward = lastForward + Math.max(-maxStep, Math.min(maxStep, forward - lastForward));
            strafe = lastStrafe + Math.max(-maxStep, Math.min(maxStep, strafe - lastStrafe));
            turn = lastTurn + Math.max(-maxStep, Math.min(maxStep, turn - lastTurn));
            lastForward = forward;
            lastStrafe = strafe;
            lastTurn = turn;

            mecanumDrive(forward, strafe, turn);

            telemetry.addData("Col", x / TILE_INCHES + 0.5);
            telemetry.addData("Row", y / TILE_INCHES + 0.5);
            telemetry.addData("Heading", heading);
            telemetry.addData("Distance", distance);
            // All four should change by about the same amount when driving straight.
            // One stuck at 0 or going the opposite way = encoder cable or direction problem.
            // (Uses the readings from updatePose, so the encoders aren't read twice per loop.)
            telemetry.addData("Encoders FL FR BL BR", "%.0f %.0f %.0f %.0f",
                    prevLf, prevRf, prevLr, prevRr);
            telemetry.update();
            sendDashboard("driving");

            idle();
        }

        mecanumDrive(0, 0, 0);
        lastForward = 0;
        lastStrafe = 0;
        lastTurn = 0;
        // Match log: where the robot stopped compared with where it was going
        BeeDashboard.logEvent("AUTO", x, y, realHeading(), "arrived");
    }

    // Shooting: the shooter runs at a target speed (speed control, same numbers as teleop in
    // shooter.java), so the Control Hub adds power by itself when a ball slows the wheel. It can spin
    // up while the robot drives. shoot() waits until the wheel is really at speed (at most
    // SHOOTER_SPINUP_MS), then the feeder pushes balls in for FEED_MS, each burst only once the wheel
    // is back at speed. The feeder only runs once the robot has stopped at its spot.
    private static final double SHOOTER_SPEED = shooter.FAR_SHOT_SPEED;   // same as teleop's (4, 6) shot
    // The speed startShooter() / shoot() use: the far shot unless setShotSpeed() changes it
    private double shotSpeed = SHOOTER_SPEED;

    // Use another shooter speed from now on (e.g. shooter.CLOSE_SHOT_SPEED for the (4, 5) shot).
    // If the shooter is already spinning, it changes speed right away.
    protected void setShotSpeed(double ticksPerSec) {
        shotSpeed = ticksPerSec;
        if (shooterStartedAt >= 0) {
            shootmotor.setVelocity(shotSpeed);
        }
    }
    // Feeding settings (FEEDER_POWER, FEED_MS, FEED_PULSE_MS / FEED_PAUSE_MS bursts, spin-up and
    // priming) are in AutoSettings. A start file can give its shots a longer gap between balls
    // (the Wait autos use AutoSettings.WAIT_BALL_GAP_MS).
    protected long feedPauseMs() { return AutoSettings.FEED_PAUSE_MS; }
    // Intake: runs INTAKE_TOTAL_MS in all, and at least INTAKE_MIN_AT_SPOT_MS after the creep forward
    private static final long INTAKE_TOTAL_MS = 1500;
    private static final long INTAKE_MIN_AT_SPOT_MS = 1000;
    // ...then keeps running this long after the robot starts driving away to park
    private static final long INTAKE_AFTER_LEAVE_MS = 3000;
    // Drive power while creeping forward into the balls with the intake running
    private static final double INTAKE_CREEP_POWER = 0.2;
    // Where the robot aims while creeping in to intake, in inches from the top wall. The robot is
    // 18 inches wide, so the middle of a top-row tile leaves 3 inches. It counts as there once it's
    // within 1.5 inches (doneInches), so aiming at 0 stops it about 1.5 inches from the wall.
    private static final double INTAKE_WALL_GAP_IN = 0;
    private static final double ROBOT_WIDTH_IN = 18;
    protected static final double INTAKE_ROW =
            6.55 - (ROBOT_WIDTH_IN / 2 + INTAKE_WALL_GAP_IN) / TILE_INCHES;
    private long shooterStartedAt = -1;

    private long intakeStartedAt = -1;
    private long intakeStopAt = -1;

    // Spin up the shooter now, while the robot drives to where it shoots (the feeder stays off)
    public void startShooter() {
        shootmotor.setVelocity(shotSpeed);
        shooterStartedAt = System.currentTimeMillis();
    }

    // Stop the shooter without feeding (for when an auto decides not to shoot)
    public void stopShooter() {
        shootmotor.setVelocity(0);
        shooterStartedAt = -1;
    }

    private boolean shooterAtSpeed() {
        return shooter.atSpeed(shootmotor, shotSpeed);
    }

    // Wait until the shooter is up to speed, then feed balls in for FEED_MS
    public void shoot() {
        shoot(AutoSettings.FEED_MS);
    }

    // Same, feeding for feedMs instead
    public void shoot(long feedMs) {
        if (shooterStartedAt < 0) {
            startShooter();
        }
//        aimAtHive();
        // Wait until the wheel is really at speed (or SHOOTER_SPINUP_MS has passed since it started)
        while (opModeIsActive() && !shooterAtSpeed()
                && System.currentTimeMillis() - shooterStartedAt < AutoSettings.SHOOTER_SPINUP_MS) {
            shooterTelemetry("spinning up");
            sleep(10);
        }
        long feedEnd = System.currentTimeMillis() + feedMs;
        if (AutoSettings.PRIME_FEEDER) {
            // Run the feeder nonstop until the first ball reaches the wheel (it slows down), so the
            // first ball goes out right away instead of after several short bursts
            long primeEnd = Math.min(System.currentTimeMillis() + AutoSettings.PRIME_MAX_MS, feedEnd);
            feeder.setPower(AutoSettings.FEEDER_POWER);
            BeeDashboard.feederPower = AutoSettings.FEEDER_POWER;
            shooterTelemetry("priming");
            while (opModeIsActive() && System.currentTimeMillis() < primeEnd
                    && shootmotor.getVelocity() >= shotSpeed - shooter.SPEED_TOLERANCE) {
                sleepLogging(10);
            }
            feeder.setPower(0);
            BeeDashboard.feederPower = 0;
        }
        long lastAtSpeed = System.currentTimeMillis();
        while (opModeIsActive() && System.currentTimeMillis() < feedEnd) {
            long now = System.currentTimeMillis();
            if (shooterAtSpeed()) {
                lastAtSpeed = now;
            } else if (now - lastAtSpeed < AutoSettings.SPEED_WAIT_MAX_MS) {
                // A ball slowed the wheel: hold the next burst until it's back at speed
                feeder.setPower(0);
            BeeDashboard.feederPower = 0;
                shooterTelemetry("slowed down, waiting");
                sleep(10);
                continue;
            }
            feeder.setPower(AutoSettings.FEEDER_POWER);
            BeeDashboard.feederPower = AutoSettings.FEEDER_POWER;
            shooterTelemetry("feeding");   // after the feeder is on, so the match log sees it
            sleepLogging(Math.min(AutoSettings.FEED_PULSE_MS, Math.max(0, feedEnd - System.currentTimeMillis())));
            feeder.setPower(0);
            BeeDashboard.feederPower = 0;
            sleepLogging(Math.min(feedPauseMs(), Math.max(0, feedEnd - System.currentTimeMillis())));
        }
        feeder.setPower(0);
        BeeDashboard.feederPower = 0;
        shootmotor.setVelocity(0);
        shooterStartedAt = -1;
    }

    // Like sleep(), but keeps writing the shooter speed to the match log meanwhile, so the dip
    // when a ball leaves is recorded (match_tools.py finds the shots from those dips)
    private void sleepLogging(long ms) {
        long end = System.currentTimeMillis() + ms;
        while (opModeIsActive() && System.currentTimeMillis() < end) {
            BeeDashboard.shooterSpeed = shootmotor.getVelocity();
            MatchLogger.row("AUTO", x, y, realHeading(), BeeDashboard.shooterRpm(), BeeDashboard.shooterTargetRpm(),
                    BeeDashboard.feederPower, BeeDashboard.goalX, BeeDashboard.goalY, "feeding", null);
            if (tagCamera != null) {
                tagCamera.recordTick();
            }
            sleep(Math.min(10, Math.max(0, end - System.currentTimeMillis())));
        }
    }

    private void shooterTelemetry(String state) {
        telemetry.addData("Shooter", state);
        telemetry.addData("Shooter Speed", "%.0f / %.0f ticks/s", shootmotor.getVelocity(), shotSpeed);
        telemetry.update();
        sendDashboard(state);
    }

//    // Aiming before a shot: give up after AIM_TIMEOUT_MS, or sooner if the tag can't be seen.
//    // Ignore a tag this far off: the route already points the robot close to the hive.
//    private static final long AIM_TIMEOUT_MS = 1000;
//    private static final long AIM_NO_TAG_MS = 300;
//    private static final double AIM_MAX_DEG = 30;
//
//    // Turn in place until the camera has our hive's tags in the middle of the picture
//    private void aimAtHive() {
//        if (!aimer.canAim(isRed())) {
//            return;
//        }
//        long startTime = System.currentTimeMillis();
//
//        while (opModeIsActive()) {
//            long elapsed = System.currentTimeMillis() - startTime;
//            if (elapsed > AIM_TIMEOUT_MS) {
//                break;
//            }
//
//            updatePose();
//            Double bearing = aimer.bearingToHive(isRed());
//            if (bearing == null) {
//                if (elapsed > AIM_NO_TAG_MS) {
//                    break;
//                }
//                mecanumDrive(0, 0, 0);
//            } else if (Math.abs(bearing) < TagAimer.AIMED_DEG || Math.abs(bearing) > AIM_MAX_DEG) {
//                break;
//            } else {
//                mecanumDrive(0, 0, aimer.turnPower(bearing));
//                telemetry.addData("Aiming at hive", "%.1f deg", bearing);
//                telemetry.update();
//            }
//
//            idle();
//        }
//
//        mecanumDrive(0, 0, 0);
//    }

    // Start the intake (motor and both side servos, same as teleop's intaker) while the robot drives
    public void startIntake() {
        intakemotor.setPower(-1);
        leftIntake.setPower(-1);
        rightIntake.setPower(-1);
        intakeStartedAt = System.currentTimeMillis();
    }

    // Intake at the spot, then leave the intake running for INTAKE_AFTER_LEAVE_MS while the robot
    // drives away, so balls that are still half in get pulled in. goToPosition() turns it off.
    public void intake() {
        if (intakeStartedAt < 0) {
            startIntake();
        }
        long ranMs = System.currentTimeMillis() - intakeStartedAt;
        sleep(Math.max(INTAKE_MIN_AT_SPOT_MS, INTAKE_TOTAL_MS - ranMs));
        intakeStopAt = System.currentTimeMillis() + INTAKE_AFTER_LEAVE_MS;
    }

    // Turns the intake off once the time from intake() is up. Called every drive loop.
    private void stopIntakeWhenDone() {
        if (intakeStopAt >= 0 && System.currentTimeMillis() >= intakeStopAt) {
            stopIntake();
        }
    }

    public void stopIntake() {
        intakemotor.setPower(0);
        leftIntake.setPower(0);
        rightIntake.setPower(0);
        intakeStartedAt = -1;
        intakeStopAt = -1;
    }

    // Drive slowly to a tile, so the intake can pull balls in as the robot moves onto them
    public void creepToTile(double col, double row, double targetHeading) {
        driveSpeedLimit = INTAKE_CREEP_POWER;
        goToTile(col, row, targetHeading);
        driveSpeedLimit = DRIVE_MAX_POWER;
    }

    public void mecanumDrive(
            double forward,
            double strafe,
            double turn) {

        if (DRIVE_REVERSED) {
            forward = -forward;
            strafe = -strafe;
        }

        double lfPower = forward + strafe + turn;
        double rfPower = forward - strafe - turn;
        double lrPower = forward - strafe + turn;
        double rrPower = forward + strafe - turn;

        double max =
                Math.max(
                        Math.max(Math.abs(lfPower), Math.abs(rfPower)),
                        Math.max(Math.abs(lrPower), Math.abs(rrPower))
                );

        if (max > 1.0) {
            lfPower /= max;
            rfPower /= max;
            lrPower /= max;
            rrPower /= max;
        }

        lf.setPower(lfPower);
        rf.setPower(rfPower);
        lr.setPower(lrPower);
        rr.setPower(rrPower);
    }
}
