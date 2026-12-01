package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/*
 * Tracks where the robot is during teleop, from the drive wheel encoders and the IMU, so the
 * dashboard can show it live. Same coordinates as AutoBase:
 *   x, y = inches from the bottom-left field corner (red side, audience side),
 *   heading in degrees, 0 = facing the far wall, 90 = facing the red side.
 * Here the heading is the robot's REAL heading. The IMU reads turns backwards on this robot
 * (see TURN_REVERSED in AutoBase), so this flips it back.
 *
 * Teleop starts from wherever the last auto ended (AutoBase saves it in lastAutoPose). If no auto
 * has run since the robot was turned on, it starts in the middle of the field facing the far wall.
 */
public class BeeOdometry {

    // Where the last auto ended: {x inches, y inches, real heading degrees}, or null
    public static double[] lastAutoPose = null;

    private static final double TILE_INCHES = 24;
    // Same as AutoBase
    private static final boolean DRIVE_REVERSED = true;

    // Ticks -> inches, from DriveCalibration. Tracking Calibration changes these live to try new numbers.
    public double ticksPerInch = DriveCalibration.TICKS_PER_INCH;
    public double strafeEfficiency = DriveCalibration.STRAFE_EFFICIENCY;
    // The IMU reads turns backwards on this robot (Odometry Test), so the real turn is -yaw
    private static final boolean IMU_READS_BACKWARDS = true;

    private final DcMotor lf, rf, lr, rr;
    private final IMU imu;

    public double x, y, heading;
    public final boolean startedFromAuto;

    private double prevLf, prevRf, prevLr, prevRr;
    private double lastYaw;

    // Call after the IMU has been initialized (driver.java does that).
    // Starts where the last auto ended, or mid-field if no auto has run.
    public BeeOdometry(HardwareMap hardwareMap) {
        this(hardwareMap, lastAutoPose);
    }

    // Starts at {x inches, y inches, heading degrees}
    public BeeOdometry(HardwareMap hardwareMap, double[] startPose) {
        lf = hardwareMap.get(DcMotor.class, "front_left");
        rf = hardwareMap.get(DcMotor.class, "front_right");
        lr = hardwareMap.get(DcMotor.class, "back_left");
        rr = hardwareMap.get(DcMotor.class, "back_right");
        imu = hardwareMap.get(IMU.class, "imu");

        startedFromAuto = startPose != null;
        setPose(startPose != null ? startPose : new double[]{3 * TILE_INCHES, 3 * TILE_INCHES, 0});
    }

    // Jump to a known pose (also restarts counting from the encoders' current readings)
    public void setPose(double[] pose) {
        x = pose[0];
        y = pose[1];
        heading = pose[2];
        prevLf = lf.getCurrentPosition();
        prevRf = rf.getCurrentPosition();
        prevLr = lr.getCurrentPosition();
        prevRr = rr.getCurrentPosition();
        lastYaw = yaw();
    }

    private double yaw() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    // Call once per loop. yawWasReset = the IMU yaw was just reset (driver.java does it on Y),
    // so that jump isn't counted as the robot turning.
    public void update(boolean yawWasReset) {
        double yaw = yaw();
        if (!yawWasReset) {
            double turned = yaw - lastYaw;
            while (turned > 180) turned -= 360;
            while (turned < -180) turned += 360;
            heading += IMU_READS_BACKWARDS ? -turned : turned;
            while (heading > 180) heading -= 360;
            while (heading <= -180) heading += 360;
        }
        lastYaw = yaw;

        double lfPos = lf.getCurrentPosition();
        double rfPos = rf.getCurrentPosition();
        double lrPos = lr.getCurrentPosition();
        double rrPos = rr.getCurrentPosition();
        double dLf = lfPos - prevLf, dRf = rfPos - prevRf, dLr = lrPos - prevLr, dRr = rrPos - prevRr;
        prevLf = lfPos; prevRf = rfPos; prevLr = lrPos; prevRr = rrPos;

        // Same wheel math as AutoBase.updatePose
        double forward = (dLf + dRf + dLr + dRr) / 4.0 / ticksPerInch;
        double strafe = (dLf - dRf - dLr + dRr) / 4.0 / ticksPerInch * strafeEfficiency;
        if (DRIVE_REVERSED) {
            forward = -forward;
            strafe = -strafe;
        }
        double h = Math.toRadians(heading);
        x += strafe * Math.cos(h) - forward * Math.sin(h);
        y += strafe * Math.sin(h) + forward * Math.cos(h);
    }

    // Tile column / row like the flowchart (whole numbers = tile centers)
    public double col() { return x / TILE_INCHES + 0.5; }
    public double row() { return y / TILE_INCHES + 0.5; }
}
