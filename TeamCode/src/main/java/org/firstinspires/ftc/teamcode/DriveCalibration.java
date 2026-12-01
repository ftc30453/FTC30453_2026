package org.firstinspires.ftc.teamcode;

/*
 * The drive wheel numbers that turn encoder ticks into inches. AutoBase (auto driving), BeeOdometry
 * (teleop location on the dashboard) and Odometry Test all use these, so change them only here.
 *
 * Measure them on the real robot with the "Tracking Calibration" OpMode (Test group).
 */
public final class DriveCalibration {
    // Encoder ticks per inch the robot drives forward.
    // goBILDA 537.7 ticks/rev on a 104 mm wheel = 41.2 on paper; measured is better.
    public static final double TICKS_PER_INCH = 41.8;

    // Mecanum wheels slip sideways, so a strafe moves less than the encoders count.
    // Real strafe inches / what the encoders say.
    public static final double STRAFE_EFFICIENCY = 0.85;

    private DriveCalibration() {}
}
