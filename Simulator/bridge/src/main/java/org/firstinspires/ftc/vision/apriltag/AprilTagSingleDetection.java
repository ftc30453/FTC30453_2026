package org.firstinspires.ftc.vision.apriltag;

import org.opencv.core.Point;

/** Stand-in with the fields TeamCode reads (SDK 12.0). */
public class AprilTagSingleDetection extends AprilTagDetection {
    public final int id;
    public final Point center;

    public AprilTagSingleDetection(int id, Point center) {
        this.id = id;
        this.center = center;
    }
}
