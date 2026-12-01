package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayList;
import java.util.List;

/*
 * Finds the hive's AprilTag with the webcam and works out how to turn the robot to face it.
 * Used by the autos (before each shot) and by driver.java (hold A in teleop).
 *
 * BIOBUZZ hive tags come in AprilTag CLUSTERS of 4 (Competition Manual 9.9): one cluster under each
 * CELL, so 2 per hive. SDK 12's tag library knows them, and then reports each cluster as ONE
 * AprilTagClusterDetection ("RED SCORING", "RED AUDIENCE", "BLUE AUDIENCE", "BLUE SCORING") and
 * NOT as single tags. So this looks at both: cluster detections (angle from the SDK's ftcPose) and
 * single tags (angle from where the tag sits in the picture).
 *
 * Setup:
 *   1. Mount the camera on the shooter end, pointing the way the shooter fires.
 *   2. Add it to the Robot Controller configuration as "Webcam 1".
 *   3. Run "AprilTag Test" to check the camera sees the hive tags and turns the right way.
 * An alliance with no tag IDs below does not aim. No camera in the configuration is fine too:
 * the robot then runs exactly as it does without aiming.
 */
public class TagAimer {

    private static final String WEBCAM_NAME = "Webcam 1";

    // All the tags on each hive (tag36h11), from Competition Manual 9.9 and the SDK's BIOBUZZ library:
    // red: 30-33 under the far-side CELL, 34-37 under the audience-side CELL;
    // blue: 38-41 under the audience-side CELL, 42-45 under the far-side CELL.
    // An empty list means that alliance doesn't aim.
    public static final int[] RED_HIVE_TAG_IDS = {30, 31, 32, 33, 34, 35, 36, 37};
    public static final int[] BLUE_HIVE_TAG_IDS = {38, 39, 40, 41, 42, 43, 44, 45};

    // Something the camera sees on a hive: a whole cluster, or a single tag
    public static class Sighting {
        public final String label;     // e.g. "BLUE AUDIENCE cluster (75% of its tags)" or "Tag ID 40"
        public final double bearing;   // degrees to turn to face it, positive = left
        public final boolean red, blue;

        Sighting(String label, double bearing, boolean red, boolean blue) {
            this.label = label;
            this.bearing = bearing;
            this.red = red;
            this.blue = blue;
        }
    }

    // If shots land to one side, the camera isn't lined up with the shooter.
    // Positive = aim further left, negative = aim further right.
    private static final double AIM_OFFSET_DEG = 0;

    private static final double IMAGE_WIDTH = 640;     // the VisionPortal default size
    private static final double FOCAL_PIXELS = 600;    // rough is fine: the aim closes in on 0

    // Set to true if AprilTag Test turns AWAY from the tag while holding A
    // (for example when the camera is mounted upside down).
    private static final boolean AIM_TURN_REVERSED = false;

    // Turn power from the angle to the tag
    private static final double TURN_PER_DEG = 0.02;
    private static final double MAX_TURN = 0.3;
    private static final double MIN_TURN = 0.12;       // enough to overcome friction

    public static final double AIMED_DEG = 1.5;        // this close counts as aimed

    // Camera recording. The SDK can't record video, so this saves a picture every
    // RECORD_EVERY_MS on the Control Hub. robot_detector\pull_recordings.py on the computer
    // copies them over and joins them into a video. Each picture is about 0.5 MB.
    private static final long RECORD_EVERY_MS = 500;
    private static final int RECORD_MAX_FRAMES = 600;  // 5 minutes, so the hub can't fill up

    private AprilTagProcessor aprilTag;
    private VisionPortal portal;
    private final boolean hasCamera;

    private boolean recording = false;
    private boolean recordButtonWasDown = false;
    private String recordingName;
    private int recordedFrames = 0;
    private long lastFrameTime = 0;

    public TagAimer(HardwareMap hardwareMap) {
        WebcamName webcam = hardwareMap.tryGet(WebcamName.class, WEBCAM_NAME);
        hasCamera = webcam != null;
        if (hasCamera) {
            aprilTag = AprilTagProcessor.easyCreateWithDefaults();
            portal = VisionPortal.easyCreateWithDefaults(webcam, aprilTag);
        }
    }

    // Call every loop. Pressing the button starts or stops recording.
    public void updateRecording(boolean buttonDown) {
        if (!hasCamera) {
            return;
        }
        if (buttonDown && !recordButtonWasDown) {
            if (recording) {
                stopRecording();
            } else {
                startRecording();
            }
        }
        recordButtonWasDown = buttonDown;
        recordTick();
    }

    // Start a new recording (the autos call this at Play). Named rec-<seconds since 1970>, which
    // pull_recordings.py and match_tools.py use to line the pictures up with the match log.
    public void startRecording() {
        if (!hasCamera) {
            return;
        }
        recording = true;
        recordingName = "rec-" + System.currentTimeMillis() / 1000;
        recordedFrames = 0;
        lastFrameTime = 0;
    }

    public void stopRecording() {
        recording = false;
    }

    // Call often while recording: saves a picture every RECORD_EVERY_MS
    public void recordTick() {
        if (!hasCamera || !recording) {
            return;
        }
        if (recordedFrames >= RECORD_MAX_FRAMES) {
            recording = false;
            return;
        }
        long now = System.currentTimeMillis();
        if (now - lastFrameTime >= RECORD_EVERY_MS) {
            portal.saveNextFrameRaw(String.format("%s-%05d", recordingName, recordedFrames));
            recordedFrames++;
            lastFrameTime = now;
        }
    }

    public boolean isRecording() {
        return recording;
    }

    public int recordedFrames() {
        return recordedFrames;
    }

    public boolean hasCamera() {
        return hasCamera;
    }

    // True when this alliance can aim: a camera, and its hive's tag IDs filled in
    public boolean canAim(boolean red) {
        return hasCamera && (red ? RED_HIVE_TAG_IDS : BLUE_HIVE_TAG_IDS).length > 0;
    }

    // Only the single tags in view (tags that aren't part of a cluster in the SDK's library).
    // The hive tags come as clusters instead: use sightings() for those.
    public List<AprilTagSingleDetection> visibleTags() {
        List<AprilTagSingleDetection> tags = new ArrayList<>();
        if (hasCamera) {
            for (AprilTagDetection detection : aprilTag.getDetections()) {
                if (detection instanceof AprilTagSingleDetection) {
                    tags.add((AprilTagSingleDetection) detection);
                }
            }
        }
        return tags;
    }

    // Everything the camera sees: each hive cluster (as one sighting) and each single tag
    public List<Sighting> sightings() {
        List<Sighting> list = new ArrayList<>();
        if (!hasCamera) {
            return list;
        }
        for (AprilTagDetection detection : aprilTag.getDetections()) {
            if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                String name = cluster.metadata != null ? cluster.metadata.name : "?";
                // No pose (e.g. an uncalibrated camera): still seen, angle unknown -> treat as ahead
                double bearing = (cluster.ftcPose != null ? cluster.ftcPose.bearing : 0) + AIM_OFFSET_DEG;
                list.add(new Sighting(name + " cluster (" + cluster.percentClusterFound + "% of its tags)",
                        bearing, name.startsWith("RED"), name.startsWith("BLUE")));
            } else if (detection instanceof AprilTagSingleDetection) {
                AprilTagSingleDetection tag = (AprilTagSingleDetection) detection;
                list.add(new Sighting("Tag ID " + tag.id, bearingTo(tag),
                        contains(RED_HIVE_TAG_IDS, tag.id), contains(BLUE_HIVE_TAG_IDS, tag.id)));
            }
        }
        return list;
    }

    private static boolean contains(int[] ids, int id) {
        for (int i : ids) {
            if (i == id) {
                return true;
            }
        }
        return false;
    }

    // Degrees to turn to face this alliance's hive, positive = turn left: the average of its
    // clusters and tags in view. Null when none of them are in view.
    public Double bearingToHive(boolean red) {
        if ((red ? RED_HIVE_TAG_IDS : BLUE_HIVE_TAG_IDS).length == 0) {
            return null;
        }
        double total = 0;
        int count = 0;
        for (Sighting s : sightings()) {
            if (red ? s.red : s.blue) {
                total += s.bearing;
                count++;
            }
        }
        return count > 0 ? (Double) (total / count) : null;
    }

    // Teleop doesn't know its alliance, so it aims at whichever hive is closest to center
    public Double bearingToEitherHive() {
        Double blue = bearingToHive(false);
        Double red = bearingToHive(true);
        if (blue == null) {
            return red;
        }
        if (red == null) {
            return blue;
        }
        return Math.abs(blue) < Math.abs(red) ? blue : red;
    }

    public double bearingTo(AprilTagSingleDetection tag) {
        return Math.toDegrees(Math.atan2(IMAGE_WIDTH / 2 - tag.center.x, FOCAL_PIXELS)) + AIM_OFFSET_DEG;
    }

    // Power for mecanum "turn" / driver.java's rx that turns the robot toward the tag.
    // Turning the robot left moves the tag right in the picture wherever the camera is mounted,
    // so this works from either end of the robot.
    public double turnPower(double bearingDeg) {
        if (Math.abs(bearingDeg) < AIMED_DEG) {
            return 0;
        }
        double power = Math.max(MIN_TURN, Math.min(MAX_TURN, Math.abs(bearingDeg) * TURN_PER_DEG));
        // A positive rx turns the robot right in teleop, so turning left takes a negative one.
        // This doesn't use AutoBase.TURN_REVERSED: that one is about the IMU, and this uses no IMU.
        double turnLeft = AIM_TURN_REVERSED ? power : -power;
        return bearingDeg > 0 ? turnLeft : -turnLeft;
    }
}
