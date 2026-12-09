package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.matrices.MatrixF;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

/*
 * Works out WHERE THE CAMERA IS on the robot by looking at a hive tag cluster from a spot you
 * measured. Gives the six numbers the SDK's setCameraPose needs.
 *
 * How to use:
 *   1. Put the robot square to a hive tag cluster (the row of 4 tags), shooter end toward it,
 *      3-5 ft away. Keep the hive still (not tipped).
 *   2. Measure with a tape and type into the dashboard's Configuration panel, "CameraPoseSettings":
 *        ROBOT_DISTANCE_IN  floor distance from the tags' face to the robot's center
 *        ROBOT_SIDEWAYS_IN  robot center to the right (+) / left (-) of the tag row's middle
 *        TAG_HEIGHT_IN      floor to the middle of the tag row
 *      (you can also change them while this runs: press A afterwards to start the average over)
 *   3. INIT + START, don't touch the robot. Wait for 100+ frames. The numbers are the average.
 *   4. Move the robot to a 2nd and 3rd spot (other distance, a bit sideways), measure again,
 *      press A, and check the answer comes out the same within about 0.5 in and 1-2 degrees.
 *   5. Copy the six numbers into CameraPoseSettings (CAMERA_...) in Android Studio.
 *
 * Gamepad 1: A = start the average over.
 *
 * How it works: the SDK measures the tag cluster relative to the camera (rawPose). The tags'
 * spot relative to the robot is known from your tape measurements, so the camera's spot on the
 * robot follows. The SDK's BIOBUZZ library puts the cluster's reference point 7.19 in above and
 * 5.62 in behind the middle of the tag row; this finder corrects for that, so you measure to the
 * tags themselves.
 *
 * Needs a camera the SDK has lens data for (Logitech C270 / C920 and others at 640x480). If the
 * SDK warns "no calibration", distances will be off.
 */
@TeleOp(name = "Camera Pose Finder", group = "Test")
public class CameraPoseFinder extends LinearOpMode {

    // Middle of the tag row in the cluster's own axes (x right, y down, z into the tags), inches,
    // from the SDK's getBioBuzzCluster(): the tags sit at y = 7.1874, z = -5.622
    private static final double[] TAG_ROW_CENTER = {0, 7.1874, -5.622};

    // Running sums for the average
    private int samples;
    private double[] posSum, posSqSum, fwdSum, downSum;
    private String lastCluster = "-";

    @Override
    public void runOpMode() {
        WebcamName webcam = hardwareMap.tryGet(WebcamName.class, "Webcam 1");
        if (webcam == null) {
            telemetry.addLine("No \"Webcam 1\" in the configuration.");
            telemetry.update();
            waitForStart();
            return;
        }
        AprilTagProcessor aprilTag = AprilTagProcessor.easyCreateWithDefaults();
        VisionPortal portal = VisionPortal.easyCreateWithDefaults(webcam, aprilTag);

        telemetry.addLine("Put the robot square to a hive tag cluster, measure, fill in");
        telemetry.addLine("CameraPoseSettings on the dashboard, then START.");
        telemetry.update();
        waitForStart();
        reset();

        boolean lastA = false;
        while (opModeIsActive()) {
            if (gamepad1.a && !lastA) {
                reset();
            }
            lastA = gamepad1.a;

            List<AprilTagDetection> fresh = aprilTag.getFreshDetections();
            if (fresh != null) {
                for (AprilTagDetection d : fresh) {
                    if (!(d instanceof AprilTagClusterDetection) || d.rawPose == null) {
                        continue;
                    }
                    AprilTagClusterDetection c = (AprilTagClusterDetection) d;
                    if (c.percentClusterFound < CameraPoseSettings.MIN_PERCENT_OF_CLUSTER) {
                        continue;
                    }
                    lastCluster = (c.metadata != null ? c.metadata.name : "?") + " (" + c.percentClusterFound + "%)";
                    addSample(d);
                    break;   // one cluster per frame
                }
            }
            show();
        }
        portal.close();
    }

    private void reset() {
        samples = 0;
        posSum = new double[3];
        posSqSum = new double[3];
        fwdSum = new double[3];
        downSum = new double[3];
    }

    private void addSample(AprilTagDetection d) {
        MatrixF m = d.rawPose.R;
        double[][] R = new double[3][3];
        for (int i = 0; i < 3; i++) {
            for (int j = 0; j < 3; j++) {
                R[i][j] = m.get(i, j);
            }
        }
        double[][] cam = cameraOnRobot(new double[]{d.rawPose.x, d.rawPose.y, d.rawPose.z}, R,
                CameraPoseSettings.ROBOT_DISTANCE_IN, CameraPoseSettings.ROBOT_SIDEWAYS_IN,
                CameraPoseSettings.TAG_HEIGHT_IN, CameraPoseSettings.BACK_TO_TAGS);
        double[] pos = cam[0], f = cam[1], dn = cam[2];
        for (int i = 0; i < 3; i++) {
            posSum[i] += pos[i];
            posSqSum[i] += pos[i] * pos[i];
        }
        for (int i = 0; i < 3; i++) {
            fwdSum[i] += f[i];
            downSum[i] += dn[i];
        }
        samples++;
    }

    /*
     * The camera on the robot from one sighting. t, R = the cluster's rawPose (camera axes x right,
     * y down, z forward). Returns {position, camera forward, camera down}, all in robot axes
     * (x right, y forward, z up, from the robot's center on the floor).
     */
    static double[][] cameraOnRobot(double[] t, double[][] R, double distance, double sideways,
                                    double tagHeight, boolean backToTags) {
        // Middle of the tag row, in camera axes: p = t + R * TAG_ROW_CENTER
        double[] p = new double[3];
        for (int i = 0; i < 3; i++) {
            p[i] = t[i] + R[i][0] * TAG_ROW_CENTER[0] + R[i][1] * TAG_ROW_CENTER[1] + R[i][2] * TAG_ROW_CENTER[2];
        }
        // Camera in "wall" axes (origin = middle of the tag row, x right, y down, z into the tags):
        // position = -R^T p; the camera's own axes are the rows of R
        double[] cam = new double[3];
        for (int j = 0; j < 3; j++) {
            cam[j] = -(R[0][j] * p[0] + R[1][j] * p[1] + R[2][j] * p[2]);
        }
        double[] camDown = R[1];
        double[] camFwd = R[2];

        // The robot in wall axes, from the tape measurements
        double[] robot = {sideways, tagHeight, -distance};
        double[] up = {0, -1, 0};
        double[] fwd = backToTags ? new double[]{0, 0, -1} : new double[]{0, 0, 1};
        double[] right = backToTags ? new double[]{-1, 0, 0} : new double[]{1, 0, 0};

        double[] rel = sub(cam, robot);
        return new double[][]{
                {dot(rel, right), dot(rel, fwd), dot(rel, up)},
                {dot(camFwd, right), dot(camFwd, fwd), dot(camFwd, up)},
                {dot(camDown, right), dot(camDown, fwd), dot(camDown, up)}};
    }

    private void show() {
        telemetry.addData("Robot placed", "%.1f in out, %.1f in sideways, tags %.1f in up, %s to tags",
                CameraPoseSettings.ROBOT_DISTANCE_IN, CameraPoseSettings.ROBOT_SIDEWAYS_IN,
                CameraPoseSettings.TAG_HEIGHT_IN, CameraPoseSettings.BACK_TO_TAGS ? "back" : "front");
        telemetry.addData("Seeing", lastCluster);
        telemetry.addData("Frames averaged", samples);
        if (samples == 0) {
            telemetry.addLine("\nNo hive tag cluster in view yet.");
            telemetry.update();
            return;
        }
        double[] pos = new double[3];
        double spread = 0;
        for (int i = 0; i < 3; i++) {
            pos[i] = posSum[i] / samples;
            spread = Math.max(spread, Math.sqrt(Math.max(0, posSqSum[i] / samples - pos[i] * pos[i])));
        }
        double[] ypr = anglesFrom(fwdSum, downSum);

        telemetry.addLine("\n== The camera on the robot ==");
        telemetry.addData("x (right +)", "%.2f in", pos[0]);
        telemetry.addData("y (forward +)", "%.2f in", pos[1]);
        telemetry.addData("z (height)", "%.2f in   <- check with a tape", pos[2]);
        if (ypr == null) {
            telemetry.addLine("Camera points straight up/down: angles can't be worked out.");
        } else {
            telemetry.addData("yaw", "%.1f deg (180 = faces backward)", ypr[0]);
            telemetry.addData("pitch", "%.1f deg (-90 = level)", ypr[1]);
            telemetry.addData("roll", "%.1f deg (0 = upright)", ypr[2]);
            telemetry.addData("Wobble", "%.2f in %s", spread, spread < 0.5 ? "(steady)" : "(shaky: keep still / closer)");
            telemetry.addLine("\nCopy into CameraPoseSettings:");
            telemetry.addLine(String.format("CAMERA_X_IN = %.2f, CAMERA_Y_IN = %.2f, CAMERA_Z_IN = %.2f,",
                    pos[0], pos[1], pos[2]));
            telemetry.addLine(String.format("CAMERA_YAW_DEG = %.1f, CAMERA_PITCH_DEG = %.1f, CAMERA_ROLL_DEG = %.1f",
                    ypr[0], ypr[1], ypr[2]));
        }
        telemetry.addLine("\nA = start the average over");
        telemetry.update();
    }

    /*
     * The SDK's setCameraPose turns yaw/pitch/roll into a rotation as Z (yaw), then X (pitch),
     * then Z (roll), whose columns are the camera's right, down and forward in robot axes.
     * This undoes that. Returns null when the camera points straight up or down.
     */
    static double[] anglesFrom(double[] fwdSum, double[] downSum) {
        double[] f = normalize(fwdSum);
        if (f == null) {
            return null;
        }
        double[] dn = normalize(sub(downSum, scale(f, dot(downSum, f))));
        if (dn == null) {
            return null;
        }
        double[] r = cross(dn, f);                  // camera right = down x forward
        // M columns: r, dn, f.  M[row][col]
        double m22 = f[2], m02 = f[0], m12 = f[1], m20 = r[2], m21 = dn[2];
        double b = -Math.acos(Math.max(-1, Math.min(1, m22)));
        double sb = Math.sin(b);
        if (Math.abs(sb) < 1e-6) {
            return null;
        }
        double a = Math.atan2(m02 / sb, -m12 / sb);
        double c = Math.atan2(m20 / sb, m21 / sb);
        double yaw = Math.toDegrees(a);
        if (yaw <= -179.95) {
            yaw += 360;          // show "180", not "-180" (the same direction)
        }
        return new double[]{yaw, Math.toDegrees(b), Math.toDegrees(c)};
    }

    private static double dot(double[] a, double[] b) {
        return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
    }

    private static double[] sub(double[] a, double[] b) {
        return new double[]{a[0] - b[0], a[1] - b[1], a[2] - b[2]};
    }

    private static double[] scale(double[] a, double k) {
        return new double[]{a[0] * k, a[1] * k, a[2] * k};
    }

    private static double[] cross(double[] a, double[] b) {
        return new double[]{a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
    }

    private static double[] normalize(double[] a) {
        double n = Math.sqrt(dot(a, a));
        return n < 1e-9 ? null : new double[]{a[0] / n, a[1] / n, a[2] / n};
    }
}
