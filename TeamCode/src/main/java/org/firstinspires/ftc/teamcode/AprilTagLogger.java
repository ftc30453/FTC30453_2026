package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import java.util.List;
import java.util.Locale;

/*
 * AprilTag Logger: shows on the Driver Station whether the camera detects an AprilTag, the whole
 * time it runs, using the same detection as the autos (TagAimer: hive clusters and tags).
 *
 *   NOW:            what is in view right now (red hive / blue hive / any tag, angle)
 *   Over the run:   for the red hive, the blue hive and any tag: how long it was seen and what %
 *                   of the run, how many times it came into view, first and last time seen
 *   Last 15 s:      a timeline, one mark per 0.5 s:  # = seen,  . = not seen
 *
 * Nothing moves: it only reads the camera. Press INIT (the camera starts), then START.
 * Everything is also saved in a match log (MatchLogger, status "tag seen" / "no tag"); the last
 * line holds the summary. On the computer: match_analysis\match_tools.py pull copies it over.
 * The dashboard's Graph can plot "red hive seen" / "blue hive seen" (1 = seen, 0 = not).
 */
@TeleOp(name = "AprilTag Logger", group = "Test")
public class AprilTagLogger extends LinearOpMode {

    private static final long BUCKET_MS = 500;      // one timeline mark per this long
    private static final int TIMELINE_MARKS = 30;   // 30 x 0.5 s = the last 15 s

    /** Running record of one thing (red hive, blue hive, any tag) being seen or not */
    private static final class Tracker {
        final String name;
        long seenMs = 0;           // total time seen
        int timesAppeared = 0;     // how many times it came into view
        long firstSeenMs = -1, lastSeenMs = -1;
        boolean seenNow = false;
        final boolean[] marks = new boolean[TIMELINE_MARKS];
        int markCount = 0;
        boolean seenThisBucket = false;

        Tracker(String name) { this.name = name; }

        void update(boolean seen, long nowMs, long dtMs) {
            if (seen) {
                seenMs += dtMs;
                if (!seenNow) {
                    timesAppeared++;
                }
                if (firstSeenMs < 0) firstSeenMs = nowMs;
                lastSeenMs = nowMs;
                seenThisBucket = true;
            }
            seenNow = seen;
        }

        void endBucket() {
            System.arraycopy(marks, 1, marks, 0, TIMELINE_MARKS - 1);
            marks[TIMELINE_MARKS - 1] = seenThisBucket;
            markCount = Math.min(TIMELINE_MARKS, markCount + 1);
            seenThisBucket = false;
        }

        String timeline() {
            StringBuilder b = new StringBuilder();
            for (int i = TIMELINE_MARKS - markCount; i < TIMELINE_MARKS; i++) b.append(marks[i] ? '#' : '.');
            return b.length() == 0 ? "-" : b.toString();
        }

        String summary(long runMs) {
            if (firstSeenMs < 0) return "NEVER seen";
            return String.format(Locale.US, "seen %.1f of %.1f s (%.0f%%), %d time%s, first %.1f s, last %.1f s",
                    seenMs / 1000.0, runMs / 1000.0, runMs > 0 ? 100.0 * seenMs / runMs : 0,
                    timesAppeared, timesAppeared == 1 ? "" : "s", firstSeenMs / 1000.0, lastSeenMs / 1000.0);
        }
    }

    @Override
    public void runOpMode() {
        TagAimer camera = new TagAimer(hardwareMap);
        telemetry.addLine("AprilTag Logger");
        telemetry.addData("Camera", camera.hasCamera() ? "found - press START"
                : "NOT FOUND: add \"Webcam 1\" to the Robot Controller configuration");
        telemetry.update();
        BeeDashboard.startLog("AprilTagLogger");

        waitForStart();
        long start = System.currentTimeMillis();
        long last = start, bucketStart = start;
        Tracker red = new Tracker("Red hive"), blue = new Tracker("Blue hive"), any = new Tracker("Any tag");
        FtcDashboard dashboard = FtcDashboard.getInstance();

        while (opModeIsActive()) {
            long now = System.currentTimeMillis();
            long t = now - start, dt = now - last;
            last = now;

            List<TagAimer.Sighting> seen = camera.sightings();
            Double redBearing = camera.bearingToHive(true), blueBearing = camera.bearingToHive(false);
            red.update(redBearing != null, t, dt);
            blue.update(blueBearing != null, t, dt);
            any.update(!seen.isEmpty(), t, dt);
            if (now - bucketStart >= BUCKET_MS) {
                red.endBucket();
                blue.endBucket();
                any.endBucket();
                bucketStart = now;
            }

            // ---- Driver Station ----
            telemetry.addData("Running", "%.1f s   camera %s", t / 1000.0, camera.hasCamera() ? "OK" : "NOT FOUND");
            if (seen.isEmpty()) {
                telemetry.addData("NOW", "no AprilTag in view");
            } else {
                telemetry.addData("NOW", "%s%s%s", redBearing != null ? "RED HIVE  " : "",
                        blueBearing != null ? "BLUE HIVE  " : "", redBearing == null && blueBearing == null ? "a tag (not a hive)" : "");
                for (TagAimer.Sighting s : seen) {
                    telemetry.addData("   " + s.label, "%.1f deg %s", Math.abs(s.bearing), s.bearing > 0 ? "left" : "right");
                }
            }
            telemetry.addLine("Over the run:");
            for (Tracker tr : new Tracker[]{red, blue, any}) {
                telemetry.addData("  " + tr.name, tr.summary(t));
            }
            telemetry.addLine("Last 15 s (# seen, . not seen, 0.5 s each):");
            for (Tracker tr : new Tracker[]{red, blue, any}) {
                telemetry.addData("  " + tr.name, tr.timeline());
            }
            telemetry.update();

            // ---- Match log + dashboard graph ----
            String status = (redBearing != null || blueBearing != null) ? "tag seen" : seen.isEmpty() ? "no tag" : "other tag";
            MatchLogger.row("TAGLOG", 0, 0, 0, 0, 0, 0, Double.NaN, Double.NaN,
                    status + (redBearing != null ? " red" : "") + (blueBearing != null ? " blue" : ""), null);
            TelemetryPacket packet = new TelemetryPacket();
            packet.put("red hive seen", redBearing != null ? 1 : 0);
            packet.put("blue hive seen", blueBearing != null ? 1 : 0);
            packet.put("any tag seen", seen.isEmpty() ? 0 : 1);
            dashboard.sendTelemetryPacket(packet);

            sleep(20);
        }

        // The run is over: put the summary in the log's last line (the Driver Station clears at STOP)
        long runMs = System.currentTimeMillis() - start;
        MatchLogger.row("TAGLOG", 0, 0, 0, 0, 0, 0, Double.NaN, Double.NaN,
                "SUMMARY red hive: " + red.summary(runMs) + " | blue hive: " + blue.summary(runMs)
                        + " | any tag: " + any.summary(runMs), "summary");
        MatchLogger.stop();
    }
}
