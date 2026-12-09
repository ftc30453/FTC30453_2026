package org.firstinspires.ftc.teamcode;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.Locale;

/*
 * Saves what the dashboard shows (position, shooter speed, feeder) to a CSV file on the Control Hub,
 * about 20 times a second, so matches can be looked at afterwards, even at a contest where no
 * laptop can connect during the match. One file per OpMode run, in /sdcard/FIRST/matchlogs/.
 *
 * On the computer: match_analysis\match_tools.py pulls the files and turns them into charts and
 * accuracy graphs (see the instructions at the top of that file).
 *
 * BeeDashboard.send() logs a row every loop, so every OpMode that uses the dashboard is logged.
 * In the simulator, set SIM_MATCHLOG_DIR to a folder to get the same files.
 */
public final class MatchLogger {

    private static final String ROBOT_DIR = "/sdcard/FIRST/matchlogs";
    private static final long ROW_EVERY_MS = 50;
    private static final long FLUSH_EVERY_MS = 1000;
    // Keep at most this many logs on the hub (oldest deleted), so it can't fill up
    private static final int MAX_FILES = 200;

    private static BufferedWriter out;
    private static String pendingName;
    private static long lastRowMs, lastFlushMs, startMs;

    private MatchLogger() {}

    // Start a new log; the file is created when the first row arrives. name: e.g. the OpMode's name.
    public static synchronized void start(String name) {
        stop();
        pendingName = name.replaceAll("[^A-Za-z0-9_()+,-]", "_");
        lastRowMs = 0;
    }

    public static synchronized void stop() {
        if (out != null) {
            try { out.close(); } catch (IOException ignored) {}
            out = null;
        }
    }

    // One row of data. Rows closer together than ROW_EVERY_MS are skipped (events never are).
    public static synchronized void row(String mode, double x, double y, double heading,
                                        double shooterRpm, double targetRpm, double feeder,
                                        double goalX, double goalY, String status, String event) {
        long now = System.currentTimeMillis();
        if (event == null && now - lastRowMs < ROW_EVERY_MS) return;
        if (out == null && !open(now)) return;
        lastRowMs = now;
        try {
            out.write(String.format(Locale.US, "%d,%.3f,%s,%.2f,%.2f,%.1f,%.0f,%.0f,%.2f,%s,%s,%s,%s%n",
                    now, (now - startMs) / 1000.0, mode, x, y, heading, shooterRpm, targetRpm, feeder,
                    Double.isNaN(goalX) ? "" : String.format(Locale.US, "%.2f", goalX),
                    Double.isNaN(goalY) ? "" : String.format(Locale.US, "%.2f", goalY),
                    status == null ? "" : status.replace(',', ' '),
                    event == null ? "" : event));
            if (now - lastFlushMs >= FLUSH_EVERY_MS) {
                out.flush();   // so the file is complete even if the OpMode is stopped suddenly
                lastFlushMs = now;
            }
        } catch (IOException e) {
            stop();
        }
    }

    private static boolean open(long now) {
        if (pendingName == null) return false;
        String dirName = System.getenv("SIM_MATCHLOG_DIR");
        File dir = new File(dirName != null && !dirName.isEmpty() ? dirName : ROBOT_DIR);
        if (!dir.isDirectory() && !dir.mkdirs()) {
            pendingName = null;   // nowhere to write (e.g. simulator without SIM_MATCHLOG_DIR)
            return false;
        }
        trimOldFiles(dir);
        try {
            String stamp = new java.text.SimpleDateFormat("yyyyMMdd-HHmmss", Locale.US).format(new java.util.Date(now));
            out = new BufferedWriter(new FileWriter(new File(dir, stamp + "_" + pendingName + ".csv")));
            out.write("# Grumbling Bees match log. x, y in inches from the bottom-left field corner (red side, audience side);"
                    + " heading in degrees, 0 = far wall, 90 = red side.\n");
            out.write("wall_ms,t,mode,x,y,heading,shooter_rpm,target_rpm,feeder,goal_x,goal_y,status,event\n");
            startMs = now;
            lastFlushMs = now;
            pendingName = null;
            return true;
        } catch (IOException e) {
            out = null;
            pendingName = null;
            return false;
        }
    }

    private static void trimOldFiles(File dir) {
        File[] files = dir.listFiles((d, n) -> n.endsWith(".csv"));
        if (files == null || files.length < MAX_FILES) return;
        java.util.Arrays.sort(files, (a, b) -> a.getName().compareTo(b.getName()));
        for (int i = 0; i <= files.length - MAX_FILES; i++) files[i].delete();
    }
}
