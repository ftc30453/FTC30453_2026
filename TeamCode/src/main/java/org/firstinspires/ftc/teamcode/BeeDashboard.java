package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;

/*
 * The Grumbling Bees' FTC Dashboard view: a honeycomb field with the hives, the robot drawn as a
 * bee where it really is, its path, and a shooter speed bar. It also sends the numbers the
 * dashboard's Graph view can plot (shooter rpm against its target, position, heading).
 *
 * Open it on a laptop connected to the robot's Wi-Fi: http://192.168.43.1:8080/dash
 * In the Graph view, pick "shooter rpm" and "shooter target rpm" to graph them live.
 *
 * Positions use AutoBase's coordinates: x, y in inches from the bottom-left field corner
 * (red side, audience side), heading in degrees with 0 = far wall, 90 = red side (REAL heading).
 */
public final class BeeDashboard {

    public static final String TEAM_NAME = "GRUMBLING BEES";
    public static final String TEAM_NUMBER = "30453";

    // shooter.java / AutoBase set these every loop, in ticks per second
    public static double shooterSpeed = 0;
    public static double shooterTarget = 0;
    // Feeder power right now (for the match log), and where an auto is driving to (NaN = nowhere)
    public static double feederPower = 0;
    public static double goalX = Double.NaN, goalY = Double.NaN;
    // Shooter motor: 28 encoder ticks per revolution
    private static final double SHOOTER_TICKS_PER_REV = 28;

    // Colors
    private static final String HONEY = "#FFC107";
    private static final String HONEY_DARK = "#C68A00";
    private static final String COMB_BG = "#1E1609";
    private static final String COMB_LINE = "#4A3712";
    private static final String BEE_BLACK = "#16120A";

    // Robot path, newest last
    private static final int TRAIL_MAX = 250;
    private static final double TRAIL_STEP_IN = 1.5;
    private static final double[] trailX = new double[TRAIL_MAX];
    private static final double[] trailY = new double[TRAIL_MAX];
    private static int trailCount = 0;

    private static final double ROBOT_SIZE_IN = 18;
    private static final double HALF_FIELD = 72;

    private BeeDashboard() {}

    // Start a fresh path (call when an OpMode starts)
    public static void reset() {
        trailCount = 0;
        shooterSpeed = 0;
        shooterTarget = 0;
        feederPower = 0;
        goalX = Double.NaN;
        goalY = Double.NaN;
    }

    // Start a fresh path and a new match log file named after the OpMode (see MatchLogger)
    public static void startLog(String opModeName) {
        reset();
        MatchLogger.start(opModeName);
    }

    // Mark a moment in the match log (e.g. "play", "arrived"), with where the robot is
    public static void logEvent(String mode, double x, double y, double headingDeg, String event) {
        MatchLogger.row(mode, x, y, headingDeg, shooterRpm(), shooterTargetRpm(), feederPower,
                goalX, goalY, null, event);
    }

    public static double shooterRpm() { return shooterSpeed * 60 / SHOOTER_TICKS_PER_REV; }
    public static double shooterTargetRpm() { return shooterTarget * 60 / SHOOTER_TICKS_PER_REV; }

    // Send one update: the field drawing plus the numbers for the Graph view.
    // mode = "TELEOP" or "AUTO"; status = a short line of text, or null.
    public static void send(String mode, double x, double y, double headingDeg, String status) {
        MatchLogger.row(mode, x, y, headingDeg, shooterRpm(), shooterTargetRpm(), feederPower,
                goalX, goalY, status, null);
        addToTrail(x, y);

        TelemetryPacket packet = new TelemetryPacket(false);   // false: we draw our own field
        packet.addLine(">> " + TEAM_NAME + "  #" + TEAM_NUMBER + " <<");
        packet.put("shooter rpm", Math.round(shooterRpm()));
        packet.put("shooter target rpm", Math.round(shooterTargetRpm()));
        packet.put("col", round2(x / 24 + 0.5));
        packet.put("row", round2(y / 24 + 0.5));
        packet.put("heading deg", Math.round(headingDeg));
        packet.put("mode", mode);
        if (status != null) packet.put("status", status);

        Canvas c = packet.fieldOverlay();
        // Banner and speed bar first, so the robot always shows on top of them
        drawField(c);
        drawBanner(c, mode, status);
        drawShooterBar(c);
        drawTrail(c);
        drawBee(c, x, y, headingDeg);

        FtcDashboard.getInstance().sendTelemetryPacket(packet);
    }

    // ---- Coordinates ----
    // The dashboard's field frame: origin at the center, +x points UP the screen (far wall),
    // +y points LEFT (red side). Ours: x to the right (blue side), y up (far wall), from the corner.
    private static double dashX(double x, double y) { return y - HALF_FIELD; }
    private static double dashY(double x, double y) { return HALF_FIELD - x; }
    // Same, for points measured from the field center like the simulator's field.json
    private static double cX(double cx, double cy) { return cy; }
    private static double cY(double cx, double cy) { return -cx; }

    // ---- Drawing ----
    private static void drawField(Canvas c) {
        c.setAlpha(1);
        c.setFill(COMB_BG);
        c.fillRect(-HALF_FIELD, -HALF_FIELD, 2 * HALF_FIELD, 2 * HALF_FIELD);

        // Honeycomb
        c.setStroke(COMB_LINE);
        c.setStrokeWidth(1);
        double r = 12;                       // hexagon radius in inches
        double w = 1.5 * r, h = Math.sqrt(3) * r;
        for (int i = 0; i * w <= 2 * HALF_FIELD + r; i++) {
            for (int j = -1; j * h <= 2 * HALF_FIELD + h; j++) {
                double cx = -HALF_FIELD + i * w;
                double cy = -HALF_FIELD + j * h + (i % 2 == 1 ? h / 2 : 0);
                hexagon(c, cx, cy, r);
            }
        }

        // Tile seams
        c.setAlpha(0.35);
        c.setStroke(HONEY_DARK);
        c.drawGrid(0, 0, 144, 144, 7, 7);
        c.setAlpha(1);

        // Alliance walls
        c.setStrokeWidth(3);
        c.setStroke("#E53935");
        c.strokeLine(cX(-72, -72), cY(-72, -72), cX(-72, 72), cY(-72, 72));
        c.setStroke("#3D5AFE");
        c.strokeLine(cX(72, -72), cY(72, -72), cX(72, 72), cY(72, 72));
        c.setStrokeWidth(1);

        // Field elements, same layout as the simulator's field.json (inches from the center)
        rect(c, -66, 36, 12, 24, "#d32f2fbb");      // loading zone red
        rect(c, 66, -36, 12, 24, "#5c6bffbb");      // loading zone blue
        rect(c, -60, -70.5, 24, 3, "#ff1f1fee");    // garden red
        rect(c, 60, 70.5, 24, 3, "#5c6bffee");      // garden blue
        polygon(c, new double[][]{{-24, 8}, {-2.4, 8}, {-2.4, 22.8}, {-13.2, 26}, {-24, 22.8}}, "#c62828dd");
        polygon(c, new double[][]{{-24, -19.6}, {-2.4, -19.6}, {-2.4, -6}, {-13.2, -2.8}, {-24, -6}}, "#c62828dd");
        polygon(c, new double[][]{{24, -8}, {2.4, -8}, {2.4, -22.8}, {13.2, -26}, {24, -22.8}}, "#283593dd");
        polygon(c, new double[][]{{24, 19.6}, {2.4, 19.6}, {2.4, 6}, {13.2, 2.8}, {24, 6}}, "#283593dd");
        rect(c, 0.7, -0.4, 27, 8, "#e8d77aee");     // BIOBUZZ
        rect(c, -24.8, 1.6, 1.5, 42, "#e0e0e0cc");
        rect(c, 24.8, -1.6, 1.5, 42, "#e0e0e0cc");
        double[][] red = {{-21.2, -10}, {-17.6, -10}, {-14, -10}};
        double[][] blue = {{14.8, 10}, {18.4, 10}, {22, 10}};
        c.setFill("#e53935");
        for (double[] p : red) c.fillCircle(cX(p[0], p[1]), cY(p[0], p[1]), 2.5);
        c.setFill("#3d5afe");
        for (double[] p : blue) c.fillCircle(cX(p[0], p[1]), cY(p[0], p[1]), 2.5);
        c.setFill("#c9a227ee");
        double[][] posts = {{-24, 69}, {69, 24}, {-69, -24}, {24, -69}};
        for (double[] p : posts) c.fillCircle(cX(p[0], p[1]), cY(p[0], p[1]), 4);
    }

    private static void drawTrail(Canvas c) {
        if (trailCount < 2) return;
        double[] xs = new double[trailCount], ys = new double[trailCount];
        for (int i = 0; i < trailCount; i++) {
            xs[i] = dashX(trailX[i], trailY[i]);
            ys[i] = dashY(trailX[i], trailY[i]);
        }
        c.setAlpha(0.8);
        c.setStroke(HONEY);
        c.setStrokeWidth(2);
        c.strokePolyline(xs, ys);
        c.setStrokeWidth(1);
        c.setAlpha(1);
    }

    // The robot as a bee: yellow body with black stripes, head at the front, wings at the sides,
    // and an orange arrow at the back for the shooter.
    private static void drawBee(Canvas c, double x, double y, double headingDeg) {
        double s = ROBOT_SIZE_IN / 2;
        double h = Math.toRadians(headingDeg);
        // Robot frame: f = forward, r = right. Forward = (-sin h, cos h), right = (cos h, sin h).
        double fx = -Math.sin(h), fy = Math.cos(h), rx = Math.cos(h), ry = Math.sin(h);

        // Wings
        c.setAlpha(0.55);
        c.setFill("#E3F2FD");
        beeCircle(c, x, y, fx, fy, rx, ry, 2, -s - 3, 5);
        beeCircle(c, x, y, fx, fy, rx, ry, 2, s + 3, 5);
        c.setAlpha(1);

        // Body and stripes
        beeQuad(c, x, y, fx, fy, rx, ry, -s, s, -s, s, HONEY);
        beeQuad(c, x, y, fx, fy, rx, ry, 1, 4, -s, s, BEE_BLACK);
        beeQuad(c, x, y, fx, fy, rx, ry, -5, -2, -s, s, BEE_BLACK);
        c.setStroke(BEE_BLACK);
        c.setStrokeWidth(2);
        double[][] body = corners(x, y, fx, fy, rx, ry, -s, s, -s, s);
        c.strokePolygon(body[0], body[1]);
        c.setStrokeWidth(1);

        // Head and eyes at the front
        c.setFill(BEE_BLACK);
        beeCircle(c, x, y, fx, fy, rx, ry, s - 1.5, 0, 3.5);
        c.setFill("#FFFFFF");
        beeCircle(c, x, y, fx, fy, rx, ry, s - 0.5, -1.6, 0.9);
        beeCircle(c, x, y, fx, fy, rx, ry, s - 0.5, 1.6, 0.9);

        // Shooter at the back: an arrow pointing the way balls leave
        c.setStroke("#FF6D00");
        c.setStrokeWidth(3);
        double[] a = point(x, y, fx, fy, rx, ry, -s, 0), b = point(x, y, fx, fy, rx, ry, -s - 8, 0);
        c.strokeLine(dashX(a[0], a[1]), dashY(a[0], a[1]), dashX(b[0], b[1]), dashY(b[0], b[1]));
        c.setStrokeWidth(1);
        double[] t1 = point(x, y, fx, fy, rx, ry, -s - 12, 0);
        double[] t2 = point(x, y, fx, fy, rx, ry, -s - 7, -3);
        double[] t3 = point(x, y, fx, fy, rx, ry, -s - 7, 3);
        c.setFill("#FF6D00");
        c.fillPolygon(new double[]{dashX(t1[0], t1[1]), dashX(t2[0], t2[1]), dashX(t3[0], t3[1])},
                new double[]{dashY(t1[0], t1[1]), dashY(t2[0], t2[1]), dashY(t3[0], t3[1])});
    }

    // Shooter speed bar along the bottom (audience) edge: green when at speed, orange otherwise
    private static void drawShooterBar(Canvas c) {
        double left = 30, right = 114, bottom = 2.5, top = 6.5;   // inches from the bottom-left corner
        quad(c, left, right, bottom, top, "#000000aa");
        if (shooterTarget > 0) {
            double frac = Math.max(0, Math.min(1.1, shooterSpeed / shooterTarget));
            boolean atSpeed = Math.abs(shooterSpeed - shooterTarget) <= shooter.SPEED_TOLERANCE;
            quad(c, left, left + (right - left) * Math.min(1, frac), bottom, top,
                    atSpeed ? "#00E676" : "#FF9100");
        }
        String label = shooterTarget > 0
                ? String.format("SHOOTER %.0f / %.0f rpm", shooterRpm(), shooterTargetRpm())
                : "SHOOTER off";
        c.setFill("#FFFFFF");
        // Page frame: origin top-left, +y down, inches
        c.fillText(label, left + 2, 144 - bottom - 0.9, "bold 3.2px sans-serif", 0);
    }

    private static void drawBanner(Canvas c, String mode, String status) {
        c.setAlpha(0.75);
        quad(c, 0, 144, 133, 144, BEE_BLACK);
        c.setAlpha(1);
        quad(c, 0, 144, 132.4, 133, HONEY);
        c.setFill(HONEY);
        c.fillText(TEAM_NAME, 4, 8.3, "bold 7px sans-serif", 0);
        c.setFill("#FFFFFF");
        c.fillText("#" + TEAM_NUMBER, 81, 8.3, "bold 7px sans-serif", 0);
        c.setFill(HONEY_DARK);
        c.fillText(mode + (status != null ? "  " + status : ""), 108, 7.6, "bold 3px sans-serif", 0);
    }

    // ---- Helpers ----
    private static void addToTrail(double x, double y) {
        if (trailCount > 0) {
            double dx = x - trailX[trailCount - 1], dy = y - trailY[trailCount - 1];
            if (Math.hypot(dx, dy) < TRAIL_STEP_IN) return;
        }
        if (trailCount == TRAIL_MAX) {
            System.arraycopy(trailX, 1, trailX, 0, TRAIL_MAX - 1);
            System.arraycopy(trailY, 1, trailY, 0, TRAIL_MAX - 1);
            trailCount--;
        }
        trailX[trailCount] = x;
        trailY[trailCount] = y;
        trailCount++;
    }

    private static void hexagon(Canvas c, double cx, double cy, double r) {
        double[] xs = new double[7], ys = new double[7];
        for (int k = 0; k < 7; k++) {
            double a = Math.PI / 3 * k;
            xs[k] = cx + r * Math.cos(a);
            ys[k] = cy + r * Math.sin(a);
        }
        c.strokePolyline(xs, ys);
    }

    // Rectangle from the simulator's field.json: center and size, inches from the field center
    private static void rect(Canvas c, double cx, double cy, double w, double h, String color) {
        polygon(c, new double[][]{{cx - w / 2, cy - h / 2}, {cx + w / 2, cy - h / 2},
                {cx + w / 2, cy + h / 2}, {cx - w / 2, cy + h / 2}}, color);
    }

    private static void polygon(Canvas c, double[][] pts, String color) {
        double[] xs = new double[pts.length], ys = new double[pts.length];
        for (int i = 0; i < pts.length; i++) {
            xs[i] = cX(pts[i][0], pts[i][1]);
            ys[i] = cY(pts[i][0], pts[i][1]);
        }
        c.setFill(color);
        c.fillPolygon(xs, ys);
    }

    // Axis-aligned box in our coordinates (inches from the bottom-left corner)
    private static void quad(Canvas c, double x0, double x1, double y0, double y1, String color) {
        c.setFill(color);
        c.fillPolygon(new double[]{dashX(x0, y0), dashX(x1, y0), dashX(x1, y1), dashX(x0, y1)},
                new double[]{dashY(x0, y0), dashY(x1, y0), dashY(x1, y1), dashY(x0, y1)});
    }

    private static double[] point(double x, double y, double fx, double fy, double rx, double ry,
                                  double f, double r) {
        return new double[]{x + f * fx + r * rx, y + f * fy + r * ry};
    }

    private static double[][] corners(double x, double y, double fx, double fy, double rx, double ry,
                                      double f0, double f1, double r0, double r1) {
        double[][] p = {point(x, y, fx, fy, rx, ry, f1, r0), point(x, y, fx, fy, rx, ry, f1, r1),
                point(x, y, fx, fy, rx, ry, f0, r1), point(x, y, fx, fy, rx, ry, f0, r0)};
        double[] xs = new double[4], ys = new double[4];
        for (int i = 0; i < 4; i++) {
            xs[i] = dashX(p[i][0], p[i][1]);
            ys[i] = dashY(p[i][0], p[i][1]);
        }
        return new double[][]{xs, ys};
    }

    private static void beeQuad(Canvas c, double x, double y, double fx, double fy, double rx, double ry,
                                double f0, double f1, double r0, double r1, String color) {
        double[][] q = corners(x, y, fx, fy, rx, ry, f0, f1, r0, r1);
        c.setFill(color);
        c.fillPolygon(q[0], q[1]);
    }

    private static void beeCircle(Canvas c, double x, double y, double fx, double fy, double rx, double ry,
                                  double f, double r, double radius) {
        double[] p = point(x, y, fx, fy, rx, ry, f, r);
        c.fillCircle(dashX(p[0], p[1]), dashY(p[0], p[1]), radius);
    }

    private static double round2(double v) { return Math.round(v * 100) / 100.0; }
}
