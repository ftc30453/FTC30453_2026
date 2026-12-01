package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

/*
 * Tunes the shooter's speed controller (PIDF) live from the dashboard, so the wheel gets back to
 * speed fast after each ball without wobbling. Open the dashboard on a laptop on the robot's Wi-Fi
 * (http://192.168.43.1:8080/dash):
 *   - Configuration panel: "ShooterTuning" has P, I, D, F, TARGET_RPM... Edit a number and
 *     press Enter (or the save button): the shooter uses it right away.
 *   - Graph panel: pick "shooter rpm" and "target rpm".
 *
 * Gamepad 1:
 *   A = shooter on/off       X (hold) = feed balls       D-pad up/down = target +-100 rpm
 *   Y = measure top speed (runs the wheel flat out for 3 s, then suggests F, P and I)
 *   Right bumper = step test on/off (target jumps between TARGET_RPM and a lower speed every
 *                  STEP_PERIOD_S seconds, to see how fast it responds without balls)
 *
 * How to tune:
 *   1. Press Y with no balls loaded. Copy the suggested F, P, I into the Configuration panel.
 *   2. Press A. The rpm should sit on the target. Too low and steady -> raise F a little.
 *   3. Feed balls (X). Watch "last dip" and "last recovery". Raise P until recovery is quick;
 *      if the rpm overshoots or wobbles, lower P (or add a small D). I removes a steady error.
 *   4. Paste the "Put in shooter.java" numbers into shooter.java, set USE_TUNED_PIDF = true,
 *      and deploy. Teleop and all autos then use them.
 */
@Config
@TeleOp(name = "Shooter Tuning", group = "Test")
public class ShooterTuning extends LinearOpMode {

    // ---- Live-editable from the dashboard's Configuration panel ----
    public static double TARGET_RPM = 2678;            // 2678 rpm = 1250 ticks/s, the (4, 6) shot (goBILDA's)
    public static double P = Double.NaN, I = Double.NaN, D = Double.NaN, F = Double.NaN;
    public static double FEEDER_POWER = 1.0;
    public static double STEP_LOW_FRACTION = 0.8;      // step test drops to this fraction of TARGET_RPM
    public static double STEP_PERIOD_S = 2.0;

    private static final double TICKS_PER_REV = 28;

    private static double rpmToTicks(double rpm) { return rpm * TICKS_PER_REV / 60; }
    private static double ticksToRpm(double tps) { return tps * 60 / TICKS_PER_REV; }

    @Override
    public void runOpMode() {
        DcMotorEx wheel = hardwareMap.get(DcMotorEx.class, "shooter");
        CRServo feeder = hardwareMap.get(CRServo.class, "feeder_motor");
        wheel.setDirection(DcMotor.Direction.FORWARD);
        wheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        // FLOAT: the flywheel coasts down instead of being braked hard when it stops
        wheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooter.applyTunedPidf(wheel);

        // Start from whatever the motor is using now (tuned numbers, or the hub's defaults)
        PIDFCoefficients now = wheel.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
        if (Double.isNaN(P)) { P = now.p; I = now.i; D = now.d; F = now.f; }
        double[] applied = {Double.NaN, Double.NaN, Double.NaN, Double.NaN};

        FtcDashboard dashboard = FtcDashboard.getInstance();
        boolean spinning = false, stepTest = false;
        boolean aWas = false, yWas = false, rbWas = false, upWas = false, downWas = false;
        double measuredMaxTicks = Double.NaN;

        // Dip / recovery after a ball: how far the wheel dropped and how long it took to get back
        double toleranceRpm = ticksToRpm(shooter.SPEED_TOLERANCE);
        boolean wasAtSpeed = false;
        long dipStartMs = 0;
        double dipLowestRpm = 0, lastDipRpm = Double.NaN, lastRecoveryMs = Double.NaN;
        long stepStartMs = System.currentTimeMillis();

        telemetry.addLine("Shooter Tuning: press START, then open the dashboard. Instructions are in ShooterTuning.java.");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            long nowMs = System.currentTimeMillis();

            // New numbers typed in the dashboard -> give them to the motor
            if (P != applied[0] || I != applied[1] || D != applied[2] || F != applied[3]) {
                wheel.setVelocityPIDFCoefficients(P, I, D, F);
                applied = new double[]{P, I, D, F};
            }

            // ---- Buttons ----
            if (gamepad1.a && !aWas) spinning = !spinning;
            if (gamepad1.right_bumper && !rbWas) { stepTest = !stepTest; stepStartMs = nowMs; }
            if (gamepad1.dpad_up && !upWas) TARGET_RPM += 100;
            if (gamepad1.dpad_down && !downWas) TARGET_RPM = Math.max(0, TARGET_RPM - 100);
            boolean measure = gamepad1.y && !yWas;
            aWas = gamepad1.a; rbWas = gamepad1.right_bumper; yWas = gamepad1.y;
            upWas = gamepad1.dpad_up; downWas = gamepad1.dpad_down;

            if (measure) {
                measuredMaxTicks = measureTopSpeed(wheel);
                continue;
            }

            double targetRpm = TARGET_RPM;
            if (stepTest && ((nowMs - stepStartMs) / (long) (STEP_PERIOD_S * 1000)) % 2 == 1) {
                targetRpm = TARGET_RPM * STEP_LOW_FRACTION;
            }
            if (!spinning) targetRpm = 0;
            wheel.setVelocity(rpmToTicks(targetRpm));
            feeder.setPower(gamepad1.x ? FEEDER_POWER : 0);

            double rpm = ticksToRpm(wheel.getVelocity());
            boolean atSpeed = spinning && Math.abs(rpm - targetRpm) <= toleranceRpm;
            if (spinning && wasAtSpeed && !atSpeed) {          // a ball (or a step) knocked it off speed
                dipStartMs = nowMs;
                dipLowestRpm = rpm;
            }
            if (spinning && !atSpeed) dipLowestRpm = Math.min(dipLowestRpm, rpm);
            if (spinning && !wasAtSpeed && atSpeed && dipStartMs > 0) {   // back at speed
                lastRecoveryMs = nowMs - dipStartMs;
                lastDipRpm = targetRpm - dipLowestRpm;
                dipStartMs = 0;
            }
            wasAtSpeed = atSpeed;

            // ---- Driver Station ----
            telemetry.addLine("A = on/off   X = feed   Y = measure top speed   RB = step test   D-pad = target");
            telemetry.addData("Shooter", "%s%s", spinning ? "ON" : "off", stepTest ? " (step test)" : "");
            telemetry.addData("Speed", "%.0f / %.0f rpm  %s", rpm, targetRpm, atSpeed ? "AT SPEED" : "");
            telemetry.addData("Last dip", Double.isNaN(lastDipRpm) ? "-" : String.format("%.0f rpm", lastDipRpm));
            telemetry.addData("Last recovery", Double.isNaN(lastRecoveryMs) ? "-" : String.format("%.0f ms", lastRecoveryMs));
            telemetry.addData("PIDF now", "P %.2f  I %.2f  D %.2f  F %.2f", P, I, D, F);
            if (!Double.isNaN(measuredMaxTicks)) {
                double f = 32767 / measuredMaxTicks;
                telemetry.addData("Top speed", "%.0f rpm -> try F %.2f, P %.2f, I %.2f, D 0",
                        ticksToRpm(measuredMaxTicks), f, 0.1 * f, 0.01 * f);
            }
            telemetry.addLine("Put in shooter.java (and set USE_TUNED_PIDF = true):");
            telemetry.addLine(String.format("  PIDF_P = %.3f;  PIDF_I = %.3f;  PIDF_D = %.3f;  PIDF_F = %.3f;", P, I, D, F));
            telemetry.update();

            // ---- Dashboard graph ----
            TelemetryPacket packet = new TelemetryPacket();
            packet.put("shooter rpm", rpm);
            packet.put("target rpm", targetRpm);
            packet.put("error rpm", targetRpm - rpm);
            packet.put("feeding", gamepad1.x ? 1 : 0);
            if (!Double.isNaN(lastDipRpm)) packet.put("last dip rpm", lastDipRpm);
            if (!Double.isNaN(lastRecoveryMs)) packet.put("last recovery ms", lastRecoveryMs);
            dashboard.sendTelemetryPacket(packet);
        }
        wheel.setVelocity(0);
        feeder.setPower(0);
    }

    // Runs the wheel flat out (no speed control) for 3 s and returns the fastest speed seen, in ticks/s
    private double measureTopSpeed(DcMotorEx wheel) {
        wheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        wheel.setPower(1);
        double max = 0;
        long end = System.currentTimeMillis() + 3000;
        while (opModeIsActive() && System.currentTimeMillis() < end) {
            max = Math.max(max, wheel.getVelocity());
            telemetry.addData("Measuring top speed", "%.0f rpm", ticksToRpm(max));
            telemetry.update();
            TelemetryPacket packet = new TelemetryPacket();
            packet.put("shooter rpm", ticksToRpm(wheel.getVelocity()));
            FtcDashboard.getInstance().sendTelemetryPacket(packet);
        }
        wheel.setPower(0);
        wheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        return max;
    }
}
