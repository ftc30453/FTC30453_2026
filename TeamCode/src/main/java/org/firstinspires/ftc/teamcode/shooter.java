package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.CRServo;
import org.firstinspires.ftc.robotcore.external.Telemetry;


//STEVEN does this one
public class shooter {
    private final Telemetry telemetry;

    DcMotorEx shooterMotor;
    // Feeder / Indexer Motor (if present)
    CRServo feederMotor;

    // ---- Shooter speed control (teleop and AutoBase both use these) ----
    // The shooter runs at a target SPEED (encoder ticks per second), not a power. In RUN_USING_ENCODER
    // the Control Hub measures the wheel and adds power by itself when a ball slows it down.
    // Shooter motor: 28 ticks per rev, 6000 rpm -> 2800 ticks/s flat out.
    static final double MAX_TICKS_PER_SEC = 28 * 6000 / 60.0;
    // Speed for shooting from (4, 6): 1250 ticks/s = 2678 rpm, goBILDA's StarterBot launcher speed
    // (their 2026-2027 mecanum example code). It was 1400 before.
    static final double FAR_SHOT_SPEED = 1250;
    // Speed for shooting from (4, 5), switched on and off in teleop (A in Manual Control, gamepad 2's
    // Y in Two Player Control). Same ratio to the
    // far shot as before (1176 / 1400). Tune this on the field.
    static final double CLOSE_SHOT_SPEED = 1300;
    // The wheel counts as "at speed" within this many ticks/s of the target. A ball going through
    // slows it more than this, so the feeder waits until it has sped back up.
    static final double SPEED_TOLERANCE = 50;

    // Teleop: the feeder runs by itself whenever the right trigger is pulled to the shot's speed
    // and the wheel is at that speed (like goBILDA's StarterBot). Legal per the BIOBUZZ manual:
    // TELEOP only needs DRIVERS to operate the robot, and the driver still decides when to shoot
    // by holding the trigger. false = the feeder waits for X as before.
    static final boolean AUTO_FEED = true;

    // True when the wheel is spinning within SPEED_TOLERANCE of targetSpeed
    static boolean atSpeed(DcMotorEx motor, double targetSpeed) {
        return Math.abs(motor.getVelocity() - targetSpeed) <= SPEED_TOLERANCE;
    }

    // ---- Speed controller tuning (teleop and AutoBase both use these) ----
    // goBILDA's launcher PIDF from their StarterBot example code (P 40, I 0, D 0, F 12.5), made for
    // this launcher. Fine-tune with the "Shooter Tuning" OpMode (Test group) and paste the result
    // here. USE_TUNED_PIDF = false goes back to the Control Hub's defaults.
    static final boolean USE_TUNED_PIDF = true;
    static final double PIDF_P = 40;
    static final double PIDF_I = 0;
    static final double PIDF_D = 0;
    static final double PIDF_F = 12.5;

    // Gives the shooter motor the tuned speed controller (if USE_TUNED_PIDF)
    static void applyTunedPidf(DcMotorEx motor) {
        if (USE_TUNED_PIDF) {
            motor.setVelocityPIDFCoefficients(PIDF_P, PIDF_I, PIDF_D, PIDF_F);
        }
    }

    public shooter(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;
        // Connect motors from HardwareMap
        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooter");

        feederMotor = hardwareMap.get(CRServo.class, "feeder_motor");

        // Motor directions and modes. RUN_USING_ENCODER is what makes setVelocity() hold the speed.
        shooterMotor.setDirection(DcMotor.Direction.FORWARD);
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        applyTunedPidf(shooterMotor);

    }

    // Close (4, 5) or far (4, 6) shot, switched with A (or Y, see useYForShotSwitch). Starts far.
    private boolean closeShot = false;
    private boolean switchWasDown = false;
    private boolean switchOnY = false;

    // Two Player Control: the operator switches close/far with Y instead of A. (In Manual Control
    // everything is on one gamepad, where Y resets the heading, so it stays on A there.)
    public void useYForShotSwitch() {
        switchOnY = true;
    }

    public void shoot(Gamepad gamepad) {
        double targetSpeed = 0;
        double feederPower = 0;

        // Press the switch button to change between the far (4, 6) and the close (4, 5) shot.
        // It stays switched until pressed again.
        boolean switchDown = switchOnY ? gamepad.y : gamepad.a;
        if (switchDown && !switchWasDown) {
            closeShot = !closeShot;
        }
        switchWasDown = switchDown;
        String switchName = switchOnY ? "Y" : "A";
        double shotSpeed = closeShot ? CLOSE_SHOT_SPEED : FAR_SHOT_SPEED;

        // Right trigger spins the shooter up, capped at the shot's speed. Left trigger runs it backwards.
        if (gamepad.right_trigger > 0.1) {
            targetSpeed = Math.min(shotSpeed, gamepad.right_trigger * MAX_TICKS_PER_SEC);
        } else if (gamepad.left_trigger > 0.1) {
            targetSpeed = -Math.min(FAR_SHOT_SPEED, gamepad.left_trigger * MAX_TICKS_PER_SEC);
        }
        shooterMotor.setVelocity(targetSpeed);

        // Feed only when the trigger asks for the shot's speed AND the wheel is really there.
        // If a ball slows the wheel, the feeder stops until it has sped back up, so every ball
        // leaves at the same speed. With AUTO_FEED the feeder runs by itself then (no X needed):
        // pulling the trigger all the way = shoot, a light pull = spin up without shooting.
        // Reverse (B) always wins, to clear a jam.
        double speed = shooterMotor.getVelocity();
        // For the dashboard's shooter rpm graph and speed bar
        BeeDashboard.shooterSpeed = speed;
        BeeDashboard.shooterTarget = targetSpeed;
        boolean triggerAtShot = Math.abs(targetSpeed - shotSpeed) < 1;
        boolean ready = triggerAtShot && atSpeed(shooterMotor, shotSpeed);
        if (gamepad.b) {
            feederPower = -1;
        }
        else if ((ready && AUTO_FEED) || gamepad.x) {
            feederPower = 1;
        }
        feederMotor.setPower(feederPower);
        BeeDashboard.feederPower = feederPower;   // for the match log

        telemetry.addData("Shot", closeShot ? "(4, 5) CLOSE   (" + switchName + " = far)"
                : "(4, 6) FAR   (" + switchName + " = close)");
        telemetry.addData("Shooter Speed", "%.0f / %.0f ticks/s", speed, shotSpeed);
        telemetry.addData("Feeder", gamepad.b ? "REVERSE (B)"
                : gamepad.x ? "FORWARD OVERRIDE (X)"
                : ready ? (AUTO_FEED ? "AUTO FEEDING" : "READY (X = feed)")
                : !triggerAtShot ? "locked: pull the right trigger further"
                : "locked: shooter getting up to speed");
        telemetry.addData("Feeder Power", feederPower);

    }



}
