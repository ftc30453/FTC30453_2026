package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

/*
 * Two-driver version of Manual Control. It uses the same driver, shooter and intaker code,
 * so any change to those shows up in both teleops.
 *
 * gamepad1 (driver): left stick drive, right stick X turn, D-pad slow move, Y reset heading,
 *                    Start switch robot/field view,
 *                    Back start/stop camera recording
 * gamepad2 (operator): right trigger shoot (feeds by itself once at speed), left trigger shooter
 *                      reverse, B feed reverse, X feed (only needed if AUTO_FEED is off),
 *                      Y switches between the far (4, 6) and close (4, 5) shot,
 *                      right bumper intake, left bumper intake reverse,
 *                      A (or D-pad Up/Down) toggles/controls the depollen lever arm. See DepollenArm.java.
 */
@TeleOp(name = "Two Player Control", group = "Linear Opmode")
public class TwoPlayerTeleop extends LinearOpMode {

    @Override
    public void runOpMode() {
        driver driver = new driver(hardwareMap, telemetry);
        intaker intaker = new intaker(hardwareMap, telemetry);
        shooter shooter = new shooter(hardwareMap, telemetry);
        DepollenArm depollenArm = new DepollenArm(hardwareMap, telemetry);

        // The operator's Y is free here (Y resets the heading only on the driver's gamepad1),
        // so the close/far switch goes on Y. Manual Control keeps it on A.
        shooter.useYForShotSwitch();

        ElapsedTime runtime = new ElapsedTime();

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();
        runtime.reset();

        while (opModeIsActive()) {

            driver.drive(gamepad1);
            shooter.shoot(gamepad2);
            intaker.intake(gamepad2);
            depollenArm.control(gamepad2);

            telemetry.addData("Status", "Run Time: " + runtime);
            telemetry.update();
        }
    }
}
