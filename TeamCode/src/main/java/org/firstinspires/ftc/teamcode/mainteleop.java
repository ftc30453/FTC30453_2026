package org.firstinspires.ftc.teamcode;
//cd /c/Users/luoai/code/robot_detector && py pull_recordings.py
//use after running code on control hub, use robot wifi
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;
//DON'T touch this
@TeleOp(name=" Manual Control", group="Linear Opmode")
public class mainteleop extends LinearOpMode {

    private driver driver;
    private intaker intaker;
    private shooter shooter;
    private DepollenArm depollenArm;

    @Override
    public void runOpMode() throws InterruptedException {
        driver = new driver(hardwareMap, telemetry);
        intaker intaker = new intaker(hardwareMap, telemetry);
        shooter = new shooter(hardwareMap, telemetry);
        depollenArm = new DepollenArm(hardwareMap, telemetry);

        // Intake Mechanism

        ElapsedTime runtime = new ElapsedTime();

        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();
        runtime.reset();

        while (opModeIsActive()) {

            driver.drive(gamepad1);
            shooter.shoot(gamepad1);
            intaker.intake(gamepad1);
            // On single-player gamepad1: Right Stick Click (R3) toggles depollen arm
            // to avoid clashing with A (shot switch) or D-Pad (precision drive)
            depollenArm.control(gamepad1.right_stick_button, false, false);

            // --- DASHBOARD ---
            telemetry.addData("Status", "Run Time: " + runtime);
            telemetry.update();
        }
    }
}
