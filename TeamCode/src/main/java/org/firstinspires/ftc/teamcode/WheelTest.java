package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

/*
 * Spins one wheel at a time so you can check each motor and its encoder.
 * Put the robot up on a box so the wheels are off the ground.
 *
 *   Hold X = front left     Hold Y = front right
 *   Hold A = back left      Hold B = back right
 *   Also hold Left Bumper to spin the wheel backward.
 *
 * Motor directions match driver.java, so with positive power every wheel should roll
 * the same way. Telemetry shows each wheel's power and the encoder count on its port.
 */
@TeleOp(name = "Wheel Test", group = "Test")
public class WheelTest extends LinearOpMode {

    private static final double TEST_POWER = 0.3;

    @Override
    public void runOpMode() {
        DcMotorEx frontLeft = hardwareMap.get(DcMotorEx.class, "front_left");
        DcMotorEx frontRight = hardwareMap.get(DcMotorEx.class, "front_right");
        DcMotorEx backLeft = hardwareMap.get(DcMotorEx.class, "back_left");
        DcMotorEx backRight = hardwareMap.get(DcMotorEx.class, "back_right");
        frontRight.setDirection(DcMotorEx.Direction.REVERSE);
        backRight.setDirection(DcMotorEx.Direction.REVERSE);

        DcMotorEx[] motors = {frontLeft, frontRight, backLeft, backRight};
        String[] names = {"Front Left (X)", "Front Right (Y)", "Back Left (A)", "Back Right (B)"};
        for (DcMotorEx motor : motors) {
            motor.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
            motor.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        }

        telemetry.addLine("Wheels off the ground, then press Play.");
        telemetry.addLine("X = FL, Y = FR, A = BL, B = BR, Left Bumper = backward");
        telemetry.update();
        waitForStart();

        while (opModeIsActive()) {
            boolean[] held = {gamepad1.x, gamepad1.y, gamepad1.a, gamepad1.b};
            double power = gamepad1.left_bumper ? -TEST_POWER : TEST_POWER;

            for (int i = 0; i < motors.length; i++) {
                motors[i].setPower(held[i] ? power : 0);
                telemetry.addData(names[i], "%s  power %.2f  encoder %d",
                        held[i] ? "SPINNING" : "        ", motors[i].getPower(),
                        motors[i].getCurrentPosition());
            }
            telemetry.addLine();
            telemetry.addLine("Positive power: every wheel should roll the same way.");
            telemetry.addLine("Each wheel's encoder should count on its OWN line. If a back wheel");
            telemetry.addLine("counts on the other back line, the back cables are crossed again.");
            telemetry.update();
        }
    }
}
