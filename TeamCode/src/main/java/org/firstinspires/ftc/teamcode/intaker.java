package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Gamepad;
import org.firstinspires.ftc.robotcore.external.Telemetry;


//ALEX does this one
public class intaker {
    private final Telemetry telemetry;
    // Intake Mechanism
    DcMotorEx intakeMotor;
    // goBILDA 1150 rpm intake motor: full speed in encoder ticks per second
    private static final double MAX_TICKS_PER_SEC = 145.1 * 1150 / 60.0;
    CRServo leftIntakeServo;
    CRServo rightIntakeServo;

    public intaker(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;

        // Intake DC Motor (Vertical)
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intake_motor");

        // Intake Servos (Horizontal)
        leftIntakeServo = hardwareMap.get(CRServo.class, "left_intake");
        rightIntakeServo = hardwareMap.get(CRServo.class, "right_intake");
        // Intake direction: You may need to flip these (REVERSE) depending on your wiring
        intakeMotor.setDirection(DcMotor.Direction.REVERSE);
        leftIntakeServo.setDirection(CRServo.Direction.REVERSE);
        rightIntakeServo.setDirection(CRServo.Direction.FORWARD); // Usually one is reversed to "pull in"

    }

    // Extra intake power while the shooter feeds (goBILDA StarterBot uses 0.5). 0 turns it off.
    private static final double INTAKE_PUSH_WHILE_FEEDING = 0.5;

    public void intake(Gamepad gamepad) {

        double intakePower = 0;

        if (gamepad.right_bumper) {
            intakePower = 1;
        }
        else if (gamepad.left_bumper) {
            intakePower = -1;
        }

        // While the shooter is feeding balls, push the intake forward too (+0.5), like goBILDA's
        // StarterBot: it helps unstick balls in the hopper. Not while reversing the intake.
        // shooter.shoot() runs before this in both teleops, so feederPower is this loop's.
        if (BeeDashboard.feederPower > 0 && intakePower >= 0) {
            intakePower = Math.min(1, intakePower + INTAKE_PUSH_WHILE_FEEDING);
        }

        intakeMotor.setPower(intakePower);
        leftIntakeServo.setPower(intakePower);
        rightIntakeServo.setPower(intakePower);

        // Motor: real speed from its encoder, -1..1 like the drive wheels (1 = full speed).
        // The servos have no encoder, so they show the power they're given.
        telemetry.addData("Intake speed", "motor %+.2f   servos (power) %+.2f",
                intakeMotor.getVelocity() / MAX_TICKS_PER_SEC, intakePower);

    }
}