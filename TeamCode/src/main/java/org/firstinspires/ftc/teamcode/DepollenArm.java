package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.Map;

/**
 * Controller for the depollen lever arm servo.
 * Configured as "depollen_arm" in the FTC Driver Station Robot Configuration.
 */
public class DepollenArm {
    private final Telemetry telemetry;
    private final Servo armServo;

    // --- Tunable Servo Positions ---
    // Stowed position (Upright position when not in use)
    public static double STOWED_POSITION = 0.18;

    // Deployed position (Swung forward into working position)
    public static double DEPLOYED_POSITION = 0.64;

    // State tracking
    private boolean isDeployed = false;
    private double currentPosition = STOWED_POSITION;

    // Edge detection for toggle button
    private boolean buttonWasDown = false;

    public DepollenArm(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;

        Servo tempServo = null;
        try {
            // First try exact match
            tempServo = hardwareMap.get(Servo.class, "depollen_arm");
        } catch (Exception e) {
            // If exact match failed, try case-insensitive match
            for (Map.Entry<String, Servo> entry : hardwareMap.servo.entrySet()) {
                if (entry.getKey().equalsIgnoreCase("depollen_arm") ||
                    entry.getKey().equalsIgnoreCase("depollenarm") ||
                    entry.getKey().toLowerCase().contains("depollen")) {
                    tempServo = entry.getValue();
                    break;
                }
            }
        }

        if (tempServo != null) {
            tempServo.setPosition(STOWED_POSITION);
        } else {
            // Log all configured Servos and CRServos for debugging
            StringBuilder positionalServos = new StringBuilder();
            for (Map.Entry<String, Servo> entry : hardwareMap.servo.entrySet()) {
                if (positionalServos.length() > 0) positionalServos.append(", ");
                positionalServos.append("\"").append(entry.getKey()).append("\"");
            }

            StringBuilder continuousServos = new StringBuilder();
            for (Map.Entry<String, CRServo> entry : hardwareMap.crservo.entrySet()) {
                if (continuousServos.length() > 0) continuousServos.append(", ");
                continuousServos.append("\"").append(entry.getKey()).append("\"");
            }

            telemetry.addData("CFG ERR", "depollen_arm not found!");
            telemetry.addData("Positional Servos", positionalServos.length() > 0 ? positionalServos.toString() : "(none)");
            telemetry.addData("Continuous Servos", continuousServos.length() > 0 ? continuousServos.toString() : "(none)");
        }

        this.armServo = tempServo;
    }

    /**
     * Toggles arm between STOWED (0.18) and DEPLOYED (0.64) using a single toggle button.
     */
    public void control(boolean toggleButton) {
        if (toggleButton && !buttonWasDown) {
            isDeployed = !isDeployed;
            currentPosition = isDeployed ? DEPLOYED_POSITION : STOWED_POSITION;
        }
        buttonWasDown = toggleButton;

        if (armServo != null) {
            armServo.setPosition(currentPosition);

            telemetry.addData("Depollen Arm", "%s (Pos: %.2f)",
                    isDeployed ? "DEPLOYED" : "STOWED", currentPosition);
        } else {
            telemetry.addData("Depollen Arm", "DISABLED (add 'depollen_arm' to Driver Hub config)");
        }
    }

    /**
     * Controls arm position using a Gamepad (defaults to button 'A').
     */
    public void control(Gamepad gamepad) {
        control(gamepad.a);
    }

    public boolean isDeployed() {
        return isDeployed;
    }

    public void setDeployed(boolean deployed) {
        this.isDeployed = deployed;
        this.currentPosition = isDeployed ? DEPLOYED_POSITION : STOWED_POSITION;
        if (armServo != null) {
            armServo.setPosition(currentPosition);
        }
    }
}
