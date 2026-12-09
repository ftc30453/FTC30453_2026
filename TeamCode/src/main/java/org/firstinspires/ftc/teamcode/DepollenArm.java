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
    public static double STOWED_POSITION = 0.20;

    // Deployed position (Swung forward > 90 degrees into working position)
    public static double DEPLOYED_POSITION = 0.66;

    // State tracking
    private boolean isDeployed = false;
    private double currentPosition = STOWED_POSITION;

    // Edge detection for buttons
    private boolean aWasDown = false;
    private boolean dpadUpWasDown = false;
    private boolean dpadDownWasDown = false;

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
     * Controls the depollen arm position using Gamepad 2:
     * - Press 'A': Toggles between STOWED (0.05) and DEPLOYED (0.55).
     * - Press 'D-Pad Up': Nudges position BACK/UPRIGHT in small 0.02 steps.
     * - Press 'D-Pad Down': Nudges position FORWARD in small 0.02 steps.
     */
    public void control(Gamepad gamepad) {
        control(gamepad.a, gamepad.dpad_up, gamepad.dpad_down);
    }

    /**
     * Flexible control method allowing custom button mapping.
     */
    public void control(boolean toggleButton, boolean stepBackButton, boolean stepForwardButton) {
        // Toggle state when 'A' is pressed
        if (toggleButton && !aWasDown) {
            isDeployed = !isDeployed;
            currentPosition = isDeployed ? DEPLOYED_POSITION : STOWED_POSITION;
        }
        aWasDown = toggleButton;

        // Step fine-tuning using D-Pad
        if (stepBackButton && !dpadUpWasDown) {
            currentPosition = Math.max(0.0, currentPosition - 0.02);
        }
        dpadUpWasDown = stepBackButton;

        if (stepForwardButton && !dpadDownWasDown) {
            currentPosition = Math.min(1.0, currentPosition + 0.02);
        }
        dpadDownWasDown = stepForwardButton;

        if (armServo != null) {
            armServo.setPosition(currentPosition);

            telemetry.addData("Depollen Arm", "%s (Pos: %.2f)  [D-Pad Up/Down to fine tune]",
                    isDeployed ? "DEPLOYED" : "STOWED", currentPosition);
        } else {
            telemetry.addData("Depollen Arm", "DISABLED (add 'depollen_arm' to Driver Hub config)");
        }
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
