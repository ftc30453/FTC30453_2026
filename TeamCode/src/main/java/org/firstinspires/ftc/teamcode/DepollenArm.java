package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Controller for the depollen lever arm servo.
 * Configured as "depollen_arm" in the FTC Driver Station Robot Configuration.
 */
public class DepollenArm {
    private final Telemetry telemetry;
    private final Servo armServo;

    // --- Tunable Servo Positions ---
    // Stowed position (Upright position when not in use)
    public static double STOWED_POSITION = 0.0;

    // Deployed position (Swung forward > 90 degrees into working position)
    public static double DEPLOYED_POSITION = 0.85;

    // State tracking
    private boolean isDeployed = false;
    private boolean buttonWasDown = false;

    public DepollenArm(HardwareMap hardwareMap, Telemetry telemetry) {
        this.telemetry = telemetry;

        Servo tempServo = null;
        try {
            tempServo = hardwareMap.get(Servo.class, "depollen_arm");
            tempServo.setPosition(STOWED_POSITION);
        } catch (Exception e) {
            // Hardware device not found in Robot Configuration
            telemetry.addData("WARNING", "depollen_arm NOT found in Robot Configuration!");
        }
        this.armServo = tempServo;
    }

    /**
     * Controls the depollen arm position using default Gamepad 2 buttons:
     * Pressing 'A' toggles state, D-Pad Up stows, D-Pad Down deploys.
     */
    public void control(Gamepad gamepad) {
        control(gamepad.a, gamepad.dpad_up, gamepad.dpad_down);
    }

    /**
     * Flexible control method allowing custom button mapping.
     */
    public void control(boolean toggleButton, boolean stowButton, boolean deployButton) {
        if (toggleButton && !buttonWasDown) {
            isDeployed = !isDeployed;
        }
        buttonWasDown = toggleButton;

        if (stowButton) {
            isDeployed = false; // Stow upright
        } else if (deployButton) {
            isDeployed = true;  // Deploy forward
        }

        if (armServo != null) {
            double targetPosition = isDeployed ? DEPLOYED_POSITION : STOWED_POSITION;
            armServo.setPosition(targetPosition);

            telemetry.addData("Depollen Arm", "%s (pos %.2f)",
                    isDeployed ? "DEPLOYED (Front)" : "STOWED (Upright)", targetPosition);
        } else {
            telemetry.addData("Depollen Arm", "DISABLED (add 'depollen_arm' to Driver Hub config)");
        }
    }

    public boolean isDeployed() {
        return isDeployed;
    }

    public void setDeployed(boolean deployed) {
        this.isDeployed = deployed;
        if (armServo != null) {
            armServo.setPosition(isDeployed ? DEPLOYED_POSITION : STOWED_POSITION);
        }
    }
}
