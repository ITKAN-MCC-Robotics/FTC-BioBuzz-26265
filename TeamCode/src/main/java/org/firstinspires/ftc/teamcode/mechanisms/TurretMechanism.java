package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

/**
 * TurretMechanism - Subsystem for controlling an Axon MINI MK2 Continuous Rotation (CR) Servo Turret
 * with an analog feedback encoder.
 *
 * Mechanical Setup:
 * - goBILDA Gear-Driven Turret with a 2.75:1 gear ratio.
 *   (2.75 full rotations of the servo shaft = 360° of turret rotation).
 * - Continuous Rotation Servo ("turretP"): Axon MINI MK2 flashed to CR mode for multi-turn rotation.
 * - Analog Feedback Encoder ("turretPfeedback"): Axon 4th wire outputting 0.0V to 3.3V representing 0° to 360°
 *   of single-turn servo shaft rotation.
 *
 * Control & Safety Logic:
 * - Multi-Turn Rollover Unwrapping: Unwraps the 0° to 360° analog encoder rollover every full turn to track
 *   accumulated multi-turn servo angle.
 * - Turret Angle Conversion: Divides total accumulated servo angle by 2.75 to get true turret angle.
 * - Safety Limits: Commands are strictly clamped between -180.0° and +180.0° to protect wiring from twisting.
 * - Closed-Loop Positioning: Uses a Proportional (P) controller with a deadband tolerance to prevent jitter.
 */
public class TurretMechanism {

    // --- Mechanical & Safety Constants ---

    /**
     * Gear ratio of the goBILDA turret (2.75 servo rotations = 1 turret rotation).
     * Unit: Ratio (dimensionless)
     */
    public static final double GEAR_RATIO = 2.75;

    /**
     * Minimum travel limit for turret angle in degrees (-180.0°).
     * WHY: Prevents turret from rotating past 180° counter-clockwise to protect physical wiring harness.
     * Unit: Degrees
     */
    public static final double MIN_ANGLE_DEG = -180.0;

    /**
     * Maximum travel limit for turret angle in degrees (+180.0°).
     * WHY: Prevents turret from rotating past 180° clockwise to protect physical wiring harness.
     * Unit: Degrees
     */
    public static final double MAX_ANGLE_DEG = 180.0;

    /**
     * Maximum analog encoder output voltage corresponding to 360° rotation.
     * Can be calibrated if driver station telemetry shows slight voltage variation (e.g., 3.26V).
     * Unit: Volts
     */
    public static final double MAX_VOLTAGE = 3.3;

    /**
     * Deadband error tolerance in degrees. If error is within this range, servo power is set to 0.0.
     * WHY: Prevents the CR servo from hunting/jittering around the target position when nearly stationary.
     * Unit: Degrees
     */
    public static final double TOLERANCE_DEG = 1.5;

    /**
     * Proportional gain constant (KP) for closed-loop positioning control.
     * Multiplied by errorDeg to calculate output servo power.
     * Unit: Power / Degree
     */
    public static final double KP = 0.015;

    // --- Hardware Members ---

    /**
     * Continuous Rotation Servo for driving the turret gear.
     * Config Name: "turretP"
     */
    private CRServo turretP;

    /**
     * Analog input reading position feedback from Axon 4th wire (0V to ~3.3V).
     * Config Name: "turretPfeedback"
     */
    private AnalogInput turretPfeedback;

    // --- State Tracking Variables ---

    /**
     * Target turret angle requested by OpMode or driver.
     * Strictly clamped within [MIN_ANGLE_DEG, MAX_ANGLE_DEG].
     * Unit: Degrees
     */
    private double targetAngleDeg = 0.0;

    /**
     * Current calculated turret angle based on unwrapped encoder feedback and gear ratio.
     * Zero degrees (0.0°) represents the physical rest/default position facing REARWARD (180° opposite to robot front heading).
     * Unit: Degrees
     */
    private double currentTurretDeg = 0.0;

    /**
     * Last recorded single-turn raw servo angle (0° - 360°) from previous update cycle.
     * Used for detecting and unwrapping 0°/360° rollover boundaries.
     * Unit: Degrees
     */
    private double lastServoAngleDeg = 0.0;

    /**
     * Accumulated multi-turn total angle of the servo shaft across multiple full rotations.
     * Unit: Degrees
     */
    private double totalServoAngleDeg = 0.0;

    /**
     * Flag indicating if the zero reference position has been initialized during the first update cycle.
     */
    private boolean isInitialized = false;

    /**
     * Initializes hardware devices for the turret mechanism.
     *
     * @param hwMap HardwareMap passed from the active OpMode
     */
    public void init(HardwareMap hwMap) {
        // Hardware lookup for Continuous Rotation Servo "turretP"
        try {
            turretP = hwMap.get(CRServo.class, "turretP");
        } catch (Exception e) {
            turretP = null;
        }

        // Hardware lookup for Analog Encoder Feedback "turretPfeedback"
        try {
            turretPfeedback = hwMap.get(AnalogInput.class, "turretPfeedback");
        } catch (Exception e) {
            turretPfeedback = null;
        }

        // NOTE ON SERVO DIRECTION:
        // If positive power moves the turret away from the target (or counter to target angle),
        // uncomment or change the line below to REVERSE:
        if (turretP != null) {
            turretP.setDirection(DcMotorSimple.Direction.FORWARD);
            turretP.setPower(0.0);
        }

        // Reset state variables
        targetAngleDeg = 0.0;
        currentTurretDeg = 0.0;
        lastServoAngleDeg = 0.0;
        totalServoAngleDeg = 0.0;
        isInitialized = false;
    }

    /**
     * Updates the turret control loop.
     * Must be called once per loop cycle in non-blocking OpModes.
     *
     * Steps performed:
     * 1. Reads raw analog feedback voltage and converts to single-turn angle (0° to 360°).
     * 2. Unwraps 0°/360° boundary rollovers to compute multi-turn accumulated servo angle.
     * 3. Calculates true turret angle using the 2.75:1 gear ratio.
     * 4. Computes error and drives CR servo via Proportional control.
     */
    public void update() {
        // --- Step 1: Read Voltage & Convert to Single-Turn Angle ---
        double rawVoltage = getRawVoltage();
        // Convert 0V..MAX_VOLTAGE into single-turn servo angle (0.0° to 360.0°)
        double currentRawDeg = Range.clip((rawVoltage / MAX_VOLTAGE) * 360.0, 0.0, 360.0);

        // --- Step 2: Zero Reference & Multi-Turn Rollover Unwrapping ---
        if (!isInitialized) {
            // Treat the physical position at init/first cycle as zero reference (0.0°)
            lastServoAngleDeg = currentRawDeg;
            totalServoAngleDeg = 0.0;
            isInitialized = true;
        } else {
            // WHY ROLLOVER UNWRAPPING IS NEEDED:
            // The Axon feedback output wraps from 360° back to 0° (or 0° to 360°) as the servo rotates past full turns.
            // If deltaDeg is > +180°, it means the encoder wrapped backward across 0° (e.g. 5° to 355° -> delta = +350°),
            // so we subtract 360° to get the true delta (-10°).
            // If deltaDeg is < -180°, it wrapped forward across 360° (e.g. 355° to 5° -> delta = -350°),
            // so we add 360° to get the true delta (+10°).
            double deltaDeg = currentRawDeg - lastServoAngleDeg;

            if (deltaDeg > 180.0) {
                deltaDeg -= 360.0;
            } else if (deltaDeg < -180.0) {
                deltaDeg += 360.0;
            }

            totalServoAngleDeg += deltaDeg;
            lastServoAngleDeg = currentRawDeg;
        }

        // --- Step 3: Turret Angle Conversion ---
        // Gear ratio is 2.75:1 -> 2.75 degrees of servo movement = 1.0 degree of turret movement
        currentTurretDeg = totalServoAngleDeg / GEAR_RATIO;

        // --- Step 4: Closed-Loop Positioning Control ---
        double errorDeg = targetAngleDeg - currentTurretDeg;

        if (Math.abs(errorDeg) < TOLERANCE_DEG) {
            // Deadband: Stop servo to prevent hunting/jitter when close to target
            setPower(0.0);
        } else {
            // Proportional controller: Scale error by KP and clip power output between -1.0 and 1.0
            double power = Range.clip(errorDeg * KP, -1.0, 1.0);
            setPower(power);
        }
    }

    /**
     * Sets the target angle for the turret in degrees.
     * Commands are strictly clamped between -180.0° and +180.0° for physical safety.
     *
     * @param angleDeg Desired target angle in degrees (-180.0° to +180.0°)
     */
    public void setTargetAngle(double angleDeg) {
        // WHY CLAMPING IS NEEDED:
        // Clamping strictly between -180.0° and +180.0° prevents target commands from over-rotating
        // the turret and tearing wire connections on the robot.
        this.targetAngleDeg = Range.clip(angleDeg, MIN_ANGLE_DEG, MAX_ANGLE_DEG);
    }

    /**
     * Incrementally adjusts the current target angle by a delta amount.
     * Resulting angle is automatically clamped to [-180.0°, +180.0°].
     *
     * @param deltaDeg Incremental angle change in degrees
     */
    public void adjustTargetAngle(double deltaDeg) {
        setTargetAngle(this.targetAngleDeg + deltaDeg);
    }

    /**
     * Resets target angle to 0.0 degrees (default rear-facing rest position).
     */
    public void center() {
        setTargetAngle(0.0);
    }

    /**
     * Gets the current unwrapped turret angle in degrees.
     *
     * @return Current turret angle in degrees (0.0° = rear-facing rest position)
     */
    public double getCurrentAngleDeg() {
        return currentTurretDeg;
    }

    /**
     * Gets the active target turret angle in degrees.
     *
     * @return Target angle in degrees
     */
    public double getTargetAngleDeg() {
        return targetAngleDeg;
    }

    /**
     * Reads raw feedback voltage from the Axon 4th wire encoder.
     *
     * @return Raw feedback voltage in Volts (0.0V to ~3.3V)
     */
    public double getRawVoltage() {
        return turretPfeedback != null ? turretPfeedback.getVoltage() : 0.0;
    }

    /**
     * Immediately stops the CR servo by setting motor power to 0.0.
     */
    public void stop() {
        setPower(0.0);
    }

    /**
     * Checks if CR Servo hardware is attached.
     *
     * @return true if servo hardware object is non-null
     */
    public boolean isServoAttached() {
        return turretP != null;
    }

    /**
     * Checks if Analog Feedback Encoder hardware is attached.
     *
     * @return true if encoder hardware object is non-null
     */
    public boolean isEncoderAttached() {
        return turretPfeedback != null;
    }

    /**
     * Helper to set power to the continuous rotation servo.
     *
     * @param power Power level (-1.0 to 1.0)
     */
    private void setPower(double power) {
        if (turretP != null) {
            turretP.setPower(power);
        }
    }
}
