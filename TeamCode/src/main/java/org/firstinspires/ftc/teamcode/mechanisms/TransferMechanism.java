package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/**
 * Transfer Mechanism for Biobuzz robot.
 * Controls the motor "transferMotor" and servos "shooterPgate" and "flowerRamp".
 */
public class TransferMechanism {
    public static final double DEFAULT_TRANSFER_POWER = 1.0;
    public static final double GATE_OPEN_POS = 0.53;
    public static final double GATE_CLOSED_POS = 0.66;

    // Flower Ramp Servo positions
    public static final double FLOWER_RAMP_CLOSED_POS = 1.0;
    public static final double FLOWER_RAMP_OPEN_POS = 0.0;

    private DcMotorEx transferMotor;
    private Servo shooterPgate;
    private Servo flowerRamp;

    private boolean gateOpen = false;
    private boolean flowerRampOpen = false;

    /**
     * Initializes hardware for transfer motor, shooter gate servo, and flower ramp servo.
     * @param hwMap HardwareMap from OpMode
     */
    public void init(HardwareMap hwMap) {
        // Try hardware lookup for transfer motor with fallbacks (using DcMotorEx for current monitoring)
        transferMotor = getHardwareWithFallback(hwMap, DcMotorEx.class, "transferMotor");
        if (transferMotor != null) {
            transferMotor.setDirection(DcMotorSimple.Direction.FORWARD);
            transferMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            transferMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }

        // Try hardware lookup for shooter gate servo with fallbacks
        shooterPgate = getHardwareWithFallback(hwMap, Servo.class, "shooterPgate");
        if (shooterPgate != null) {
            closeShooterGate();
        }

        // Try hardware lookup for flower ramp servo with fallbacks
        flowerRamp = getHardwareWithFallback(hwMap, Servo.class, "flowerRamp", "ramp");
        if (flowerRamp != null) {
            if (flowerRamp instanceof ServoImplEx) {
                ((ServoImplEx) flowerRamp).setPwmRange(new PwmControl.PwmRange(500, 2500));
            }
            closeFlowerRamp();
        }
    }

    /**
     * Helper to retrieve hardware with fallback device names.
     */
    private <T> T getHardwareWithFallback(HardwareMap hwMap, Class<T> classOrInterface, String... names) {
        for (String name : names) {
            try {
                T device = hwMap.get(classOrInterface, name);
                if (device != null) {
                    return device;
                }
            } catch (Exception ignored) {
            }
        }
        return null;
    }

    /**
     * Periodically updates mechanism state.
     * Should be called in the OpMode loop.
     */
    public void update() {
        // No-op
    }

    /**
     * Sets explicit transfer motor power.
     * @param power Power level (-1.0 to 1.0)
     */
    public void setTransferPower(double power) {
        if (transferMotor != null) {
            transferMotor.setPower(power);
        }
    }

    /**
     * Returns the live electrical current draw of the transfer motor in Amps.
     * @return current draw in Amps, or 0.0 if motor is unavailable
     */
    public double getMotorCurrent() {
        if (transferMotor != null) {
            try {
                return transferMotor.getCurrent(CurrentUnit.AMPS);
            } catch (Exception ignored) {
            }
        }
        return 0.0;
    }

    /**
     * Runs transfer forward to feed pollen balls into shooter.
     */
    public void runTransfer() {
        setTransferPower(DEFAULT_TRANSFER_POWER);
    }

    /**
     * Reverses transfer motor to clear pollen balls.
     */
    public void reverseTransfer() {
        setTransferPower(-DEFAULT_TRANSFER_POWER);
    }

    /**
     * Stops transfer motor.
     */
    public void stopTransfer() {
        setTransferPower(0.0);
    }

    /**
     * Opens shooter gate allowing pollen balls into flywheel.
     */
    public void openShooterGate() {
        setShooterGatePosition(GATE_OPEN_POS);
        gateOpen = true;
    }

    /**
     * Closes shooter gate blocking pollen balls from entering flywheel.
     */
    public void closeShooterGate() {
        setShooterGatePosition(GATE_CLOSED_POS);
        gateOpen = false;
    }

    /**
     * Sets shooter gate servo position.
     * @param position Servo position (0.0 to 1.0)
     */
    public void setShooterGatePosition(double position) {
        if (shooterPgate != null) {
            shooterPgate.setPosition(position);
        }
    }

    /**
     * Returns whether shooter gate is currently open.
     * @return true if open
     */
    public boolean isShooterGateOpen() {
        return gateOpen;
    }

    /**
     * Toggles the shooter gate servo position between open and closed.
     */
    public void toggleShooterGate() {
        if (gateOpen) {
            closeShooterGate();
        } else {
            openShooterGate();
        }
    }

    /**
     * Opens flower ramp servo allowing pollen balls to unload from flower mechanism.
     */
    public void openFlowerRamp() {
        setFlowerRampPosition(FLOWER_RAMP_OPEN_POS);
        flowerRampOpen = true;
    }

    /**
     * Closes flower ramp servo into stowed position.
     */
    public void closeFlowerRamp() {
        setFlowerRampPosition(FLOWER_RAMP_CLOSED_POS);
        flowerRampOpen = false;
    }

    /**
     * Toggles flower ramp servo position between open (0.0) and closed (1.0).
     */
    public void toggleFlowerRamp() {
        if (flowerRampOpen) {
            closeFlowerRamp();
        } else {
            openFlowerRamp();
        }
    }

    /**
     * Sets flower ramp servo position directly.
     * @param position Servo position (0.0 to 1.0)
     */
    public void setFlowerRampPosition(double position) {
        if (flowerRamp != null) {
            flowerRamp.setPosition(position);
        }
    }

    /**
     * Returns whether flower ramp is currently open.
     * @return true if open
     */
    public boolean isFlowerRampOpen() {
        return flowerRampOpen;
    }

    /**
     * Returns flower ramp servo position.
     * @return current position
     */
    public double getFlowerRampPosition() {
        return flowerRamp != null ? flowerRamp.getPosition() : 0.0;
    }

    /**
     * Checks if flower ramp servo hardware is initialized.
     * @return true if servo is non-null
     */
    public boolean isFlowerRampAttached() {
        return flowerRamp != null;
    }

    /**
     * Checks if the shooter gate servo hardware is initialized.
     * @return true if servo is non-null
     */
    public boolean isServoAttached() {
        return shooterPgate != null;
    }

    /**
     * Returns transfer motor power.
     * @return current power
     */
    public double getTransferPower() {
        return transferMotor != null ? transferMotor.getPower() : 0.0;
    }

    /**
     * Returns shooter gate servo position.
     * @return current position
     */
    public double getShooterGatePosition() {
        return shooterPgate != null ? shooterPgate.getPosition() : 0.0;
    }
}

