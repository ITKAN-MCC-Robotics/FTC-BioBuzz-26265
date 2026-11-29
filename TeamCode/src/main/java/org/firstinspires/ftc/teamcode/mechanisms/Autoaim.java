package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.utilities.FieldCoordinates;

/**
 * Autoaim Mechanism for Biobuzz robot.
 * Delegates closed-loop positioning and continuous-rotation hardware management to {@link TurretMechanism}.
 *
 * Computes goal-targeting angles based on robot pose (from Pinpoint Odometry / Pedro Pathing)
 * and feeds the calculated target angle to the TurretMechanism.
 */
public class Autoaim {

    public static final double MAX_TURRET_LIMIT_DEG = 180.0; // Soft/hard limit (+/- 180.0 deg)

    private final TurretMechanism turret = new TurretMechanism();

    private double calculatedTargetAngleDeg = 0.0;
    private boolean isClamped = false;
    private boolean autoaimActive = false;
    private double manualOffset = 0.0;

    private double activeTargetX = 0.0;
    private double activeTargetY = 0.0;

    /**
     * Initializes the underlying TurretMechanism hardware.
     * @param hwMap HardwareMap from OpMode
     */
    public void init(HardwareMap hwMap) {
        turret.init(hwMap);
        resetPosition();
    }

    /**
     * Resets autoaim target back to straight forward center (0.0°).
     */
    public void resetPosition() {
        manualOffset = 0.0;
        calculatedTargetAngleDeg = 0.0;
        isClamped = false;
        autoaimActive = false;
        turret.center();
    }

    /**
     * Updates autoaim target calculation and executes the turret control loop.
     *
     * @param engageAutoaim true if autoaim trigger is held by driver (Left Trigger)
     * @param forceCenter true if driver manually forces center (Left Bumper)
     * @param robotPedroX Current robot Pedro Pathing X position in inches
     * @param robotPedroY Current robot Pedro Pathing Y position in inches
     * @param robotPedroHeadingRad Current robot Pedro Pathing heading in radians
     * @param isBlueAlliance true for Blue Alliance, false for Red Alliance
     */
    public void update(boolean engageAutoaim, boolean forceCenter,
                       double robotPedroX, double robotPedroY, double robotPedroHeadingRad,
                       boolean isBlueAlliance) {

        if (forceCenter) {
            resetPosition();
            turret.update();
            return;
        }

        this.autoaimActive = engageAutoaim;

        if (autoaimActive) {
            // Dynamic goal selection based on alliance and robot Pedro Y coordinate
            double[] targetCoords = FieldCoordinates.getTargetCoordinatesPedro(isBlueAlliance, robotPedroY);
            activeTargetX = targetCoords[0];
            activeTargetY = targetCoords[1];

            // Calculate relative angle to target in Pedro Pathing coordinates
            double deltaX = activeTargetX - robotPedroX;
            double deltaY = activeTargetY - robotPedroY;

            double absoluteTargetAngleRad = Math.atan2(deltaY, deltaX);
            double relativeAngleRad = Math.atan2(Math.sin(absoluteTargetAngleRad - robotPedroHeadingRad),
                                                 Math.cos(absoluteTargetAngleRad - robotPedroHeadingRad));

            calculatedTargetAngleDeg = Math.toDegrees(relativeAngleRad);

            if (Math.abs(calculatedTargetAngleDeg) > MAX_TURRET_LIMIT_DEG) {
                isClamped = true;
            } else {
                isClamped = false;
            }

            turret.setTargetAngle(calculatedTargetAngleDeg + manualOffset);
        } else {
            // When auto-aim is not engaged, set target to manual trim / center
            calculatedTargetAngleDeg = 0.0;
            isClamped = false;
            turret.setTargetAngle(manualOffset);
        }

        // Execute periodic turret loop
        turret.update();
    }

    /**
     * Immediately stops turret servo power.
     */
    public void stop() {
        turret.stop();
    }

    /**
     * Returns underlying TurretMechanism.
     */
    public TurretMechanism getTurretMechanism() {
        return turret;
    }

    public double getFeedbackVoltage() {
        return turret.getRawVoltage();
    }

    public double getFeedbackAngleDeg() {
        return turret.getCurrentAngleDeg();
    }

    public void adjustManualOffset(double delta) {
        manualOffset += delta;
        turret.adjustTargetAngle(delta);
    }

    public double getTurretPosition() {
        return turret.getCurrentAngleDeg();
    }

    public double getCalculatedTargetAngleDeg() {
        return calculatedTargetAngleDeg;
    }

    public double getClampedTurretAngleDeg() {
        return turret.getTargetAngleDeg();
    }

    public double getActiveTargetX() {
        return activeTargetX;
    }

    public double getActiveTargetY() {
        return activeTargetY;
    }

    public boolean isClamped() {
        return isClamped;
    }

    public boolean isAutoaimActive() {
        return autoaimActive;
    }

    public double getManualOffset() {
        return manualOffset;
    }

    public boolean isEncoderAttached() {
        return turret.isEncoderAttached();
    }

    public boolean isServoAttached() {
        return turret.isServoAttached();
    }
}
