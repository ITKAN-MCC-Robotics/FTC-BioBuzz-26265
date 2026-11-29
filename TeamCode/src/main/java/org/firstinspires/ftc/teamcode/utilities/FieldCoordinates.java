package org.firstinspires.ftc.teamcode.utilities;

import com.pedropathing.geometry.Pose;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * FieldCoordinates - Official BIOBUZZ Season Field Layout & Pedro Pathing Coordinate Utility.
 *
 * COORD FRAME DEFINITION (Pedro Pathing):
 * - Primary Origin (0.0, 0.0): Bottom-left corner of the field (Red Garden corner, audience side).
 * - Field Size: 144.0" x 144.0" (6x6 tiles, 24.0" per tile).
 * - +X Axis: Runs right along the audience wall (0.0" to 144.0").
 * - +Y Axis: Runs up away from the audience (0.0" to 144.0").
 * - Heading: 0.0 radians points right (+X axis), increasing counterclockwise.
 * - Rotational Symmetry: The BIOBUZZ field has 180° rotational (point) symmetry around the center (72.0, 72.0).
 *
 * This class is strictly stateless. All constants and methods are public and static.
 */
public class FieldCoordinates {

    // -------------------------------------------------------------------------
    // 1. FIELD DIMENSIONS (Pedro Pathing Inches)
    // -------------------------------------------------------------------------

    /** Total width and length of the perimeter field in inches (6 tiles * 24.0"). */
    public static final double FIELD_SIZE_IN = 144.0;

    /** Width of a single FTC foam tile in inches. */
    public static final double TILE_SIZE_IN = 24.0;

    /** X-coordinate of the exact field center in inches. */
    public static final double FIELD_CENTER_X = 72.0;

    /** Y-coordinate of the exact field center in inches. */
    public static final double FIELD_CENTER_Y = 72.0;

    // -------------------------------------------------------------------------
    // 2. GARDENS & LOADING ZONES (Pedro Pathing Inches)
    // -------------------------------------------------------------------------

    // Red Garden (Tile A1, bottom-left corner, audience side)
    public static final double RED_GARDEN_MIN_X = 0.0;
    public static final double RED_GARDEN_MAX_X = 23.0;
    public static final double RED_GARDEN_MIN_Y = 0.0;
    public static final double RED_GARDEN_MAX_Y = 2.0;
    public static final double RED_GARDEN_CENTER_X = 11.5;
    public static final double RED_GARDEN_CENTER_Y = 1.0;

    // Blue Garden (Tile F6, top-right corner, back wall) - 180° rotational mirror of Red Garden
    public static final double BLUE_GARDEN_MIN_X = 121.0;
    public static final double BLUE_GARDEN_MAX_X = 144.0;
    public static final double BLUE_GARDEN_MIN_Y = 142.0;
    public static final double BLUE_GARDEN_MAX_Y = 144.0;
    public static final double BLUE_GARDEN_CENTER_X = 132.5;
    public static final double BLUE_GARDEN_CENTER_Y = 143.0;

    // Red Loading Zone (Tile A5, upper-left wall)
    public static final double RED_LOADING_MIN_X = 0.0;
    public static final double RED_LOADING_MAX_X = 11.0;
    public static final double RED_LOADING_MIN_Y = 96.0;
    public static final double RED_LOADING_MAX_Y = 119.0;
    public static final double RED_LOADING_CENTER_X = 5.5;
    public static final double RED_LOADING_CENTER_Y = 107.5;

    // Blue Loading Zone (Tile F2, lower-right wall) - 180° rotational mirror of Red Loading Zone
    public static final double BLUE_LOADING_MIN_X = 133.0;
    public static final double BLUE_LOADING_MAX_X = 144.0;
    public static final double BLUE_LOADING_MIN_Y = 25.0;
    public static final double BLUE_LOADING_MAX_Y = 48.0;
    public static final double BLUE_LOADING_CENTER_X = 138.5;
    public static final double BLUE_LOADING_CENTER_Y = 36.5;

    // -------------------------------------------------------------------------
    // 3. PERIMETER FLOWERS (Pedro Pathing Inches, 21.5" Top Opening Height)
    // -------------------------------------------------------------------------

    /** Flower 1: Left Wall (Seam A2/A3). */
    public static final double FLOWER_1_X = 2.5;
    public static final double FLOWER_1_Y = 48.0;
    public static final Pose FLOWER_1_POSE = new Pose(FLOWER_1_X, FLOWER_1_Y, 0.0);

    /** Flower 2: Far Wall (Seam B6/C6). */
    public static final double FLOWER_2_X = 48.0;
    public static final double FLOWER_2_Y = 141.5;
    public static final Pose FLOWER_2_POSE = new Pose(FLOWER_2_X, FLOWER_2_Y, 0.0);

    /** Flower 3: Right Wall (Seam F4/F5). */
    public static final double FLOWER_3_X = 141.5;
    public static final double FLOWER_3_Y = 96.0;
    public static final Pose FLOWER_3_POSE = new Pose(FLOWER_3_X, FLOWER_3_Y, 0.0);

    /** Flower 4: Audience Wall (Seam D1/E1). */
    public static final double FLOWER_4_X = 96.0;
    public static final double FLOWER_4_Y = 2.5;
    public static final Pose FLOWER_4_POSE = new Pose(FLOWER_4_X, FLOWER_4_Y, 0.0);

    // -------------------------------------------------------------------------
    // 4. CENTRAL HIVE TARGET CELLS (Primary Turret Scoring Targets)
    // Note: The HIVE structure sits in the center of the field around (72.0, 72.0).
    // Coordinates represent center-of-opening estimates for turret auto-aim.
    // -------------------------------------------------------------------------

    /** Red Hive — Audience Cell: Starts tilted UP (+3 Nectar). Target for Red Alliance when Y < 72.0. */
    public static final double RED_HIVE_AUDIENCE_X = 60.0;
    public static final double RED_HIVE_AUDIENCE_Y = 62.5;
    public static final Pose RED_HIVE_AUDIENCE_TARGET = new Pose(RED_HIVE_AUDIENCE_X, RED_HIVE_AUDIENCE_Y, 0.0);

    /** Red Hive — Far Cell: Starts tilted DOWN. Target for Red Alliance when Y >= 72.0. */
    public static final double RED_HIVE_FAR_X = 60.0;
    public static final double RED_HIVE_FAR_Y = 81.5;
    public static final Pose RED_HIVE_FAR_TARGET = new Pose(RED_HIVE_FAR_X, RED_HIVE_FAR_Y, 0.0);

    /** Blue Hive — Audience Cell: Starts tilted DOWN. Target for Blue Alliance when Y < 72.0. */
    public static final double BLUE_HIVE_AUDIENCE_X = 84.0;
    public static final double BLUE_HIVE_AUDIENCE_Y = 62.5;
    public static final Pose BLUE_HIVE_AUDIENCE_TARGET = new Pose(BLUE_HIVE_AUDIENCE_X, BLUE_HIVE_AUDIENCE_Y, 0.0);

    /** Blue Hive — Far Cell: Starts tilted UP (+3 Nectar). Target for Blue Alliance when Y >= 72.0. */
    public static final double BLUE_HIVE_FAR_X = 84.0;
    public static final double BLUE_HIVE_FAR_Y = 81.5;
    public static final Pose BLUE_HIVE_FAR_TARGET = new Pose(BLUE_HIVE_FAR_X, BLUE_HIVE_FAR_Y, 0.0);

    // -------------------------------------------------------------------------
    // 5. APRILTAG CLUSTER IDs (FTC SDK v12.0+)
    // Note: Use Math.abs(detection.ftcPose.roll) < 90.0 in vision code to verify
    // whether a Hive Cell is currently tilted UP and scorable.
    // -------------------------------------------------------------------------

    public static final int[] RED_HIVE_FAR_CLUSTER_IDS = {0, 1, 2, 3};
    public static final int[] RED_HIVE_AUDIENCE_CLUSTER_IDS = {4, 5, 6, 7};
    public static final int[] BLUE_HIVE_AUDIENCE_CLUSTER_IDS = {38, 39, 40, 41};
    public static final int[] BLUE_HIVE_FAR_CLUSTER_IDS = {42, 43, 44, 45};

    // -------------------------------------------------------------------------
    // 6. STARTING POSITIONS FOR COMPATIBILITY (Pedro & FTC Coordinates)
    // -------------------------------------------------------------------------

    // Pedro Pathing Starting Coordinates (Red Alliance: X=36.0, Y=9.0, Heading=-90.0°)
    public static final double PEDRO_RED_START_X = 36.0;
    public static final double PEDRO_RED_START_Y = 9.0;
    public static final double PEDRO_RED_START_HEADING = -90.0; // Facing Down (-Y / Audience Wall)

    public static final double PEDRO_BLUE_START_X = 54.5;
    public static final double PEDRO_BLUE_START_Y = 8.5;
    public static final double PEDRO_BLUE_START_HEADING = 90.0; // Facing Up (+Y)

    // FTC Standard Coordinates (Center Origin at 0.0, 0.0)
    // Formula for Red Start (Pedro: 36.0, 9.0, -90.0°):
    // FTC X = 72.0 - Pedro Y = 72.0 - 9.0 = 63.0
    // FTC Y = Pedro X - 72.0 = 36.0 - 72.0 = -36.0
    // FTC Heading = -90.0° + 90.0° = 0.0°
    public static final double FTC_RED_START_X = 63.0;
    public static final double FTC_RED_START_Y = -36.0;
    public static final double FTC_RED_START_HEADING = 0.0;

    public static final double FTC_BLUE_START_X = 63.5;
    public static final double FTC_BLUE_START_Y = -17.5;
    public static final double FTC_BLUE_START_HEADING = 180.0;

    // Mid-field divider line threshold
    public static final double FIELD_MID_Y_PEDRO = 72.0;

    // -------------------------------------------------------------------------
    // 7. COORDINATE SYSTEM CONVERSION METHODS
    // -------------------------------------------------------------------------

    /**
     * Converts FTC SDK Standard Pose2D Y position (in inches) to Pedro Pathing X position.
     * Formula: Pedro X = FTC Y + 72.0
     *
     * @param ftcY FTC standard Y coordinate in inches
     * @return Pedro Pathing X coordinate in inches
     */
    public static double ftcSdkToPedroX(double ftcY) {
        return ftcY + FIELD_CENTER_X;
    }

    /** Overload for backwards compatibility taking (ftcX, ftcY). */
    public static double ftcToPedroX(double ftcX, double ftcY) {
        return ftcSdkToPedroX(ftcY);
    }

    /**
     * Converts FTC SDK Standard Pose2D X position (in inches) to Pedro Pathing Y position.
     * Formula: Pedro Y = 72.0 - FTC X
     *
     * @param ftcX FTC standard X coordinate in inches
     * @return Pedro Pathing Y coordinate in inches
     */
    public static double ftcSdkToPedroY(double ftcX) {
        return FIELD_CENTER_Y - ftcX;
    }

    /** Overload for backwards compatibility taking (ftcX, ftcY). */
    public static double ftcToPedroY(double ftcX, double ftcY) {
        return ftcSdkToPedroY(ftcX);
    }

    /**
     * Converts FTC SDK Standard Heading in radians to Pedro Pathing Heading in radians.
     * Formula: Pedro Heading = FTC Heading - (PI / 2.0), normalized to [-PI, PI].
     *
     * @param ftcHeadingRad FTC heading in radians
     * @return Pedro Pathing heading in radians wrapped to [-PI, PI]
     */
    public static double ftcSdkToPedroHeadingRad(double ftcHeadingRad) {
        return normalizeAngleRad(ftcHeadingRad - (Math.PI / 2.0));
    }

    /** Converts Pedro Pathing X position back to FTC standard X coordinate. */
    public static double pedroToFtcX(double pedroX, double pedroY) {
        return FIELD_CENTER_Y - pedroY;
    }

    /** Converts Pedro Pathing Y position back to FTC standard Y coordinate. */
    public static double pedroToFtcY(double pedroX, double pedroY) {
        return pedroX - FIELD_CENTER_X;
    }

    /** Converts Pedro Pathing Heading in degrees back to FTC standard heading. */
    public static double pedroToFtcHeading(double pedroHeadingDeg) {
        return AngleUnit.normalizeDegrees(pedroHeadingDeg + 90.0);
    }

    /**
     * Converts Audience-View Center-Origin X position (+X right) to Pedro Pathing X position.
     * Formula: Pedro X = centerX + 72.0
     *
     * @param centerX Center-origin X in inches
     * @return Pedro Pathing X in inches
     */
    public static double centerOriginToPedroX(double centerX) {
        return centerX + FIELD_CENTER_X;
    }

    /**
     * Converts Audience-View Center-Origin Y position (+Y up) to Pedro Pathing Y position.
     * Formula: Pedro Y = centerY + 72.0
     *
     * @param centerY Center-origin Y in inches
     * @return Pedro Pathing Y in inches
     */
    public static double centerOriginToPedroY(double centerY) {
        return centerY + FIELD_CENTER_Y;
    }

    // -------------------------------------------------------------------------
    // 8. 180° ROTATIONAL MIRRORING (Red ↔ Blue in Pedro Pathing)
    // -------------------------------------------------------------------------

    /**
     * Mirrors a Pedro Pathing X coordinate across the 180° field center (72.0, 72.0).
     * Formula: mirroredX = 144.0 - pedroX
     *
     * @param pedroX Red Alliance Pedro X coordinate in inches
     * @return Mirrored Blue Alliance Pedro X coordinate in inches
     */
    public static double mirrorX(double pedroX) {
        return FIELD_SIZE_IN - pedroX;
    }

    /**
     * Mirrors a Pedro Pathing Y coordinate across the 180° field center (72.0, 72.0).
     * Formula: mirroredY = 144.0 - pedroY
     *
     * @param pedroY Red Alliance Pedro Y coordinate in inches
     * @return Mirrored Blue Alliance Pedro Y coordinate in inches
     */
    public static double mirrorY(double pedroY) {
        return FIELD_SIZE_IN - pedroY;
    }

    /**
     * Mirrors a Pedro Pathing heading in radians across 180° rotational symmetry.
     * Formula: mirroredHeading = normalize(pedroHeadingRad + PI)
     *
     * @param pedroHeadingRad Red Alliance heading in radians
     * @return Mirrored Blue Alliance heading in radians
     */
    public static double mirrorHeadingRad(double pedroHeadingRad) {
        return normalizeAngleRad(pedroHeadingRad + Math.PI);
    }

    /**
     * Convenience helper to mirror a Pedro Pathing Pose (X, Y, Heading) across 180° field symmetry.
     *
     * @param redPose Original Red Alliance Pose
     * @return Mirrored Blue Alliance Pose
     */
    public static Pose mirrorPose(Pose redPose) {
        return new Pose(mirrorX(redPose.getX()), mirrorY(redPose.getY()), mirrorHeadingRad(redPose.getHeading()));
    }

    // -------------------------------------------------------------------------
    // 9. TURRET TARGETING MATH & ANGLE UTILITIES
    // -------------------------------------------------------------------------

    /**
     * Gets the active target goal coordinates (X, Y) in Pedro Pathing coordinates based on
     * alliance and current robot Y position relative to field midpoint (Y = 72.0).
     *
     * @param isBlueAlliance true for Blue Alliance, false for Red Alliance
     * @param robotPedroY Current robot Y position in Pedro Pathing coordinates (inches)
     * @return double array containing [targetPedroX, targetPedroY]
     */
    public static double[] getTargetCoordinatesPedro(boolean isBlueAlliance, double robotPedroY) {
        if (robotPedroY < FIELD_CENTER_Y) {
            // Lower audience half (Y < 72.0)
            if (isBlueAlliance) {
                return new double[]{BLUE_HIVE_AUDIENCE_X, BLUE_HIVE_AUDIENCE_Y};
            } else {
                return new double[]{RED_HIVE_AUDIENCE_X, RED_HIVE_AUDIENCE_Y};
            }
        } else {
            // Upper far half (Y >= 72.0)
            if (isBlueAlliance) {
                return new double[]{BLUE_HIVE_FAR_X, BLUE_HIVE_FAR_Y};
            } else {
                return new double[]{RED_HIVE_FAR_X, RED_HIVE_FAR_Y};
            }
        }
    }

    /**
     * Calculates the absolute field angle in radians from the robot position to a target point.
     * Formula: atan2(targetY - robotY, targetX - robotX)
     *
     * @param robotX Robot X in inches
     * @param robotY Robot Y in inches
     * @param targetX Target X in inches
     * @param targetY Target Y in inches
     * @return Absolute field angle in radians [-PI, PI]
     */
    public static double calculateFieldAngleToTargetRad(double robotX, double robotY, double targetX, double targetY) {
        return Math.atan2(targetY - robotY, targetX - robotX);
    }

    /** Legacy helper for calculating absolute turret angle in radians. */
    public static double calculateTurretAngle(double robotX, double robotY, double targetX, double targetY) {
        return calculateFieldAngleToTargetRad(robotX, robotY, targetX, targetY);
    }

    /**
     * Calculates the relative robot-frame angle in degrees required for the turret mechanism to aim at a target.
     * WHY WE SUBTRACT robotHeadingRad AND Math.PI (180°):
     * The turret is physically mounted on the robot chassis such that its 0.0° rest position faces REARWARD (180° away
     * from the robot's forward driving direction). To aim at an absolute field coordinate, we calculate the absolute
     * angle to the target, subtract the chassis heading, and subtract 180° (Math.PI) to offset for the rear-facing rest position.
     *
     * @param robotX Robot X position in Pedro Pathing coordinates (inches)
     * @param robotY Robot Y position in Pedro Pathing coordinates (inches)
     * @param robotHeadingRad Robot chassis heading in radians
     * @param targetX Target X position in Pedro Pathing coordinates (inches)
     * @param targetY Target Y position in Pedro Pathing coordinates (inches)
     * @return Relative target angle in degrees [-180.0, +180.0], directly ready for turret.setTargetAngle(...)
     */
    public static double calculateTurretAngleDeg(double robotX, double robotY, double robotHeadingRad, double targetX, double targetY) {
        double absTargetAngleRad = calculateFieldAngleToTargetRad(robotX, robotY, targetX, targetY);
        double relAngleRad = normalizeAngleRad(absTargetAngleRad - robotHeadingRad - Math.PI);
        return Math.toDegrees(relAngleRad);
    }

    /** Legacy helper for calculating relative turret angle in radians. */
    public static double calculateTurretAngleRelative(double robotX, double robotY, double robotHeadingRad, double targetX, double targetY) {
        double absTargetAngleRad = calculateFieldAngleToTargetRad(robotX, robotY, targetX, targetY);
        return normalizeAngleRad(absTargetAngleRad - robotHeadingRad - Math.PI);
    }

    /**
     * Wraps any angle in radians to the standard range [-PI, PI].
     * WHY ANGLE WRAPPING IS NEEDED: Prevents angles like 3.5 rad from making the turret rotate 350°
     * the long way around instead of -10° directly to the target.
     *
     * @param angleRad Angle in radians
     * @return Wrapped angle in radians [-PI, PI]
     */
    public static double normalizeAngleRad(double angleRad) {
        return Math.atan2(Math.sin(angleRad), Math.cos(angleRad));
    }

    /**
     * Wraps any angle in degrees to the standard range [-180.0, +180.0].
     *
     * @param angleDeg Angle in degrees
     * @return Wrapped angle in degrees [-180.0, +180.0]
     */
    public static double normalizeAngleDeg(double angleDeg) {
        return Math.toDegrees(normalizeAngleRad(Math.toRadians(angleDeg)));
    }
}
