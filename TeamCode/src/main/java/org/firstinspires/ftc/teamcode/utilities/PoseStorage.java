package org.firstinspires.ftc.teamcode.utilities;

import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.opmodes.BiobuzzTeleOp.Alliance;

/**
 * Utility class to persist robot pose and alliance selection across OpModes (Autonomous -> TeleOp).
 */
public class PoseStorage {

    /**
     * Preserved robot pose from the end of Autonomous in standard FTC Pose2D coordinates (inches, degrees).
     */
    public static Pose2D currentPose = null;

    /**
     * Selected Alliance (RED or BLUE) preserved from Autonomous.
     */
    public static Alliance currentAlliance = Alliance.UNSELECTED;

    /**
     * Flag indicating whether Autonomous ran prior to TeleOp initialization.
     */
    public static boolean hasAutoRun = false;

    /**
     * Clears stored pose data.
     */
    public static void clear() {
        currentPose = null;
        currentAlliance = Alliance.UNSELECTED;
        hasAutoRun = false;
    }
}
