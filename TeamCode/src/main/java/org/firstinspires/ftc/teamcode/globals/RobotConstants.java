package org.firstinspires.ftc.teamcode.globals;

import com.pedropathing.geometry.Pose;
import com.seattlesolvers.solverslib.hardware.SensorDistanceEx;
import com.seattlesolvers.solverslib.hardware.motors.MotorEx;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;

public class RobotConstants {
    // ═══ SHOOTER (SINGLE MOTOR + SINGLE SERVO) ═══
    public static final String SHOOTER_LEFT  = "sb";     // change to your real config name
    public static final String SHOOTER_RIGHT = "st";    // change to your real config name
    public static final String HOOD_SERVO    = "hood";

    public MotorEx shooter;
    public ServoEx hood;

    public static final double TICKS_PER_REV = 28;
    public static boolean isBlue = false; // set true for blue alliance

    // ═══ FIELD POSES/Coordinates ═══

    public static final double RED_GOAL_X  = 140.0;
    public static final double RED_GOAL_Y  = 128.7;
    public static final double RED_GOAL_X_FAR  = 138.0;
    public static final double RED_GOAL_Y_FAR  = 128.7;
    public static final double BLUE_GOAL_X = 4;
    public static final double BLUE_GOAL_X_FAR = 11.3;
    public static final double BLUE_GOAL_Y_FAR = 140;
    public static final double BLUE_GOAL_Y = 140.0;

    public static Pose blueGoalPose = new Pose(2, 141, Math.toRadians(90));
    public static Pose redGoalPose  = new Pose(144, 140, Math.toRadians(90));
    public static Pose redDistancePose = new Pose(141, 141, Math.toRadians(90));

    public static String chosenAlliance = "RED";
    public static Pose savedPose = null;

    // ═══ HELPER METHODS ═══
    public static double rpmToTicksPerSec(double rpm) {
        return rpm * TICKS_PER_REV / 60.0;
    }

    public static double ticksPerSecToRPM(double ticksPerSec) {
        return ticksPerSec * 60.0 / TICKS_PER_REV;
    }

    /**
     * Constants for Goal
     * Replaces the InterpLut DIST, RPM And HOOD corresponding here for both sides of goal
     */
    public static double DIST_11 = 143.0, DIST_8 = 130, DIST_7 = 126, DIST_12 = 114.3, DIST_0 = 25.9, DIST_1 = 31.7,  DIST_2 = 51.3, DIST_9 = 66.1, DIST_3 = 63.2,  DIST_4 = 81.6, DIST_10 = 84.4, DIST_5 = 87.4, DIST_6 = 91.7;
    public static double RPM_11 = 3130, RPM_8 = 3050, RPM_7 = 2980, RPM_12 = 3000, RPM_0 = 2080, RPM_1 = 2080, RPM_2 = 2195, RPM_9 = 2430, RPM_3 = 2280, RPM_4 = 2500, RPM_5 = 2780, RPM_10 = 2880, RPM_6 = 2655;
    public static double HOOD_11 = 0.220, HOOD_8 = 0.220, HOOD_7 = 0.230, HOOD_12 = 0.230, HOOD_0 = 0.470, HOOD_1 = 0.470, HOOD_2 = 0.490, HOOD_9 = 0.490, HOOD_3 = 0.450, HOOD_4 = 0.380, HOOD_10 = 0.290, HOOD_5 = 0.300, HOOD_6 = 0.380;






}
