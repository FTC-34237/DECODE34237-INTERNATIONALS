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
    public static Pose redGoalPose  = new Pose(144, 144, Math.toRadians(90));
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
//    public static double DIST_0 = 45.97, DIST_1 = 54.34, DIST_2 = 65.67, DIST_3 = 75.7, DIST_4 = 85.02, DIST_5 = 96.93, DIST_6 = 105.41, DIST_7 = 115.67, DIST_8 = 130, DIST_9 = 145.81;
//
////    public static double RPM_0 = 1900, RPM_1 = 1950, RPM_2 = 2100, RPM_3 = 2250, RPM_4 = 2350, RPM_5 = 2550, RPM_6 = 2675, RPM_7 = 2800, RPM_8 = 3100, RPM_9 = 3250;
//public static double RPM_0 = 2040, RPM_1 = 2090, RPM_2 = 2240, RPM_3 = 2590, RPM_4 = 2690, RPM_5 = 2890, RPM_6 = 3015, RPM_7 = 3040, RPM_8 = 3440, RPM_9 = 3690;
//    public static double HOOD_0 = 0, HOOD_1 = 0.1, HOOD_2 = 0.2, HOOD_3 = 0.4, HOOD_4 = 0.5, HOOD_5 = 0.6, HOOD_6 = 0.75, HOOD_7 = 0.888, HOOD_8 = 0.98, HOOD_9 = 1;

    public static double DIST_0 = 56.33, DIST_1 = 66.32, DIST_2 = 75.94, DIST_3 = 85.19, DIST_4 = 95.27, DIST_5 = 105.57, DIST_6 = 115.62, DIST_7 = 132.07, DIST_8 = 145, DIST_9 = 145.81;

    //    public static double RPM_0 = 1900, RPM_1 = 1950, RPM_2 = 2100, RPM_3 = 2250, RPM_4 = 2350, RPM_5 = 2550, RPM_6 = 2675, RPM_7 = 2800, RPM_8 = 3100, RPM_9 = 3250;
    public static double RPM_0 = 2050, RPM_1 = 2550, RPM_2 = 2480, RPM_3 = 2400, RPM_4 = 2570, RPM_5 = 2720, RPM_6 = 3000, RPM_7 = 3440, RPM_8 = 3640, RPM_9 = 3790;
    public static double HOOD_0 = 0.1, HOOD_1 = 0.7, HOOD_2 = 0.75, HOOD_3 = 0.8, HOOD_4 = 0.9, HOOD_5 = 0.9, HOOD_6 = 0.9, HOOD_7 = 1.0, HOOD_8 = 1.0, HOOD_9 = 1;




}
