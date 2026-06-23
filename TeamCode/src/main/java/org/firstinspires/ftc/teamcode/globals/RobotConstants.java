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

    //Shooter Calc

    public static volatile double hoodAngle = 50;
    public static volatile double turretAngleRad = 0.0;
    public static volatile double hoodMinServoPosition = 0.2;
    public static volatile double hoodMaxServoPosition = 1.0;
    public static volatile double hoodAngleSlope = 37.0974358974359;
    public static volatile double hoodAngleIntercept = 36.6365641025641;

    public static volatile double idleRpm = 2200;



    // Goal Poses
    public static volatile double blueGoalXInches = 0;

    public static volatile double kF = 1.37;
    public static volatile double kP = 0.004;
    public static volatile double kI = 0.0;
    public static volatile double kD = 0;
    public static volatile double targetRPM = 2000;
    public static volatile double blueGoalYInches = 116;
    public static volatile double redGoalXInches = 142;
    public static volatile double redGoalYInches = 142;

    // Vertical difference between goal center and ball release point in meters.
    public static volatile double goalHeightInches = 27;
    public static volatile double gravityInches = 386.09;
    public static volatile double scoreAngle = -32;
    public static volatile double passThroughRadius = 5;

    // Hood angles are physical launch angles in degrees, not servo positions.
    public static volatile double minHoodAngleDeg = 44.798;
    public static volatile double maxHoodAngleDeg = 73.734;


    //TODO Retune rpm vs velocity regression, with constant hood angle

    // Exit velocity -> RPM regression coefficients.
    public static volatile double rpmA = 0.0369772;
    public static volatile double rpmB = -2.58908 ;
    public static volatile double rpmC = 1701.90631;
    public static volatile double rpmD = 0;
    public static volatile double rpmE = 0;


    // Valid shooting limits.
    public static volatile double minDistanceToGoalMeters = 0.4;
    public static volatile double maxDistanceToGoalMeters = 5.0;
    public static volatile double minRpm = 0.0;
    public static volatile double maxRpm = 6000.0;


    public static volatile double releaseOffsetXInches = -3.14961;
    public static volatile double releaseOffsetYInches = 0.0;
    public static volatile double turretLeadScale = 1.0;

//Shooter calc
    public static final double TICKS_PER_REV = 28;
    public static boolean isBlue = false; // set true for blue alliance

    // ═══ FIELD POSES/Coordinates ═══

    public static final double RED_GOAL_X  = 140.0;
    public static final double RED_GOAL_Y  = 128.7;
    public static final double RED_GOAL_X_FAR  = 130;
    public static final double RED_GOAL_Y_FAR  = 144;
    public static final double BLUE_GOAL_X = 4;
    public static final double BLUE_GOAL_X_FAR = 11.3;
    public static final double BLUE_GOAL_Y_FAR = 140;
    public static final double BLUE_GOAL_Y = 140.0;

    public static Pose blueGoalPose = new Pose(2, 141, Math.toRadians(90));
    public static Pose redGoalPose  = new Pose(130, 144, Math.toRadians(90));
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

//    public static double DIST_0 = 56.33, DIST_1 = 66.32, DIST_2 = 75.94, DIST_3 = 85.19, DIST_4 = 95.27, DIST_5 = 105.57, DIST_6 = 115.62, DIST_7 = 132.07, DIST_8 = 145, DIST_9 = 145.81;
//
//    //    public static double RPM_0 = 1900, RPM_1 = 1950, RPM_2 = 2100, RPM_3 = 2250, RPM_4 = 2350, RPM_5 = 2550, RPM_6 = 2675, RPM_7 = 2800, RPM_8 = 3100, RPM_9 = 3250; 2760 124.87

//    public static double RPM_0 = 2050, RPM_1 = 2550, RPM_2 = 2480, RPM_3 = 2400, RPM_4 = 2570, RPM_5 = 2720, RPM_6 = 3000, RPM_7 = 3240, RPM_8 = 3440, RPM_9 = 3590;
//    public static double HOOD_0 = 0.1, HOOD_1 = 0.7, HOOD_2 = 0.75, HOOD_3 = 0.8, HOOD_4 = 0.9, HOOD_5 = 0.9, HOOD_6 = 0.9, HOOD_7 = 1.0, HOOD_8 = 1.0, HOOD_9 = 1;

    public static double DIST_0 = 40.74, DIST_1 = 50.83, DIST_2 = 60.70, DIST_3 = 70.2149, DIST_4 = 80.8019, DIST_5 = 90.2454, DIST_6 = 116.6527, DIST_7 = 130.307, DIST_8 = 124.855, DIST_9 = 145.81;

    //    public static double RPM_0 = 1900, RPM_1 = 1950, RPM_2 = 2100, RPM_3 = 2250, RPM_4 = 2350, RPM_5 = 2550, RPM_6 = 2675, RPM_7 = 2800, RPM_8 = 3100, RPM_9 = 3250;
    public static double RPM_0 = 1980, RPM_1 = 2120, RPM_2 = 20160, RPM_3 = 2240, RPM_4 = 2300, RPM_5 = 2380, RPM_6 = 3080, RPM_7 = 3120, RPM_8 = 3090, RPM_9 = 3590;
    public static double HOOD_0 = 0.1, HOOD_1 = 0.175, HOOD_2 = 0.25, HOOD_3 = 0.25, HOOD_4 = 0.625, HOOD_5 = 0.675, HOOD_6 = 0.25, HOOD_7 = 1.0, HOOD_8 = 0.25, HOOD_9 = 0.25;



}
