package org.firstinspires.ftc.teamcode.subsystems;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;
import com.seattlesolvers.solverslib.hardware.servos.ServoExGroup;

import org.firstinspires.ftc.teamcode.globals.Localization;
import org.firstinspires.ftc.teamcode.globals.RobotConstants;

@Configurable
public class Turret extends SubsystemBase {

    public final ServoEx servoRightBack;
    public final ServoEx servoLeftBack;
    public final ServoExGroup turretServos;

    /*
     * Logical turret-angle range:
     *
     * 0 radians  = 0 degrees
     * 2π radians = 360 degrees
     */
    public static double minimumValueRad = 0.0;
    public static double maximumValueRad =
            2.0 * Math.PI;

    /*
     * Logical ServoEx range for one full turret rotation.
     */
    public static double minPosServos = 0.08;
    public static double maxPosServos = 0.895;

    /*
     * Maximum logical servo-position change per periodic loop.
     */
    public static double maxStepPerLoop = 0.09;

    /*
     * Wrap detection regions.
     */
    public static double wrapLow = minPosServos + 0.02;
    public static double wrapHigh = maxPosServos - 0.07;

    /*
     * This is a physically safe unwind location.
     *
     * It is not the mathematical midpoint of 0.08–0.895.
     */
    public static double safeMiddle = 0.40;

    /*
     * The turret is mounted opposite Pedro Pathing's
     * robot-forward direction.
     */
    public static double turretMountOffset = Math.PI;

    /*
     * If the robot is farther than this distance from the goal,
     * it will aim at a changed / adjusted goal pose.
     */
    public static double farShotDistanceThreshold = 110.0;

    /*
     * FAR SHOT GOAL POSE PLACEHOLDERS
     *
     * These are offsets added to the real goal pose.
     *
     * Example:
     * redFarGoalXOffset = 3.0 means aim 3 units more in X
     * redFarGoalYOffset = -2.0 means aim 2 units less in Y
     *
     * Start with small values like:
     * 2, -2, 5, -5
     */
    public static double redFarGoalXOffset = -5.0;
    public static double redFarGoalYOffset = 0.0;

    public static double blueFarGoalXOffset = 0.0;
    public static double blueFarGoalYOffset = 0.0;

    private double currentServoPosition =
            safeMiddle;

    private double finalTargetPosition =
            safeMiddle;

    private double previousTargetPosition =
            safeMiddle;

    private boolean routingThroughMiddle = false;

    private double currentMovementLeadRadians = 0.0;
    private double currentTargetHeadingRadians = 0.0;

    private double currentDistanceToGoal = 0.0;
    private boolean usingFarAdjustedGoal = false;

    public Turret(HardwareMap hardwareMap) {

        servoRightBack =
                new ServoEx(
                        hardwareMap,
                        "trb"
                );

        servoLeftBack =
                new ServoEx(
                        hardwareMap,
                        "tlb"
                );

        PwmControl.PwmRange turretPwmRange =
                new PwmControl.PwmRange(
                        500,
                        2500
                );

        servoRightBack.setPwm(
                turretPwmRange
        );

        servoLeftBack.setPwm(
                turretPwmRange
        );

        turretServos =
                new ServoExGroup(
                        servoRightBack,
                        servoLeftBack
                );

        /*
         * Keep these settings only when the turret moves
         * in the correct physical direction.
         */
        servoLeftBack.setInverted(true);
        servoRightBack.setInverted(true);

        commandPosition(
                currentServoPosition
        );
    }

    @Override
    public void periodic() {

        Pose robotPose =
                Localization.getPose();

        Pose baseGoalPose =
                getGoalPose();

        /*
         * This is the important part:
         *
         * If distance is more than 110,
         * use adjusted/fake goal pose.
         *
         * If distance is less than or equal to 110,
         * use normal goal pose.
         */
        Pose goalPose =
                getDistanceAdjustedGoalPose(
                        robotPose,
                        baseGoalPose
                );

        currentTargetHeadingRadians =
                calculateTargetHeading(
                        robotPose,
                        goalPose
                );

        double targetServoPosition =
                headingToTurretPos(
                        currentTargetHeadingRadians
                );

        moveToPosition(
                targetServoPosition
        );
    }

    private Pose getGoalPose() {

        return "RED".equalsIgnoreCase(
                RobotConstants.chosenAlliance
        )
                ? RobotConstants.redGoalPose
                : RobotConstants.blueGoalPose;
    }

    /*
     * This method checks the distance to the real goal.
     *
     * If distance > 110:
     *      returns a changed goal pose.
     *
     * If distance <= 110:
     *      returns the normal goal pose.
     */
    private Pose getDistanceAdjustedGoalPose(
            Pose robotPose,
            Pose baseGoalPose
    ) {

        double dx =
                baseGoalPose.getX()
                        - robotPose.getX();

        double dy =
                baseGoalPose.getY()
                        - robotPose.getY();

        currentDistanceToGoal =
                Math.hypot(
                        dx,
                        dy
                );

        usingFarAdjustedGoal =
                currentDistanceToGoal > farShotDistanceThreshold;

        if (!usingFarAdjustedGoal) {
            return baseGoalPose;
        }

        if ("RED".equalsIgnoreCase(
                RobotConstants.chosenAlliance
        )) {

            return new Pose(
                    baseGoalPose.getX() + redFarGoalXOffset,
                    baseGoalPose.getY() + redFarGoalYOffset,
                    baseGoalPose.getHeading()
            );

        } else {

            return new Pose(
                    baseGoalPose.getX() + blueFarGoalXOffset,
                    baseGoalPose.getY() + blueFarGoalYOffset,
                    baseGoalPose.getHeading()
            );
        }
    }

    /**
     * Calculates turret angle relative to the robot and
     * includes shooting-while-moving lead.
     */
    public double calculateTargetHeading(
            Pose robotPose,
            Pose goalPose
    ) {

        double dx =
                goalPose.getX()
                        - robotPose.getX();

        double dy =
                goalPose.getY()
                        - robotPose.getY();

        double absoluteTargetHeading =
                Math.atan2(dy, dx);

//        currentMovementLeadRadians =
//                Shooter.calculateMovementLeadRadians(
//                        robotPose,
//                        goalPose
//                );

        /*
         * Add the lead to the field-relative goal heading.
         */
        absoluteTargetHeading +=
                currentMovementLeadRadians;

        double robotHeading =
                robotPose.getHeading();

        double turretHeading =
                absoluteTargetHeading
                        - robotHeading
                        + turretMountOffset;

        return normalizeRadians(
                turretHeading
        );
    }

    /**
     * Converts:
     *
     * 0–2π radians
     *
     * into:
     *
     * minPosServos–maxPosServos
     */
    public double headingToTurretPos(
            double headingRadians
    ) {

        double position =
                (
                        (maxPosServos - minPosServos)
                                * (
                                headingRadians
                                        - minimumValueRad
                        )
                                / (
                                maximumValueRad
                                        - minimumValueRad
                        )
                ) + minPosServos;

        return clamp(position);
    }

    /**
     * Converts an angle to:
     *
     * 0 <= angle < 2π
     */
    private double normalizeRadians(double angle) {

        double fullRotation =
                2.0 * Math.PI;

        double normalized =
                angle % fullRotation;

        if (normalized < 0.0) {
            normalized += fullRotation;
        }

        return normalized;
    }

    private double clamp(double position) {

        return Math.max(
                minPosServos,
                Math.min(
                        maxPosServos,
                        position
                )
        );
    }

    /**
     * Handles direct aiming and 0°/360° wrap crossings.
     */
    private void moveToPosition(
            double targetPosition
    ) {

        targetPosition =
                clamp(targetPosition);

        finalTargetPosition =
                targetPosition;

        boolean crossHighToLow =
                previousTargetPosition > wrapHigh
                        && targetPosition < wrapLow;

        boolean crossLowToHigh =
                previousTargetPosition < wrapLow
                        && targetPosition > wrapHigh;

        if (!routingThroughMiddle
                && (
                crossHighToLow
                        || crossLowToHigh
        )) {

            routingThroughMiddle = true;
        }

        previousTargetPosition =
                targetPosition;

        double activeTarget =
                routingThroughMiddle
                        ? clamp(safeMiddle)
                        : finalTargetPosition;

        double nextPosition =
                moveToward(
                        currentServoPosition,
                        activeTarget,
                        maxStepPerLoop
                );

        commandPosition(
                nextPosition
        );

        if (routingThroughMiddle
                && Math.abs(
                currentServoPosition
                        - clamp(safeMiddle)
        ) < 0.0001) {

            routingThroughMiddle = false;
        }
    }

    /**
     * Smoothly moves toward the requested servo position.
     */
    private double moveToward(
            double current,
            double target,
            double maxStep
    ) {

        double error =
                target - current;

        if (Math.abs(error) <= maxStep) {
            return target;
        }

        double dynamicStep =
                Math.min(
                        Math.abs(error) * 0.4,
                        maxStep
                );

        return current
                + Math.signum(error)
                * dynamicStep;
    }

    /**
     * Sends the logical position to both turret servos.
     */
    public void commandPosition(
            double position
    ) {

        position = clamp(position);

        currentServoPosition =
                position;

        turretServos.set(position);
    }

    public void setPosition(double position) {
        moveToPosition(position);
    }

    public double getServoPosition() {
        return currentServoPosition;
    }

    public double getFinalTargetPosition() {
        return finalTargetPosition;
    }

    public boolean isRoutingThroughMiddle() {
        return routingThroughMiddle;
    }

    public double getCurrentTargetHeadingRadians() {
        return currentTargetHeadingRadians;
    }

    public double getCurrentTargetHeadingDegrees() {

        return Math.toDegrees(
                currentTargetHeadingRadians
        );
    }

    public double getMovementLeadRadians() {
        return currentMovementLeadRadians;
    }

    public double getMovementLeadDegrees() {

        return Math.toDegrees(
                currentMovementLeadRadians
        );
    }

    public double getCurrentDistanceToGoal() {
        return currentDistanceToGoal;
    }

    public boolean isUsingFarAdjustedGoal() {
        return usingFarAdjustedGoal;
    }

    public double getTargetHeadingDeg(
            Pose robotPose,
            Pose goalPose
    ) {

        return Math.toDegrees(
                calculateTargetHeading(
                        robotPose,
                        goalPose
                )
        );
    }
}