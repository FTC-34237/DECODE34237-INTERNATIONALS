// Turret.java
package org.firstinspires.ftc.teamcode.subsystems;

import static org.firstinspires.ftc.teamcode.globals.RobotConstants.blueGoalPose;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.chosenAlliance;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.redGoalPose;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.hardware.servos.ServoEx;
import com.seattlesolvers.solverslib.hardware.servos.ServoExGroup;

import org.firstinspires.ftc.teamcode.globals.Localization;

@Configurable
public class Turret extends SubsystemBase {

    public final ServoEx servoRightBack;
    public final ServoEx servoLeftBack;
    public final ServoExGroup turretServos;

    /*
     * Turret angle range:
     *
     * 0 radians      = 0 degrees
     * 2π radians     = 360 degrees
     */
    public static double minimumValueRad = 0.0;
    public static double maximumValueRad = 2.0 * Math.PI;

    /*
     * Servo range:
     *
     * 0.000 = 0 degrees
     * 0.775 = 360 degrees
     */
    public static double minPosServos = 0.08;
    public static double maxPosServos = 0.895;

    /*
     * Maximum logical servo-position movement per periodic loop.
     */
    public static double maxStepPerLoop = 0.09;

    /*
     * Wrap zones.
     *
     * wrapLow  = approximately 67 degrees
     * wrapHigh = approximately 314 degrees
     */
    public static double wrapLow = 0.105;
    public static double wrapHigh = 0.825;

    /*
     * Exact middle of 0.000–0.775:
     *
     * 0.775 / 2 = 0.3875
     *
     * This represents 180 degrees.
     */
    public static double safeMiddle = 0.40;

    /*
     * The turret is mounted 180 degrees opposite
     * Pedro Pathing's robot-forward direction.
     */
    public static double turretMountOffset = Math.PI;

    /*
     * Start the software at the mathematical middle.
     *
     * The physical turret should also be placed at this
     * position before the OpMode starts.
     */
    private double currentServoPosition = safeMiddle;
    private double finalTargetPosition = safeMiddle;
    private double previousTargetPosition = safeMiddle;

    private boolean routingThroughMiddle = false;

    public Turret(HardwareMap hardwareMap) {

        servoRightBack = new ServoEx(
                hardwareMap,
                "trb"
        );

        servoLeftBack = new ServoEx(
                hardwareMap,
                "tlb"
        );

        PwmControl.PwmRange turretPwmRange =
                new PwmControl.PwmRange(500, 2500);

        servoRightBack.setPwm(turretPwmRange);
        servoLeftBack.setPwm(turretPwmRange);

        turretServos = new ServoExGroup(
                servoRightBack,
                servoLeftBack
        );

        /*
         * Keep these only if both servos physically move
         * the turret in the correct direction.
         */
        servoLeftBack.setInverted(true);
        servoRightBack.setInverted(true);

        commandPosition(currentServoPosition);
    }

    @Override
    public void periodic() {

        Pose robotPose = Localization.getPose();

        Pose goalPose = "RED".equals(chosenAlliance)
                ? redGoalPose
                : blueGoalPose;

        double targetHeading =
                calculateTargetHeading(robotPose, goalPose);

        double targetServoPosition =
                headingToTurretPos(targetHeading);

        moveToPosition(targetServoPosition);
    }

    /**
     * Calculates the required turret angle relative to the robot.
     *
     * absoluteTargetHeading = field direction from robot to goal
     * robotHeading          = direction robot is facing
     * turretMountOffset     = physical turret mounting correction
     */
    public double calculateTargetHeading(
            Pose robotPose,
            Pose goalPose
    ) {

        double dx = goalPose.getX() - robotPose.getX();
        double dy = goalPose.getY() - robotPose.getY();

        /*
         * Math.atan2 returns radians.
         */
        double absoluteTargetHeading = Math.atan2(dy, dx);

        /*
         * Pedro Pathing heading is also radians.
         */
        double robotHeading = robotPose.getHeading();

        double turretHeading =
                absoluteTargetHeading
                        - robotHeading
                        + turretMountOffset;

        return normalizeRadians(turretHeading);
    }

    /**
     * Maps:
     *
     * 0–2π radians
     *
     * into:
     *
     * 0.000–0.775 servo position
     */
    public double headingToTurretPos(double headingRad) {

        double position =
                ((maxPosServos - minPosServos)
                        * (headingRad - minimumValueRad)
                        / (maximumValueRad - minimumValueRad))
                        + minPosServos;

        return clamp(position);
    }

    /**
     * Converts any angle into the range:
     *
     * 0 <= angle < 2π
     */
    private double normalizeRadians(double angle) {

        double fullRotation = 2.0 * Math.PI;
        double normalized = angle % fullRotation;

        if (normalized < 0.0) {
            normalized += fullRotation;
        }

        return normalized;
    }

    /**
     * Keeps servo commands inside the configured turret range.
     */
    private double clamp(double position) {

        return Math.max(
                minPosServos,
                Math.min(maxPosServos, position)
        );
    }

    /**
     * Handles normal aiming and 0°/360° wrap crossings.
     */
    private void moveToPosition(double targetPosition) {

        targetPosition = clamp(targetPosition);
        finalTargetPosition = targetPosition;

        /*
         * Detect target crossing from the high side
         * of the range to the low side.
         *
         * Example:
         *
         * previous target = 0.74
         * new target      = 0.02
         */
        boolean crossHighToLow =
                previousTargetPosition > wrapHigh
                        && targetPosition < wrapLow;

        /*
         * Detect the opposite crossing.
         *
         * Example:
         *
         * previous target = 0.02
         * new target      = 0.74
         */
        boolean crossLowToHigh =
                previousTargetPosition < wrapLow
                        && targetPosition > wrapHigh;

        if (!routingThroughMiddle
                && (crossHighToLow || crossLowToHigh)) {

            routingThroughMiddle = true;
        }

        /*
         * Store the target for comparison on the next loop.
         */
        previousTargetPosition = targetPosition;

        /*
         * During wrapping, first unwind to the safe midpoint.
         * Otherwise, move directly toward the final target.
         */
        double activeTarget = routingThroughMiddle
                ? clamp(safeMiddle)
                : finalTargetPosition;

        double nextPosition = moveToward(
                currentServoPosition,
                activeTarget,
                maxStepPerLoop
        );

        commandPosition(nextPosition);

        /*
         * Once the midpoint is reached, release the wrap latch.
         * The next periodic loop will move toward the latest
         * final target.
         */
        if (routingThroughMiddle
                && Math.abs(
                currentServoPosition - clamp(safeMiddle)
        ) < 0.0001) {

            routingThroughMiddle = false;
        }
    }

    /**
     * Smoothly moves the servo command toward the target.
     */
    private double moveToward(
            double current,
            double target,
            double maxStep
    ) {

        double error = target - current;

        if (Math.abs(error) <= maxStep) {
            return target;
        }

        /*
         * Faster while far away, slower near the target.
         */
        double dynamicStep = Math.min(
                Math.abs(error) * 0.4,
                maxStep
        );

        return current
                + Math.signum(error) * dynamicStep;
    }

    /**
     * Sends the position to the servos.
     *
     * Clamping here prevents any other method from bypassing
     * the configured range.
     */
    public void commandPosition(double position) {

        position = clamp(position);

        currentServoPosition = position;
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

    public double getTargetHeadingDeg(
            Pose robotPose,
            Pose goalPose
    ) {

        return Math.toDegrees(
                calculateTargetHeading(robotPose, goalPose)
        );
    }
}