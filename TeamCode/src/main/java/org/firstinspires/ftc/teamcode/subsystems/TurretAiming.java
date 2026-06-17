package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.controller.PIDFController;

import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.globals.RobotConstants;

/**
 * Turret aiming — POSITIONAL servo with TWO-POINT calibration.
 *
 * Two aiming modes:
 *   1. Odometry  (update / updateWithVision) — used by AUTOS. Unchanged.
 *   2. Limelight-only (aimLimelightOnly)     — used by TELEOP only. Drives the
 *      turret so the tag's tx -> 0 (plus an optional far-side offset). This
 *      method is NOT called by any auto, so autos remain odometry-only.
 */
@Config
public class TurretAiming {

    // ── Encoder geometry (monitor only; 360° turret = 37284 ticks) ───────
    public static double TICKS_PER_REVOLUTION = 37284;
    public static double TICKS_PER_RADIAN     = TICKS_PER_REVOLUTION / (2.0 * Math.PI);

    // ── TWO-POINT SERVO CALIBRATION ──────────────────────────────────────
    public static double CAL_ANGLE_A_DEG = -90.0;
    public static double CAL_SERVO_A     = 0.7010;
    public static double CAL_ANGLE_B_DEG =  90.0;
    public static double CAL_SERVO_B     = 0.0680;

    // ── Zone trim (degrees) for ODOMETRY aiming (autos) ──────────────────
    // RED side
    public static double TURRET_TRIM_RED_CLOSE_DEG = -32.0;   // red close side  (Y >= GOAL_ZONE_Y)
    public static double TURRET_TRIM_RED_FAR_DEG   = -28.7;   // red far side  (Y <  GOAL_ZONE_Y)
    // BLUE side
    public static double TURRET_TRIM_BLUE_CLOSE_DEG = -32.0;  // blue close side (Y >= GOAL_ZONE_Y)
    public static double TURRET_TRIM_BLUE_FAR_DEG   = -32.5;  // blue far side  (Y <  GOAL_ZONE_Y)

    // Which alliance is currently active — set this in your OpMode init.
    public static boolean IS_BLUE_ALLIANCE = false;

    // ── Reachable range (radians) ────────────────────────────────────────
    public static double MAX_TURRET_ANGLE_RAD = Math.toRadians(373);
    public static double MIN_TURRET_ANGLE_RAD = Math.toRadians(-373);

    public static double DEAD_ZONE_TICKS = 80.0;

    public static boolean INVERT_HEADING = false;
    public static double TURRET_ZERO_OFFSET_RAD = 0.0;
    public static boolean INVERT_TURRET_OUTPUT = false;

    // ── Vision (Limelight tx) correction — used by odometry updateWithVision ─
    public static boolean VISION_CORRECTION_ENABLED = false;
    public static boolean VISION_INVERT_TX = false;
    public static double VISION_TX_DEADBAND_DEG = 1.0;
    public static double VISION_TX_OFFSET_DEG = 0.0;
    public static double VISION_CORRECTION_GAIN = 0.5;

    // ── Limelight-only aiming (TELEOP) ───────────────────────────────────
    // Closed loop: drives tx -> 0 from the LIVE measured turret angle each loop
    // (camera is on the turret, so each move updates the next tx reading). This
    // converges instead of running away. Per-loop step is clamped so a bad tx
    // can never snap the turret.
    public static double  LL_AIM_GAIN          = 0.3;   // fraction of tx error corrected per loop
    public static double  LL_FAR_TX_OFFSET_DEG = 0.0;   // aim target tx (0 = tag center). Tune per side if needed.
    public static double  LL_CLOSE_TX_OFFSET_DEG = 0.0; // close side aim target tx (0 = tag center)
    public static double  LL_TX_DEADBAND_DEG   = 0.5;   // ignore tiny tx so it doesn't jitter
    public static double  LL_MAX_STEP_DEG      = 6.0;   // max turret move per loop (anti-snap)
    public static boolean LL_INVERT_TX         = true;  // flipped: turret was driving the wrong way

    // Turret physical offset from robot odometry point (inches). Centered = 0.
    public static double TURRET_OFFSET_X = 0.0;
    public static double TURRET_OFFSET_Y = 0.0;

    // ── Hardware ─────────────────────────────────────────────────────────
    private final Servo     servoLeft;
    private final Servo     servoRight;
    private final Follower  follower;

    private final PIDFController pidf;  // unused in positional mode (kept for compat)

    // ── State ────────────────────────────────────────────────────────────
    private double  targetTicks = 0;
    private double  odometryTargetTicks = 0;
    private boolean active      = false;

    private double  visionOffsetTicks = 0;
    private double  lastTx            = 0;
    private boolean lastHadTag        = false;

    // Limelight-only commanded turret angle (radians). Holds last value when
    // no tag is visible so the turret doesn't snap.
    private double  llCommandedAngleRad = 0;
    private boolean llCommandInit       = false;

    private Pose   lastRobotPose        = new Pose(0, 0, 0);
    private Pose   lastGoalPose         = new Pose(144, 144, 0);
    private double lastAngleToGoalField = 0;
    private double lastRobotHeading     = 0;
    private double lastAngleToGoalRobot = 0;
    private double lastRoutedAngle      = 0;
    private double lastServoPos         = 0.5;
    private double lastTrimDeg          = 0.0;

    public TurretAiming(HardwareMap hardwareMap, Follower follower) {
        this.follower = follower;

        servoLeft  = hardwareMap.get(Servo.class, "tlb");
        servoRight = hardwareMap.get(Servo.class, "trb");
        servoLeft.setDirection(Servo.Direction.FORWARD);
        servoRight.setDirection(Servo.Direction.FORWARD);


        pidf = new PIDFController(0, 0, 0, 0);
    }

    // ── Two-point angle <-> servo mapping ────────────────────────────────
    private double servoPosFromAngle(double angleRad) {
        double aA = Math.toRadians(CAL_ANGLE_A_DEG);
        double aB = Math.toRadians(CAL_ANGLE_B_DEG);
        double slope = (CAL_SERVO_B - CAL_SERVO_A) / (aB - aA);
        return (angleRad - aA) * slope + CAL_SERVO_A;
    }
    private double servoPosMin() {
        return Math.min(servoPosFromAngle(MIN_TURRET_ANGLE_RAD), servoPosFromAngle(MAX_TURRET_ANGLE_RAD));
    }
    private double servoPosMax() {
        return Math.max(servoPosFromAngle(MIN_TURRET_ANGLE_RAD), servoPosFromAngle(MAX_TURRET_ANGLE_RAD));
    }

    /** Command the turret directly to an angle (radians), via two-point cal. */
    private void commandAngle(double angleRad) {
        angleRad = Range.clip(angleRad, MIN_TURRET_ANGLE_RAD, MAX_TURRET_ANGLE_RAD);
        double servoPos = servoPosFromAngle(angleRad);
        if (INVERT_TURRET_OUTPUT) servoPos = 1.0 - servoPos;
        servoPos = Range.clip(servoPos, servoPosMin(), servoPosMax());
        servoPos = Range.clip(servoPos, 0.0, 1.0);
        lastServoPos = servoPos;
        servoLeft.setPosition(servoPos);
        servoRight.setPosition(servoPos);
    }

    // ════════════════════════════════════════════════════════════════════
    //  LIMELIGHT-ONLY AIMING  (TELEOP ONLY — autos never call this)
    // ════════════════════════════════════════════════════════════════════
    /**
     * Aim the turret DIRECTLY at the AprilTag — closed loop on tx.
     *
     * Camera is mounted ON the turret, so tx is the angle from the turret's
     * current pointing direction to the tag. Driving tx -> 0 points the turret
     * at the tag center. Because the camera rides on the turret, the NEXT tx
     * reading already reflects this move — a true feedback loop that converges.
     *
     * Anti-runaway design:
     *   - Command is built from the LIVE measured turret angle each loop (NOT an
     *     accumulated internal value), so stale state can't compound.
     *   - The per-loop move is clamped to LL_MAX_STEP_DEG, so a single bad tx
     *     reading can never snap the turret across the field.
     *   - When no tag is visible, the turret HOLDS its current position.
     *
     * @param tx          horizontal angle to tag (deg) from the Limelight
     * @param hasTag      whether a tag is currently seen
     * @param useFarOffset true on far side (uses LL_FAR_TX_OFFSET_DEG as the
     *                     target tx instead of LL_CLOSE_TX_OFFSET_DEG)
     */
    public void aimLimelightOnly(double tx, boolean hasTag, boolean useFarOffset) {
        if (!active) return;

        lastTx     = tx;
        lastHadTag = hasTag;

        // Seed the persistent command ONCE from the live encoder when we first
        // enter limelight mode. After that we move it ONLY by the tx correction
        // — we do NOT re-read the encoder each loop, so encoder drift/noise
        // can't make the turret slowly crawl when the tag is already centered.
        if (!llCommandInit) {
            llCommandedAngleRad = targetTicks / TICKS_PER_RADIAN;
            llCommandInit = true;
        }

        if (hasTag) {
            double targetTx = useFarOffset ? LL_FAR_TX_OFFSET_DEG : LL_CLOSE_TX_OFFSET_DEG;
            double error = tx - targetTx;                 // want this -> 0
            if (Math.abs(error) < LL_TX_DEADBAND_DEG) error = 0;   // centered -> no move
            double signed = LL_INVERT_TX ? -error : error;

            // Move the persistent command by the clamped correction.
            double stepDeg = signed * LL_AIM_GAIN;
            stepDeg = Range.clip(stepDeg, -LL_MAX_STEP_DEG, LL_MAX_STEP_DEG);
            llCommandedAngleRad += Math.toRadians(stepDeg);
        }
        // No tag OR error in deadband: llCommandedAngleRad is unchanged -> the
        // turret holds exactly where it was commanded last loop (no creep).

        llCommandedAngleRad = Range.clip(llCommandedAngleRad,
                MIN_TURRET_ANGLE_RAD, MAX_TURRET_ANGLE_RAD);

        lastRoutedAngle     = llCommandedAngleRad;
        targetTicks         = llCommandedAngleRad * TICKS_PER_RADIAN;
        odometryTargetTicks = targetTicks;

        commandAngle(llCommandedAngleRad);
    }

    /** Re-seed the persistent command from the encoder on next entry to LL mode. */
    public void resetLimelightAim() { llCommandInit = false; }

    // ── Odometry aiming (AUTOS) ──────────────────────────────────────────
    public void face(Pose targetPose, Pose robotPose) {
        double heading = robotPose.getHeading();
        double turretX = robotPose.getX() + TURRET_OFFSET_X * Math.cos(heading)
                - TURRET_OFFSET_Y * Math.sin(heading);
        double turretY = robotPose.getY() + TURRET_OFFSET_X * Math.sin(heading)
                + TURRET_OFFSET_Y * Math.cos(heading);
        double dx = targetPose.getX() - turretX;
        double dy = targetPose.getY() - turretY;

        double angleToGoalField = Math.atan2(dy, dx);
        double signedHeading    = INVERT_HEADING ? -heading : heading;
        double angleToGoalRobot = normalizeAngle(
                angleToGoalField - signedHeading + TURRET_ZERO_OFFSET_RAD);

        double routedAngle = Range.clip(angleToGoalRobot, MIN_TURRET_ANGLE_RAD, MAX_TURRET_ANGLE_RAD);

        lastRobotPose        = robotPose;
        lastGoalPose         = targetPose;
        lastAngleToGoalField = angleToGoalField;
        lastRobotHeading     = heading;
        lastAngleToGoalRobot = angleToGoalRobot;
        lastRoutedAngle      = routedAngle;

        odometryTargetTicks = routedAngle * TICKS_PER_RADIAN;
        targetTicks = odometryTargetTicks + visionOffsetTicks;
    }

    public void setTarget(Pose target) { face(target, follower.getPose()); }

    public void update() {
        Pose robotPose = follower.getPose();
        face(selectGoal(robotPose), robotPose);
        runController();
    }

    public void updateWithVision(double tx, boolean hasTag) {
        Pose robotPose = follower.getPose();
        face(selectGoal(robotPose), robotPose);
        lastTx = tx; lastHadTag = hasTag;
        if (hasTag && VISION_CORRECTION_ENABLED) {
            double biasedTx = tx + VISION_TX_OFFSET_DEG;
            double error    = (Math.abs(biasedTx) < VISION_TX_DEADBAND_DEG) ? 0 : biasedTx;
            double signed   = VISION_INVERT_TX ? -error : error;
            double nudgeTicks = Math.toRadians(signed * VISION_CORRECTION_GAIN) * TICKS_PER_RADIAN;
            targetTicks       = odometryTargetTicks + nudgeTicks;
            visionOffsetTicks = nudgeTicks;
        } else {
            visionOffsetTicks = 0;
            targetTicks = odometryTargetTicks;
        }
        runController();
    }

    public void runController() {
        if (!active) return;

        double minTicks = MIN_TURRET_ANGLE_RAD * TICKS_PER_RADIAN;
        double maxTicks = MAX_TURRET_ANGLE_RAD * TICKS_PER_RADIAN;
        targetTicks = Range.clip(targetTicks, minTicks, maxTicks);

        // Select trim based on alliance and close/far zone.
        // Y < GOAL_ZONE_Y = FAR side; Y >= GOAL_ZONE_Y = CLOSE side.
        boolean isFar = follower.getPose().getY() < Constants.GOAL_ZONE_Y;
        double trimDeg;
        if (IS_BLUE_ALLIANCE) {
            trimDeg = isFar ? TURRET_TRIM_BLUE_FAR_DEG : TURRET_TRIM_BLUE_CLOSE_DEG;
        } else {
            trimDeg = isFar ? TURRET_TRIM_RED_FAR_DEG : TURRET_TRIM_RED_CLOSE_DEG;
        }
        lastTrimDeg = trimDeg;
        double targetRad = targetTicks / TICKS_PER_RADIAN + Math.toRadians(trimDeg);
        commandAngle(targetRad);
    }

    // ── Lifecycle ────────────────────────────────────────────────────────
    public void enable()  { active = true; }
    public void disable() { active = false; visionOffsetTicks = 0; }
    public boolean isEnabled() { return active; }

    // ── Goal selection ───────────────────────────────────────────────────
    private Pose goalOverride = null;
    public void setGoalOverride(Pose goal) { this.goalOverride = goal; }
    public boolean hasGoalOverride() { return goalOverride != null; }
    public Pose selectGoal(Pose robotPose) {
        if (goalOverride != null) return goalOverride;
        return new Pose(Constants.GOAL_DEFAULT_X, Constants.GOAL_DEFAULT_Y);
    }

    // ── Status ───────────────────────────────────────────────────────────
    public boolean isAimed() {return true;}
    public double getCurrentTicks() {return targetTicks;}
    public double  getTargetTicks()         { return targetTicks; }
    public double  getCurrentAngleRadians() { return getCurrentTicks() / TICKS_PER_RADIAN; }
    public double  getTargetAngleRadians()  { return targetTicks / TICKS_PER_RADIAN; }
    public double  getErrorTicks()          { return targetTicks - getCurrentTicks(); }
    public double  getErrorDegrees()        { return Math.toDegrees(getErrorTicks() / TICKS_PER_RADIAN); }
    public double  getLastServoPos()        { return lastServoPos; }
    public double  getLastTrimDeg()         { return lastTrimDeg; }
    public double  getLastTx()              { return lastTx; }
    public boolean getLastHadTag()          { return lastHadTag; }

    public Pose   getLastRobotPose()               { return lastRobotPose; }
    public Pose   getLastGoalPose()                { return lastGoalPose; }
    public double getLastAngleToGoalFieldDegrees() { return Math.toDegrees(lastAngleToGoalField); }
    public double getLastRobotHeadingDegrees()     { return Math.toDegrees(lastRobotHeading); }
    public double getLastAngleToGoalRobotDegrees() { return Math.toDegrees(lastAngleToGoalRobot); }
    public double getLastRoutedAngleDegrees()      { return Math.toDegrees(lastRoutedAngle); }

    public static double normalizeAngle(double angleRadians) {
        double angle = angleRadians % (2.0 * Math.PI);
        if (angle <= -Math.PI) angle += 2.0 * Math.PI;
        if (angle >   Math.PI) angle -= 2.0 * Math.PI;
        return angle;
    }
}