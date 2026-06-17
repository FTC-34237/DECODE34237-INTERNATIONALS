package org.firstinspires.ftc.teamcode.globals;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.pedropathing.math.Vector;
import com.qualcomm.robotcore.hardware.HardwareMap;

import static org.firstinspires.ftc.teamcode.globals.RobotConstants.*;

/**
 * Localization wrapper using Pedro Pathing's Follower + on-demand Limelight correction.
 *
 * Pedro handles Pinpoint odometry internally every update().
 * Call relocalize() manually (e.g. Gamepad2 dpad_up after shooting) to snap Pedro's
 * pose to the Limelight AprilTag pose — correcting accumulated Pinpoint drift.
 *
 * Exposes getDistanceToGoal() and getHeadingErrorToGoal() for Drivetrain and Shooter.
 */
public class PedroLocalization {
    private final Follower follower;
    private boolean llValid = false;

    public PedroLocalization(Follower follower) {
        this.follower = follower;
    }

    /**
     * Initialize Limelight. Call once in OpMode init().
     */
//    public void initLimelight(HardwareMap hwMap) {
//        LimelightLocalization.init(hwMap);
//    }
//
//    /**
//     * Update pose: Pedro odometry only (no automatic Limelight blend).
//     * Call this every loop BEFORE reading any pose values.
//     * To correct drift, call relocalize() separately when needed.
//     */
//    public void update() {
//        follower.update();               // Pedro reads Pinpoint odometry
//        LimelightLocalization.update();  // refresh Limelight data (no auto-blend)
//        llValid = LimelightLocalization.isValid();
//    }
//
//    /**
//     * One-shot re-localization: snaps Pedro's pose to Limelight's AprilTag pose.
//     *
//     * Call this after shooting (Gamepad2 dpad_up) to correct accumulated Pinpoint drift.
//     * Returns true if an AprilTag was visible and pose was corrected.
//     * Returns false if no tag visible — pose is left unchanged.
//     */
//    public boolean relocalize() {
//        LimelightLocalization.update();
//        if (LimelightLocalization.isValid()) {
//            follower.setPose(new Pose(
//                    LimelightLocalization.getX(),
//                    LimelightLocalization.getY(),
//                    follower.getPose().getHeading()
//            ));
//            llValid = true;
//            return true;   // pose corrected successfully
//        }
//        llValid = false;
//        return false;      // no AprilTag visible, pose unchanged
//    }

    // ─── Position Getters ───────────────────────────────────────────────────

    public double getX()          { return follower.getPose().getX(); }
    public double getY()          { return follower.getPose().getY(); }
    public double getHeading()    { return follower.getPose().getHeading(); }
    public double getHeadingDeg() { return Math.toDegrees(follower.getPose().getHeading()); }
    public boolean isLimelightValid() { return llValid; }

    /**
     * Straight-line distance from robot to goal (inches).
     */
    public double getDistanceToGoal(boolean isRed) {
        double goalX = isRed ? RED_GOAL_X : BLUE_GOAL_X;
        double goalY = isRed ? RED_GOAL_Y : BLUE_GOAL_Y;
        double dx = goalX - getX();
        double dy = goalY - getY();
        return Math.sqrt(dx * dx + dy * dy);
    }

    /**
     * Heading error to face the goal (radians).
     * Positive = need to turn CCW, Negative = need to turn CW.
     */
    public double getHeadingErrorToGoal(boolean isRed) {
        double goalX = isRed ? RED_GOAL_X : BLUE_GOAL_X;
        double goalY = isRed ? RED_GOAL_Y : BLUE_GOAL_Y;
        double targetHeading = Math.atan2(goalY - getY(), goalX - getX());
        double error = targetHeading - getHeading();

        // Normalize to [-PI, PI]
        while (error >  Math.PI) error -= 2 * Math.PI;
        while (error < -Math.PI) error += 2 * Math.PI;

        return error;
    }

    /** Direct access to Pedro's Follower for path following in auto. */
    public Follower getFollower() { return follower; }

    public Vector getVelocity() { return follower.getVelocity();}
}
