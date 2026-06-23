package org.firstinspires.ftc.teamcode.main;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierLine;
import com.pedropathing.geometry.Pose;
import com.pedropathing.paths.HeadingInterpolator;
import com.pedropathing.paths.PathChain;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.globals.Localization;
import org.firstinspires.ftc.teamcode.globals.PedroLocalization;
import org.firstinspires.ftc.teamcode.globals.RobotConstants;
import org.firstinspires.ftc.teamcode.pedroPathing.Constants;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.ShooterInterPLUT;
import org.firstinspires.ftc.teamcode.subsystems.Turret;

/*
 FULL LINEAR OPMODE VERSION -- RED FAR SIDE, using ShooterInterPLUT (distance
 -> RPM/hood lookup table) for flywheel/hood, plus Turret for independent
 goal-tracking heading.

 Poses/paths ported straight from RedFarAuto CommandOpMode.
*/

@Autonomous(name = "RedAutoFar")
public class RedAutoFar extends LinearOpMode {

    private Follower follower;
    private PedroLocalization pedroLoc;
    private ShooterInterPLUT shooter;
    private Turret turret;
    private Intake intake;
    private TelemetryManager telemetryM;

    // ---------------- HEADINGS ----------------
    private static final double H0 = Math.toRadians(0);
    private static final boolean IS_RED_ALLIANCE = true;

    // ---------------- POSES ----------------
    private final Pose startPose               = new Pose(86.1, 6.74, Math.toRadians(0));
    private final Pose pose1                   = new Pose(90.1, 13, Math.toRadians(0));
    private final Pose humanPlayerRight        = new Pose(134, 5.8, Math.toRadians(0));
    private final Pose collectLastMarkCP       = new Pose(109.430, 37.845, Math.toRadians(-60));
    private final Pose collectLastMark         = new Pose(128.360, 39, Math.toRadians(0));
    private final Pose humanPlayerRightSlightBack = new Pose(110, 7.8, Math.toRadians(0));
    private final Pose poseAfterMiss           = new Pose(110, 35, Math.toRadians(0));

    // ---------------- PATHS ----------------
    private PathChain path1, path2, path3, path4, path5, path6, path7, leave;

    @Override
    public void runOpMode() throws InterruptedException {

        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();

        follower = Constants.createFollower(hardwareMap);
        follower.setMaxPower(1.0);
        follower.setStartingPose(startPose);

        Localization.init(follower);
        RobotConstants.chosenAlliance = "RED";
        RobotConstants.redGoalPose = new Pose(134.8, 148, Math.toRadians(90));

        pedroLoc = new PedroLocalization(follower);

        shooter = new ShooterInterPLUT();
        shooter.init(hardwareMap, pedroLoc);
        shooter.setAlliance(IS_RED_ALLIANCE);
        shooter.setAutoShootMode(true);

        turret = new Turret(hardwareMap);

        intake = new Intake(hardwareMap, telemetryM);
        servoClose();

        buildPaths();

        telemetry.addData("Status", "Ready -- waiting for start");
        telemetry.addData("Alliance", "RED FAR");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        // ---------------- AUTO ----------------

        shooterOn();

        // path1 is a short nudge forward -- mirror the 200ms timeout from the
        // CommandOpMode by just doing a timed follow instead of waiting for isBusy.
        followTimed(path1, 200);
        waitForShooterSpeed();
        shooterSequence();

        follow(path2);
        waitMillis(200);
        shooterSequence();

        follow(path4);
        waitMillis(200);
        shooterSequence();

        // path6 runs with autoIntake() in parallel inside the follow loop
        followWithIntake(path6);
        waitMillis(200);
        shooterSequence();

        followWithIntake(path6);
        waitMillis(200);
        shooterSequence();

        followWithIntake(path6);
        waitMillis(200);
        shooterSequence();

        follow(path7);
        waitMillis(200);
        shooterSequence();

        follow(leave);

        intakeOff();

        telemetry.addLine("AUTO DONE");
        telemetry.update();
    }

    // ---------------------------------------------------
    // BUILD PATHS
    // ---------------------------------------------------

    private void buildPaths() {

        path1 = follower.pathBuilder()
                .addPath(new BezierLine(
                        startPose,
                        pose1
                ))
                .setHeadingInterpolation(
                        HeadingInterpolator.piecewise(
                                new HeadingInterpolator.PiecewiseNode(
                                        0, .15,
                                        HeadingInterpolator.linear(H0, pose1.getHeading())
                                ),
                                new HeadingInterpolator.PiecewiseNode(
                                        .15, 1.0,
                                        HeadingInterpolator.constant(pose1.getHeading())
                                )
                        )
                )
                .build();

        path2 = follower.pathBuilder()
                .addPath(new BezierLine(
                        startPose,
                        new Pose(humanPlayerRight.getX() - 4.5, humanPlayerRight.getY(), humanPlayerRight.getHeading())
                ))
                .setHeadingInterpolation(
                        HeadingInterpolator.piecewise(
                                new HeadingInterpolator.PiecewiseNode(
                                        0, 1.0,
                                        HeadingInterpolator.linear(Math.toRadians(0), Math.toRadians(0))
                                )
                        )
                )
                .addPath(new BezierLine(
                        new Pose(humanPlayerRight.getX() - 4.5, humanPlayerRight.getY(), humanPlayerRight.getHeading()),
                        new Pose(pose1.getX() + 4, pose1.getY() - 3, pose1.getHeading())
                ))
                .setHeadingInterpolation(
                        HeadingInterpolator.piecewise(
                                new HeadingInterpolator.PiecewiseNode(
                                        0, .7,
                                        HeadingInterpolator.tangent.reverse()
                                ),
                                new HeadingInterpolator.PiecewiseNode(
                                        .7, 1.0,
                                        HeadingInterpolator.constant(pose1.getHeading())
                                )
                        ))
                .build();

        path3 = follower.pathBuilder()
                .addPath(new BezierLine(
                        new Pose(humanPlayerRight.getX() - 8, humanPlayerRight.getY() + 3.2, humanPlayerRight.getHeading()),
                        new Pose(pose1.getX() + 4, pose1.getY() - 3, pose1.getHeading())
                ))
                .setHeadingInterpolation(
                        HeadingInterpolator.piecewise(
                                new HeadingInterpolator.PiecewiseNode(
                                        0, .7,
                                        HeadingInterpolator.tangent.reverse()
                                ),
                                new HeadingInterpolator.PiecewiseNode(
                                        .7, 1.0,
                                        HeadingInterpolator.constant(pose1.getHeading())
                                )
                        )
                )
                .build();

        path4 = follower.pathBuilder()
                .addPath(new BezierLine(
                        pose1, collectLastMarkCP
                ))
                .setHeadingInterpolation(
                        HeadingInterpolator.piecewise(
                                new HeadingInterpolator.PiecewiseNode(
                                        0, .65,
                                        HeadingInterpolator.tangent
                                ),
                                new HeadingInterpolator.PiecewiseNode(
                                        .65, 1.0,
                                        HeadingInterpolator.constant(H0)
                                )
                        ))
                .addPath(new BezierLine(
                        collectLastMarkCP, collectLastMark
                ))
                .setConstantHeadingInterpolation(H0)
                .addPath(new BezierLine(
                        collectLastMark,
                        new Pose(pose1.getX() + 4, pose1.getY() - 3, pose1.getHeading())
                ))
                .setHeadingInterpolation(
                        HeadingInterpolator.piecewise(
                                new HeadingInterpolator.PiecewiseNode(
                                        0, 0.6,
                                        HeadingInterpolator.tangent.reverse()
                                ),
                                new HeadingInterpolator.PiecewiseNode(
                                        0.6, 1,
                                        HeadingInterpolator.constant(H0)
                                )
                        ))
                .build();

        path5 = follower.pathBuilder()
                .addPath(new BezierLine(
                        new Pose(humanPlayerRight.getX() - 8, humanPlayerRight.getY() + 3.2, humanPlayerRight.getHeading()),
                        new Pose(collectLastMark.getX() - 2, collectLastMark.getY() - 10, collectLastMark.getHeading())
                ))
                .setHeadingInterpolation(
                        HeadingInterpolator.piecewise(
                                new HeadingInterpolator.PiecewiseNode(
                                        0, .7,
                                        HeadingInterpolator.tangent
                                ),
                                new HeadingInterpolator.PiecewiseNode(
                                        .7, 1.0,
                                        HeadingInterpolator.constant(Math.toRadians(90))
                                )
                        )
                )
                .addPath(new BezierLine(
                        collectLastMark,
                        new Pose(pose1.getX() + 4, pose1.getY() - 3, pose1.getHeading())
                ))
                .setHeadingInterpolation(
                        HeadingInterpolator.piecewise(
                                new HeadingInterpolator.PiecewiseNode(
                                        0, .7,
                                        HeadingInterpolator.tangent.reverse()
                                ),
                                new HeadingInterpolator.PiecewiseNode(
                                        .7, 1.0,
                                        HeadingInterpolator.constant(pose1.getHeading())
                                )
                        )
                )
                .build();

        path6 = follower.pathBuilder()
                .addPath(new BezierLine(
                        pose1,
                        new Pose(humanPlayerRight.getX() - 8, humanPlayerRight.getY() + 5, humanPlayerRight.getHeading())
                ))
                .setHeadingInterpolation(
                        HeadingInterpolator.piecewise(
                                new HeadingInterpolator.PiecewiseNode(
                                        0, 0.7,
                                        HeadingInterpolator.linear(Math.toRadians(0), Math.toRadians(0))
                                ),
                                new HeadingInterpolator.PiecewiseNode(
                                        0.7, 1.0,
                                        HeadingInterpolator.constant(Math.toRadians(10))
                                )
                        )
                )
                .addPath(new BezierLine(
                        new Pose(humanPlayerRight.getX() - 8, humanPlayerRight.getY() + 3.2, humanPlayerRight.getHeading()),
                        new Pose(collectLastMark.getX() - 2, collectLastMark.getY() - 7, collectLastMark.getHeading())
                ))
                .setHeadingInterpolation(
                        HeadingInterpolator.piecewise(
                                new HeadingInterpolator.PiecewiseNode(
                                        0, .7,
                                        HeadingInterpolator.tangent
                                ),
                                new HeadingInterpolator.PiecewiseNode(
                                        .7, 1.0,
                                        HeadingInterpolator.constant(Math.toRadians(90))
                                )
                        )
                )
                .addPath(new BezierLine(
                        collectLastMark,
                        new Pose(pose1.getX() + 4, pose1.getY() - 3, pose1.getHeading())
                ))
                .setHeadingInterpolation(
                        HeadingInterpolator.piecewise(
                                new HeadingInterpolator.PiecewiseNode(
                                        0, .7,
                                        HeadingInterpolator.tangent.reverse()
                                ),
                                new HeadingInterpolator.PiecewiseNode(
                                        .7, 1.0,
                                        HeadingInterpolator.constant(pose1.getHeading())
                                )
                        )
                )
                .build();

        path7 = follower.pathBuilder()
                .addPath(new BezierLine(
                        startPose,
                        new Pose(humanPlayerRight.getX() - 4.5, humanPlayerRight.getY(), humanPlayerRight.getHeading())
                ))
                .setHeadingInterpolation(
                        HeadingInterpolator.piecewise(
                                new HeadingInterpolator.PiecewiseNode(
                                        0, 1.0,
                                        HeadingInterpolator.linear(Math.toRadians(0), Math.toRadians(0))
                                )
                        )
                )
                .addPath(new BezierLine(
                        new Pose(humanPlayerRight.getX() - 4.5, humanPlayerRight.getY(), humanPlayerRight.getHeading()),
                        new Pose(pose1.getX(), pose1.getY() - 5, pose1.getHeading())
                ))
                .setHeadingInterpolation(
                        HeadingInterpolator.piecewise(
                                new HeadingInterpolator.PiecewiseNode(
                                        0, .7,
                                        HeadingInterpolator.tangent.reverse()
                                ),
                                new HeadingInterpolator.PiecewiseNode(
                                        .7, 1.0,
                                        HeadingInterpolator.constant(pose1.getHeading())
                                )
                        ))
                .build();

        leave = follower.pathBuilder()
                .addPath(new BezierLine(
                        pose1, new Pose(pose1.getX() + 15, pose1.getY())
                ))
                .setConstantHeadingInterpolation(H0)
                .build();
    }

    // ---------------------------------------------------
    // FOLLOW PATH (normal)
    // ---------------------------------------------------

    private void follow(PathChain path) {
        follower.followPath(path);
        while (opModeIsActive() && follower.isBusy()) {
            Localization.update();
            shooter.update();
            turret.periodic();
            telemetry.addData("X", follower.getPose().getX());
            telemetry.addData("Y", follower.getPose().getY());
            telemetry.addData("Heading", Math.toDegrees(follower.getPose().getHeading()));
            telemetry.update();
        }
    }

    // ---------------------------------------------------
    // FOLLOW PATH with autoIntake() running in the loop
    // (mirrors ParallelCommandGroup(FollowPathCommand, autoIntakeCommand))
    // ---------------------------------------------------

    private void followWithIntake(PathChain path) {
        follower.followPath(path);
        while (opModeIsActive() && follower.isBusy()) {
            Localization.update();
            shooter.update();
            turret.periodic();
            intake.autoIntake();
            telemetry.addData("X", follower.getPose().getX());
            telemetry.addData("Y", follower.getPose().getY());
            telemetry.addData("Heading", Math.toDegrees(follower.getPose().getHeading()));
            telemetry.update();
        }
    }

    // ---------------------------------------------------
    // FOLLOW PATH with a hard time cap (ms)
    // (mirrors FollowPathCommand.withTimeout())
    // ---------------------------------------------------

    private void followTimed(PathChain path, long maxMs) {
        follower.followPath(path);
        long start = System.currentTimeMillis();
        while (opModeIsActive() && follower.isBusy()
                && System.currentTimeMillis() - start < maxMs) {
            Localization.update();
            shooter.update();
            turret.periodic();
            telemetry.addData("X", follower.getPose().getX());
            telemetry.addData("Y", follower.getPose().getY());
            telemetry.addData("Heading", Math.toDegrees(follower.getPose().getHeading()));
            telemetry.update();
        }
    }

    // ---------------------------------------------------
    // SHOOT CYCLE
    // ---------------------------------------------------

    private void shooterSequence() {
        servoOpen();
        intake.powerFullIntake(Intake.intakeSpeed);
        waitMillis(600);
        servoClose();
        intake.autoIntake();
    }

    // ---------------------------------------------------
    // WAIT FOR SHOOTER SPEED
    // (mirrors shooterAtSpeedCommand)
    // ---------------------------------------------------

    private void waitForShooterSpeed() {
        while (opModeIsActive() && !shooter.isAtSpeed()) {
            Localization.update();
            shooter.update();
            turret.periodic();
            telemetry.addData("Waiting for shooter speed...", shooter.getCurrentRPM());
            telemetry.update();
            idle();
        }
    }

    // ---------------------------------------------------
    // HELPERS
    // ---------------------------------------------------

    private void intakeOff() {
        intake.powerFullIntake(0.0);
    }

    private void shooterOn() {
        shooter.setAutoShootMode(true);
    }

    private void servoOpen() {
        intake.openStopper(true);
    }

    private void servoClose() {
        intake.openStopper(false);
    }

    private void waitMillis(long ms) {
        long startTime = System.currentTimeMillis();
        while (opModeIsActive() && System.currentTimeMillis() - startTime < ms) {
            Localization.update();
            shooter.update();
            turret.periodic();
            telemetry.update();
            idle();
        }
    }
}