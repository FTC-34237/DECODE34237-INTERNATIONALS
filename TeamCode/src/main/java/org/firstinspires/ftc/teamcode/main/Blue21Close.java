package org.firstinspires.ftc.teamcode.main;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.BezierCurve;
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

@Autonomous(name = "Blue21Close")
public class Blue21Close extends LinearOpMode {

    private Follower follower;
    private PedroLocalization pedroLoc;
    private ShooterInterPLUT shooter;
    private Turret turret;
    private Intake intake;
    private TelemetryManager telemetryM;

    // ---------------- HEADINGS ----------------
    // All mirrored via π - θ. H90 is symmetric.
    private static final double H0      = Math.toRadians(180);
    private static final double H30     = Math.toRadians(150);
    private static final double H60     = Math.toRadians(230);  // mirror of -50°
    private static final double H45     = Math.toRadians(135);
    private static final double H90     = Math.toRadians(90);
    private static final double H_NEG20 = Math.toRadians(200);  // mirror of -20°
    private static final boolean IS_RED_ALLIANCE = false;

    // ---------------- POSES ----------------
    // All mirrored from red via .mirror() (x = 144 - x, heading = π - heading)
    private final Pose startPose = new Pose(109.60700389105058, 134.94163424124514, Math.toRadians(90)).mirror();

    private final Pose firstMark             = new Pose(100, 87, Math.toRadians(-50)).mirror();
    private final Pose firstMarkTowardsGoal  = new Pose(117.5, 84.5, Math.toRadians(0)).mirror();
    private final Pose firstShoot            = new Pose(96, 80, Math.toRadians(0)).mirror();
    private final Pose postFirstShoot        = new Pose(85, 70, Math.toRadians(0)).mirror();
    private final Pose postFirstShoot1       = new Pose(85.37354085603113, 70.83268482490273, Math.toRadians(0)).mirror();
    private final Pose secondMark            = new Pose(94, 55, Math.toRadians(-50)).mirror();
    private final Pose secondMarkTowardsGoal = new Pose(120, 55, Math.toRadians(0)).mirror();
    private final Pose secondShoot           = new Pose(100, 92, Math.toRadians(0)).mirror();

    private final Pose collectRamp = new Pose(135.3, 61, Math.toRadians(26.8)).mirror();
    private final Pose preRamp     = new Pose(125, 54.5, Math.toRadians(10)).mirror();
    private final Pose postRamp    = new Pose(131.5, 54.5, Math.toRadians(2.5)).mirror();

    // ---------------- PATHS ----------------
    private PathChain path0, path1, path2, path4, path5, path6, path10, leave;

    @Override
    public void runOpMode() throws InterruptedException {

        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry();

        follower = Constants.createFollower(hardwareMap);
        follower.setMaxPower(1.0);
        follower.setStartingPose(startPose);

        Localization.init(follower);
        RobotConstants.chosenAlliance = "BLUE";
        RobotConstants.blueGoalPose = new Pose(144 - 141, 143, Math.toRadians(90));

        pedroLoc = new PedroLocalization(follower);

        shooter = new ShooterInterPLUT();
        shooter.init(hardwareMap, pedroLoc);
        shooter.setAlliance(IS_RED_ALLIANCE);
        shooter.setHood(0.9);

        turret = new Turret(hardwareMap);

        intake = new Intake(hardwareMap, telemetryM);
        servoClose();

        buildPaths();

        telemetry.addData("Status", "Ready -- waiting for start");
        telemetry.addData("Alliance", "BLUE -- shooting at blue goal");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        // ---------------- AUTO ----------------

        shooterOn();
        servoOpen();
        follow(path0);
        shooterSequence();
        RobotConstants.blueGoalPose = new Pose(144 - 141, 143, Math.toRadians(90));
        shooter.setRPM(2630);
        follow(path2);
        shooterSequence();

        follow(path4);
        waitMillis(800);
        follow(path6);
        shooterSequence();

        follow(path10);
        waitMillis(900);
        follow(path6);
        shooterSequence();

        follow(path1);
        shooterSequence();

        follow(path10);
        waitMillis(700);
        follow(path6);
        shooterSequence();

        follow(path10);
        waitMillis(700);
        follow(path6);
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

        path0 = follower.pathBuilder()
                .addPath(new BezierLine(
                        startPose,
                        postFirstShoot1
                ))
                .setHeadingInterpolation(
                        HeadingInterpolator.piecewise(
                                new HeadingInterpolator.PiecewiseNode(
                                        0, .15,
                                        HeadingInterpolator.linear(H90, H45)
                                ),
                                new HeadingInterpolator.PiecewiseNode(
                                        .15, 1.0,
                                        HeadingInterpolator.constant(H45)
                                )
                        )
                ).build();

        path1 = follower.pathBuilder()
                .addPath(new BezierCurve(
                        postFirstShoot,
                        firstMark,
                        firstMarkTowardsGoal
                ))
                .setHeadingInterpolation(
                        HeadingInterpolator.piecewise(
                                new HeadingInterpolator.PiecewiseNode(
                                        0, .15,
                                        HeadingInterpolator.linear(postFirstShoot.getHeading(), firstMark.getHeading())
                                ),
                                new HeadingInterpolator.PiecewiseNode(
                                        .15, 1.0,
                                        HeadingInterpolator.constant(firstMarkTowardsGoal.getHeading())
                                )
                        )
                ).addPath(new BezierLine(
                        firstMarkTowardsGoal,
                        postFirstShoot
                )).setHeadingInterpolation(
                        HeadingInterpolator.piecewise(
                                new HeadingInterpolator.PiecewiseNode(
                                        0, .7,
                                        HeadingInterpolator.tangent.reverse()
                                ),
                                new HeadingInterpolator.PiecewiseNode(
                                        .7, 1.0,
                                        HeadingInterpolator.constant(postFirstShoot.getHeading())
                                )
                        )
                )
                .build();

        path2 = follower.pathBuilder()
                .addPath(new BezierLine(
                        postFirstShoot,
                        secondMarkTowardsGoal
                ))
                .setHeadingInterpolation(
                        HeadingInterpolator.piecewise(
                                new HeadingInterpolator.PiecewiseNode(
                                        0, .7,
                                        HeadingInterpolator.linear(postFirstShoot.getHeading(), secondMarkTowardsGoal.getHeading())
                                ),
                                new HeadingInterpolator.PiecewiseNode(
                                        0.7, 1,
                                        HeadingInterpolator.constant(secondMarkTowardsGoal.getHeading())
                                )
                        ))
                .addPath(new BezierLine(
                        secondMarkTowardsGoal,
                        postFirstShoot
                )).setHeadingInterpolation(
                        HeadingInterpolator.piecewise(
                                new HeadingInterpolator.PiecewiseNode(
                                        0, .7,
                                        HeadingInterpolator.tangent.reverse()
                                ),
                                new HeadingInterpolator.PiecewiseNode(
                                        .7, 1.0,
                                        HeadingInterpolator.constant(firstShoot.getHeading())
                                )
                        )
                )
                .build();

        path4 = follower.pathBuilder()
                .addPath(new BezierLine(
                        postFirstShoot,
                        new Pose(collectRamp.getX(), collectRamp.getY() - 0.6, collectRamp.getHeading())
                ))
                .setHeadingInterpolation(
                        HeadingInterpolator.piecewise(
                                new HeadingInterpolator.PiecewiseNode(
                                        0, .6,
                                        HeadingInterpolator.tangent
                                ),
                                new HeadingInterpolator.PiecewiseNode(
                                        .6, 1.0,
                                        HeadingInterpolator.constant(collectRamp.getHeading()))
                        )
                )
                .build();

        path10 = follower.pathBuilder()
                .addPath(new BezierLine(
                        postFirstShoot,
                        new Pose(collectRamp.getX(), collectRamp.getY() - 0.6, collectRamp.getHeading())
                ))
                .setHeadingInterpolation(
                        HeadingInterpolator.piecewise(
                                new HeadingInterpolator.PiecewiseNode(
                                        0, .6,
                                        HeadingInterpolator.tangent
                                ),
                                new HeadingInterpolator.PiecewiseNode(
                                        .6, 1.0,
                                        HeadingInterpolator.constant(collectRamp.getHeading()))
                        )
                )
                .build();

        path5 = follower.pathBuilder()
                .addPath(new BezierLine(
                        collectRamp,
                        postRamp
                ))
                .setHeadingInterpolation(
                        HeadingInterpolator.piecewise(
                                new HeadingInterpolator.PiecewiseNode(
                                        0, .7,
                                        HeadingInterpolator.linear(collectRamp.getHeading(), postRamp.getHeading())
                                ),
                                new HeadingInterpolator.PiecewiseNode(
                                        .75, 1.0,
                                        HeadingInterpolator.constant(postRamp.getHeading()))
                        )
                )
                .build();

        path6 = follower.pathBuilder()
                .addPath(new BezierLine(
                        postRamp,
                        postFirstShoot
                ))
                .setHeadingInterpolation(
                        HeadingInterpolator.piecewise(
                                new HeadingInterpolator.PiecewiseNode(
                                        0, .7,
                                        HeadingInterpolator.tangent.reverse()
                                ),
                                new HeadingInterpolator.PiecewiseNode(
                                        .75, 1.0,
                                        HeadingInterpolator.constant(postFirstShoot.getHeading()))
                        )
                )
                .build();

        // leave goes +X on blue side (toward center) instead of -X
        leave = follower.pathBuilder()
                .addPath(new BezierLine(
                        postFirstShoot,
                        new Pose(postFirstShoot.getX() + 20, postFirstShoot.getY(), postFirstShoot.getHeading())
                ))
                .setConstantHeadingInterpolation(Math.toRadians(0))
                .build();
    }

    // ---------------------------------------------------
    // FOLLOW PATH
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
    // SHOOT CYCLE
    // ---------------------------------------------------

    private void shooterSequence() {
        servoOpen();
        waitMillis(200);
        intake.powerFullIntake(Intake.intakeSpeed);
        waitMillis(400);
        servoClose();
        intake.autoIntake();
    }

    // ---------------------------------------------------
    // SUBSYSTEM HELPERS
    // ---------------------------------------------------

    private void intakeOn() {
        intake.powerTransfer(1.0);
    }

    private void intakeOff() {
        intake.powerFullIntake(0.0);
    }

    private void shooterOn() {
        shooter.setRPM(2720);
        shooter.setHood(0.9);
    }

    private void collectorReverse() {
        intake.powerFullIntake(Intake.intakeSpeed);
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