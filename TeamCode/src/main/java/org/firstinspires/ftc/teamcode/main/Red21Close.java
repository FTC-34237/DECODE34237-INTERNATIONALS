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

/*
 FULL LINEAR OPMODE VERSION -- RED, using ShooterInterPLUT (distance -> RPM/hood
 lookup table) for flywheel/hood, plus Turret for independent goal-tracking
 heading.

 Poses/paths below are ported straight from the real "Red 21 Path Auto Close"
 CommandOpMode (path0/path1/path2/path4/path5/path6/path10/leave + the
 shoot-cycle sequence), just re-expressed as blocking calls instead of
 Command objects, and kept on ShooterInterPLUT/Turret like the rest of this
 file instead of the physics-based Shooter that version used.
*/

@Autonomous(name = "Red21Close1")
public class Red21Close extends LinearOpMode {

    private Follower follower;
    private PedroLocalization pedroLoc;
    private ShooterInterPLUT shooter;
    private Turret turret;
    private Intake intake;
    private TelemetryManager telemetryM;

    // ---------------- HEADINGS ----------------
    private static final double H0 = Math.toRadians(0);
    private static final double H30 = Math.toRadians(30);
    private static final double H60 = Math.toRadians(-50);
    private static final double H45 = Math.toRadians(45);
    private static final double H90 = Math.toRadians(90);
    private static final double H_NEG20 = Math.toRadians(-20);
    private static final boolean IS_RED_ALLIANCE = true;

    // ---------------- POSES ----------------
    // Ported as-is from the CommandOpMode version.
    private final Pose startPose = new Pose(109.60700389105058, 134.94163424124514, H90);

    private final Pose firstMark = new Pose(104, 87, H60);
    private final Pose firstMarkTowardsGoal = new Pose(117.5, 84.5, H0);
    private final Pose firstShoot = new Pose(96, 80, H0);
    private final Pose postFirstShoot = new Pose(82, 70, H0);
    private final Pose secondMark = new Pose(94, 55, H60);
    private final Pose secondMarkTowardsGoal = new Pose(120, 55, H0);
    private final Pose secondShoot = new Pose(100, 92, H0);

    private final Pose collectRamp = new Pose(138.7, 60.3, Math.toRadians(24.5));
    private final Pose preRamp = new Pose(125, 54.5, Math.toRadians(10));
    private final Pose postRamp = new Pose(131.5, 54.5, Math.toRadians(2.5));

    // ---------------- PATHS ----------------
    private PathChain path0, path1, path2, path4, path5, path6, path10, leave;

    @Override
    public void runOpMode() throws InterruptedException {

        telemetryM = PanelsTelemetry.INSTANCE.getTelemetry(); // only needed to satisfy Intake's constructor

        follower = Constants.createFollower(hardwareMap);
        follower.setMaxPower(1.0);
        follower.setStartingPose(startPose);

        // Static Localization wraps the same Follower -- Turret.periodic()
        // reads pose off this, not off pedroLoc.
        Localization.init(follower);
        RobotConstants.chosenAlliance = "RED";
        // Same goal-pose override used by the real auto -- affects Turret's
        // aim target. ShooterInterPLUT's distance calc uses RED_GOAL_X/Y from
        // RobotConstants instead, which weren't overridden, so this only
        // changes where the turret points, not the RPM/hood lookup.
        RobotConstants.redGoalPose = new Pose(141, 140, Math.toRadians(90));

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
        telemetry.addData("Alliance", "RED -- shooting at red goal");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        // ---------------- AUTO ----------------

        shooterOn();
        servoOpen();
        follow(path0);
        shooterSequence();
        RobotConstants.redGoalPose = new Pose(141, 136, Math.toRadians(90));
        follow(path2);
        intakeOff();
        servoOpen();
        shooterSequence();

        follow(path4);
        waitMillis(800);
        intakeOff();
        servoOpen();
        follow(path6);
        shooterSequence();

        follow(path10);
        waitMillis(900);
        intakeOff();
        servoOpen();
        follow(path6);
        shooterSequence();

        // "parallel": open the stopper before the blocking follow() call so
        // it's already open for the whole time path1 is being driven.
        follow(path1);
        intakeOff();
        servoOpen();
        shooterSequence();

        follow(path10);
        waitMillis(700);
        intakeOff();
        servoOpen();
        follow(path6);
        shooterSequence();

        follow(path10);
        waitMillis(700);
        intakeOff();
        servoOpen();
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
                        postFirstShoot
                ))
                .setHeadingInterpolation(
                        HeadingInterpolator.piecewise(
                                new HeadingInterpolator.PiecewiseNode(
                                        0,
                                        .15,
                                        HeadingInterpolator.linear(H90, H45)
                                ),
                                new HeadingInterpolator.PiecewiseNode(
                                        .15,
                                        1.0,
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
                                        0,
                                        .15,
                                        HeadingInterpolator.linear(postFirstShoot.getHeading(), firstMark.getHeading())
                                ),
                                new HeadingInterpolator.PiecewiseNode(
                                        .15,
                                        1.0,
                                        HeadingInterpolator.constant(firstMarkTowardsGoal.getHeading())
                                )
                        )
                ).addPath(new BezierLine(
                                firstMarkTowardsGoal,
                                postFirstShoot
                        )
                ).setHeadingInterpolation(
                        HeadingInterpolator.piecewise(
                                new HeadingInterpolator.PiecewiseNode(
                                        0,
                                        .7,
                                        HeadingInterpolator.tangent.reverse()
                                ),
                                new HeadingInterpolator.PiecewiseNode(
                                        .7,
                                        1.0,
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
                                        0,
                                        .7,
                                        HeadingInterpolator.linear(postFirstShoot.getHeading(), secondMarkTowardsGoal.getHeading())
                                ),
                                new HeadingInterpolator.PiecewiseNode(
                                        0.7,
                                        1,
                                        HeadingInterpolator.constant(secondMarkTowardsGoal.getHeading())
                                )
                        ))
                .addPath(new BezierLine(
                                secondMarkTowardsGoal,
                                postFirstShoot
                        )
                ).setHeadingInterpolation(
                        HeadingInterpolator.piecewise(
                                new HeadingInterpolator.PiecewiseNode(
                                        0,
                                        .7,
                                        HeadingInterpolator.tangent.reverse()
                                ),
                                new HeadingInterpolator.PiecewiseNode(
                                        .7,
                                        1.0,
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
                                        0,
                                        .6,
                                        HeadingInterpolator.tangent
                                ),
                                new HeadingInterpolator.PiecewiseNode(
                                        .6,
                                        1.0,
                                        HeadingInterpolator.constant(collectRamp.getHeading()))
                        )
                )
                .build();

        path10 = follower.pathBuilder()
                .addPath(new BezierLine(
                        postFirstShoot,
                        new Pose(collectRamp.getX(), collectRamp.getY() - 1.2, collectRamp.getHeading())
                ))
                .setHeadingInterpolation(
                        HeadingInterpolator.piecewise(
                                new HeadingInterpolator.PiecewiseNode(
                                        0,
                                        .6,
                                        HeadingInterpolator.tangent
                                ),
                                new HeadingInterpolator.PiecewiseNode(
                                        .6,
                                        1.0,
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
                                        0,
                                        .7,
                                        HeadingInterpolator.linear(collectRamp.getHeading(), postRamp.getHeading())
                                ),
                                new HeadingInterpolator.PiecewiseNode(
                                        .75,
                                        1.0,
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
                                        0,
                                        .7,
                                        HeadingInterpolator.tangent.reverse()
                                ),
                                new HeadingInterpolator.PiecewiseNode(
                                        .75,
                                        1.0,
                                        HeadingInterpolator.constant(postFirstShoot.getHeading()))
                        )
                )
                .build();

        leave = follower.pathBuilder()
                .addPath(new BezierLine(
                        postFirstShoot,
                        new Pose(postFirstShoot.getX() - 20, postFirstShoot.getY(), postFirstShoot.getHeading())
                ))
                .setConstantHeadingInterpolation(Math.toRadians(180))
                .build();
    }

    // ---------------------------------------------------
    // FOLLOW PATH
    // ---------------------------------------------------

    private void follow(PathChain path) {

        follower.followPath(path);

        while (opModeIsActive() && follower.isBusy()) {
            Localization.update(); // also calls follower.update() internally
            shooter.update();
            turret.setPosition(0.47);

            telemetry.addData("X", follower.getPose().getX());
            telemetry.addData("Y", follower.getPose().getY());
            telemetry.addData("Heading",
                    Math.toDegrees(follower.getPose().getHeading()));
            telemetry.update();
        }
    }

    // ---------------------------------------------------
    // SHOOT CYCLE
    // ---------------------------------------------------

    /**
     * Mirrors the CommandOpMode's "shooterSequence": open the stopper, run
     * the intake/transfer at full power to feed balls through, give it time
     * to fire, close the stopper, then run one autoIntake() check (the
     * sensor-driven step that flags when balls have seated).
     */
    private void shooterSequence() {
        servoOpen();
        waitMillis(200);
        intake.powerFullIntake(Intake.intakeSpeed);
        waitMillis(400);
        servoClose();
        intake.autoIntake();
    }

    // ---------------------------------------------------
    // SUBSYSTEM PLACEHOLDERS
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

        while (opModeIsActive() &&
                System.currentTimeMillis() - startTime < ms) {

            Localization.update();   // keep robot + turret aim updating
            shooter.update();
            turret.periodic();
            telemetry.update();
            idle();
        }
    }
}