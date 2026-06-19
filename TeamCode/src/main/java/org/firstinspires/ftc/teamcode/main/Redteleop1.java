package org.firstinspires.ftc.teamcode.main;

import static org.firstinspires.ftc.teamcode.globals.Localization.getDistance;
import static org.firstinspires.ftc.teamcode.globals.Localization.getPose;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.blueGoalPose;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.chosenAlliance;
import static org.firstinspires.ftc.teamcode.globals.RobotConstants.redGoalPose;
import static org.firstinspires.ftc.teamcode.pedroPathing.Constants.createFollower;

import com.bylazar.configurables.annotations.Configurable;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.globals.Localization;
import org.firstinspires.ftc.teamcode.globals.PedroLocalization;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.ShooterInterPLUT;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.util.TelemetryGroup;

import java.util.List;

@Configurable
@TeleOp(name = "RED TELEOP TEST", group = "TeleOp")
public class Redteleop1 extends OpMode {

    private TelemetryManager telemetryM;
    private TelemetryGroup telemetryGroup;

    private Turret turret;
    private ShooterInterPLUT shooter;
    private Intake intake;

    private Follower follower;
    private PedroLocalization pedroLocalization;

    private final Pose startPose    = new Pose(130, 80.668, Math.toRadians(0));
    public Pose goalPose;

    public static boolean autoShooter = false;

    public static final Pose resetPosNear = new Pose(130.294, 80.668, Math.toRadians(0));
    public static final Pose resetPosFar  = new Pose(10.74, 10.1, Math.toRadians(180));

    public double intakePower   = 0.0;
    public double transferPower = 0.0;
    private final ElapsedTime stopperTimer = new ElapsedTime();
    private boolean waitingForIntake = false;
    // ── Shooter tuning state ──────────────────────────────────────
    private double  manualHoodPos  = 0.55;
    private double  manualRPM      = 0;
    private boolean lastDpadRight  = false;
    private boolean lastDpadLeft   = false;
    private boolean lastDpadUp     = false;
    private boolean lastDpadDown   = false;

    private List<LynxModule> allHubs;

    @Override
    public void init() {
        telemetryM     = PanelsTelemetry.INSTANCE.getTelemetry();
        telemetryGroup = new TelemetryGroup(telemetry, telemetryM);

        allHubs = hardwareMap.getAll(LynxModule.class);

        turret = new Turret(hardwareMap);
        intake = new Intake(hardwareMap, telemetryM);

        follower = createFollower(hardwareMap);
        follower.setStartingPose(startPose);
        Localization.init(follower);

        pedroLocalization = new PedroLocalization(follower);

        shooter = new ShooterInterPLUT();
        shooter.init(hardwareMap, pedroLocalization);
        shooter.setAlliance(true); // RED
        shooter.setHood(manualHoodPos);

        chosenAlliance = "RED";
        goalPose = chosenAlliance.equals("RED") ? redGoalPose : blueGoalPose;

        autoShooter = false;

        telemetryGroup.addData("Status", "Initialized");
        telemetryGroup.update();
    }

    @Override
    public void start() {
        follower.startTeleOpDrive(true);

        for (LynxModule module : allHubs) {
            module.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }
    }

    @Override
    public void loop() {
        for (LynxModule module : allHubs) {
            module.clearBulkCache();
        }

        Localization.update();
        Pose robotPose = getPose();

        follower.setTeleOpDrive(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                true
        );

        // ── Intake controls ───────────────────────────────────────
        if (gamepad1.right_bumper) {
            intake.powerIntake(1.0);

            if (!intake.firstIn) {
                intake.powerTransfer(1.0);
            } else if (intake.firstIn) {
                intake.powerTransfer(0.0);
            }

            intake.autoIntake();
        }

        if (gamepad1.rightBumperWasReleased()) {
            intake.powerIntake(0.0);
            intake.powerTransfer(0.0);

            intake.firstIn = false;
            intake.all3    = false;
        }

        if (intake.all3) {
            gamepad1.rumble(200);
        }

        if (gamepad1.backWasPressed()) {
            intake.openStopper(true);
        }

        if (gamepad1.left_bumper) {

            if (!waitingForIntake) {
                intake.openStopper(true);
                stopperTimer.reset();
                waitingForIntake = true;
            }

            if (stopperTimer.milliseconds() >= 60) {
                intake.powerFullIntake(intake.intakeSpeed);
            }

        } else {
            waitingForIntake = false;
        }

        if (gamepad1.leftBumperWasReleased()) {
            waitingForIntake = false;
            intake.openStopper(false);
            intake.powerFullIntake(0.0);
        }

        // ── Shooter controls ──────────────────────────────────────

        // Toggle auto shoot mode
        if (gamepad1.rightStickButtonWasReleased()) {
            autoShooter = !autoShooter;
            shooter.setAutoShootMode(autoShooter);
            if (!autoShooter) shooter.stop();
        }

        // Hood fine-tune with edge detection (dpad left/right)
        boolean dpadRight = gamepad1.dpad_right;
        boolean dpadLeft  = gamepad1.dpad_left;

        if (dpadRight && !lastDpadRight) {
            manualHoodPos = Math.min(1.0, manualHoodPos + 0.025);
            shooter.setHood(manualHoodPos);
        }
        if (dpadLeft && !lastDpadLeft) {
            manualHoodPos = Math.max(0.0, manualHoodPos - 0.025);
            shooter.setHood(manualHoodPos);
        }
        lastDpadRight = dpadRight;
        lastDpadLeft  = dpadLeft;

        // Keep hood locked to manual value when not in auto mode
        if (!autoShooter) shooter.setHood(manualHoodPos);

        // RPM adjust with edge detection (dpad up/down)
        boolean dpadUp   = gamepad1.dpad_up;
        boolean dpadDown = gamepad1.dpad_down;

        if (dpadUp && !lastDpadUp) {
            manualRPM = Math.min(5000, manualRPM + 20);
            shooter.setRPM(manualRPM);
        }
        if (dpadDown && !lastDpadDown) {
            manualRPM = Math.max(0, manualRPM - 20);
            shooter.setRPM(manualRPM);
        }
        lastDpadUp   = dpadUp;
        lastDpadDown = dpadDown;

        // ── Pose reset ────────────────────────────────────────────
        double shotDistanceMeters = robotPose.distanceFrom(goalPose) * 0.0254;

        if (shotDistanceMeters < 2.6) {
            intake.intakeSpeed = 1.0;
            if (gamepad1.right_trigger > 0.1) {
                follower.setPose(resetPosNear);
            }
        } else {
            intake.intakeSpeed = 1.0;
            if (gamepad1.right_trigger > 0.1) {
                follower.setPose(resetPosFar);
            }
        }

        // ── Shooter update ────────────────────────────────────────
        shooter.update();

        // ── Other subsystems ──────────────────────────────────────
        intake.periodic();
        turret.periodic();

        double targetHeading = turret.calculateTargetHeading(robotPose, goalPose);

        // ── Telemetry ─────────────────────────────────────────────
        telemetryGroup.addData("Robot Pose",       robotPose);
        telemetryGroup.addData("Shot Distance M",  getDistance());
        telemetryGroup.addData("Auto Shooter",     autoShooter);
        telemetryGroup.addData("Current Pose",     follower.getPose());

        telemetryGroup.addData("--- SHOOTER ---",  "");
        telemetryGroup.addData("Target RPM",       shooter.getTargetRPM());
        telemetryGroup.addData("Actual RPM",       shooter.getCurrentRPM());
        telemetryGroup.addData("Hood Pos",         manualHoodPos);
        telemetryGroup.addData("At Speed?",        shooter.isAtSpeed() ? "READY ✓" : "recovering...");
        telemetryGroup.addData("Distance (in)",    shooter.getDistance());

        telemetryGroup.addData("Turret Target Heading", targetHeading);
        telemetryGroup.addData("Current Servo Position", turret.getServoPosition());

        telemetryGroup.addData("Transfer Amps",    intake.transfer.getCurrent(CurrentUnit.AMPS));
        telemetryGroup.addData("Intake Amps",      intake.intake.getCurrent(CurrentUnit.AMPS));

        telemetryGroup.addData("S1", intake.isBallDetected01());
        telemetryGroup.addData("S2", intake.isBallDetected02());

        telemetryGroup.update();
    }

    @Override
    public void stop() {
        autoShooter = false;
        shooter.stop();
    }
}