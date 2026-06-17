package org.firstinspires.ftc.teamcode.testModes;

import static org.firstinspires.ftc.teamcode.pedroPathing.Tuning.follower;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

import org.firstinspires.ftc.teamcode.globals.PedroLocalization;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.util.TelemetryGroup;
//import org.firstinspires.ftc.teamcode.subsystems.Drivetrain;

@Config
@TeleOp(name = "Flywheel Dashboard Tuninggg")
public class tuning extends OpMode {

    private DcMotorEx flywheelLeft;
    private PedroLocalization pedroLoc;
    //    private Drivetrain drivetrain;
    private DcMotorEx flywheelRight;
    private TelemetryManager telemetryM;
    private TelemetryGroup telemetryGroup;
    private Intake intake;
    // These will appear in FTC Dashboard -> Config
    public static double TARGET_VELOCITY = 1580;

    public static double P = 0.0;
    public static double I = 0.0;
    public static double D = 0.0;
    public static double F = 0.0;

    // Optional presets if you want to use them
    public static double HIGH_VELOCITY = 1580;
    public static double LOW_VELOCITY = 990;

    // Turn motors on/off from dashboard
    public static boolean RUN_FLYWHEEL = true;

    // If your right motor is mounted opposite, set this true
    public static boolean REVERSE_RIGHT_MOTOR = false;

    private PIDFCoefficients lastPidf = new PIDFCoefficients(0, 0, 0, 0);
    private boolean lastReverseState = false;

    @Override
    public void init() {

        telemetryM     = PanelsTelemetry.INSTANCE.getTelemetry();
        telemetryGroup = new TelemetryGroup(telemetry, telemetryM);

        pedroLoc = new PedroLocalization(follower);

//        drivetrain = new Drivetrain();
//        drivetrain.init(follower, pedroLoc, hardwareMap);
//        drivetrain.startTeleOpDrive();

        flywheelLeft = hardwareMap.get(DcMotorEx.class, "sb");
        flywheelRight = hardwareMap.get(DcMotorEx.class, "st");

        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        flywheelLeft.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        flywheelRight.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        flywheelLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        flywheelRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        flywheelLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheelRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        intake = new Intake(hardwareMap, telemetryM);

        flywheelLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        flywheelRight.setDirection(REVERSE_RIGHT_MOTOR
                ? DcMotorSimple.Direction.FORWARD
                : DcMotorSimple.Direction.REVERSE);

        applyPidf();

        lastReverseState = REVERSE_RIGHT_MOTOR;

        telemetry.addLine("Flywheel dashboard tuning initialized");
        telemetry.addLine("Open FTC Dashboard and tune values live");
        telemetry.update();
    }

    @Override
    public void loop() {
        // Driving
//        drivetrain.drive(
//                -gamepad1.left_stick_y,
//                -gamepad1.left_stick_x,
//                -gamepad1.right_stick_x
//        );
//        follower.update();

        // Allow changing reverse direction live from dashboard
        if (REVERSE_RIGHT_MOTOR != lastReverseState) {
            flywheelRight.setDirection(REVERSE_RIGHT_MOTOR
                    ? DcMotorSimple.Direction.FORWARD
                    : DcMotorSimple.Direction.REVERSE);
            lastReverseState = REVERSE_RIGHT_MOTOR;
        }

        // Re-apply PIDF only if changed
        if (pidfChanged()) {
            applyPidf();
        }
        if (gamepad2.rightBumperWasPressed()) {
            intake.powerIntake(1.0);
        }
        if (gamepad2.rightBumperWasReleased()) {
            intake.powerIntake(0.0);
        }
        if (gamepad2.leftBumperWasPressed()) {
            intake.powerTransfer(1.0);
        }
        if (gamepad2.leftBumperWasReleased()) {
            intake.powerTransfer(0.0);
        }
        if (gamepad2.y) {
            TARGET_VELOCITY = HIGH_VELOCITY;
        }


        // Optional gamepad shortcuts
        if (gamepad1.y) {
            TARGET_VELOCITY = HIGH_VELOCITY;
        }
        if (gamepad1.a) {
            TARGET_VELOCITY = LOW_VELOCITY;
        }
        if (gamepad1.x) {
            RUN_FLYWHEEL = true;
        }
        if (gamepad1.b) {
            RUN_FLYWHEEL = false;
        }

        if (RUN_FLYWHEEL) {
            flywheelLeft.setVelocity(TARGET_VELOCITY);
            flywheelRight.setVelocity(TARGET_VELOCITY);
        } else {
            flywheelLeft.setPower(0);
            flywheelRight.setPower(0);
        }

        double leftVel = flywheelLeft.getVelocity();
        double rightVel = flywheelRight.getVelocity();
        double avgVel = (leftVel + rightVel) / 2.0;
        double error = TARGET_VELOCITY - avgVel;

        telemetry.addData("Run Flywheel", RUN_FLYWHEEL);
        telemetry.addData("Target Velocity", "%.2f", TARGET_VELOCITY);
        telemetry.addData("Left Velocity", "%.2f", leftVel);
        telemetry.addData("Right Velocity", "%.2f", rightVel);
        telemetry.addData("Average Velocity", "%.2f", avgVel);
        telemetry.addData("Error", "%.2f", error);

        telemetry.addLine("----------------------------");

        telemetry.addData("P", "%.6f", P);
        telemetry.addData("I", "%.6f", I);
        telemetry.addData("D", "%.6f", D);
        telemetry.addData("F", "%.6f", F);

        telemetry.addLine("----------------------------");

        telemetry.addData("High Velocity Preset", "%.2f", HIGH_VELOCITY);
        telemetry.addData("Low Velocity Preset", "%.2f", LOW_VELOCITY);
        telemetry.addData("Reverse Right Motor", REVERSE_RIGHT_MOTOR);

        telemetry.update();
    }

    private void applyPidf() {
        PIDFCoefficients pidf = new PIDFCoefficients(P, I, D, F);
        flywheelLeft.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
        flywheelRight.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidf);
        lastPidf = pidf;
    }

    private boolean pidfChanged() {
        return lastPidf.p != P || lastPidf.i != I || lastPidf.d != D || lastPidf.f != F;
    }
}