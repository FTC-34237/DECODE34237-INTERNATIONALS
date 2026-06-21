package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.util.InterpLUT;
import org.firstinspires.ftc.teamcode.globals.PedroLocalization;

import static org.firstinspires.ftc.teamcode.globals.RobotConstants.*;

public class ShooterInterPLUT {

    private DcMotorEx shooterLeft;
    private DcMotorEx shooterRight;
    private Servo hoodServo;
    private double hoodPosition = 0.4;
    public static double hoodMinServoPosition = 0.1;
    public static double hoodMaxServoPosition = 1.0;
    private InterpLUT rpmLUT;
    private InterpLUT hoodLUT;
    private final double HOOD_STEP = 0.1;
    private long lastBuildTime = 0;
    private boolean shotDetected = false;

    private PedroLocalization localization;
    private double targetRPM = 0;
    private boolean autoShootMode = false;
    private boolean isRedAlliance = true;
    private boolean usingFarPIDF = false;
    private String pidfMode = "NORMAL";

    public void init(HardwareMap hwMap, PedroLocalization loc) {

        shooterLeft  = hwMap.get(DcMotorEx.class, SHOOTER_LEFT);
        shooterRight = hwMap.get(DcMotorEx.class, SHOOTER_RIGHT);
        hoodServo    = hwMap.get(Servo.class, HOOD_SERVO);
        hoodServo.setDirection(Servo.Direction.REVERSE);

        // Modes
        shooterLeft.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterRight.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Directions (IMPORTANT)
        shooterLeft.setDirection(DcMotor.Direction.REVERSE);
        shooterRight.setDirection(DcMotor.Direction.FORWARD);

        // Zero power
        shooterLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // PIDF (same for both)
        shooterLeft.setVelocityPIDFCoefficients(400, 0, 0, 22);
        shooterRight.setVelocityPIDFCoefficients(400, 0, 0, 22);
//        shooterLeft.setVelocityPIDFCoefficients(85, 0, 0, 16.4);
//        shooterRight.setVelocityPIDFCoefficients(300, 0.5, 0, 14.5);

        localization = loc;
        buildLUTs();
    }

    public void buildLUTs() {
        if (System.currentTimeMillis() - lastBuildTime < 700) return;

        rpmLUT  = new InterpLUT();
        hoodLUT = new InterpLUT();

        addPoint(DIST_0, RPM_0, HOOD_0);
        addPoint(DIST_1, RPM_1, HOOD_1);
        addPoint(DIST_2, RPM_2, HOOD_2);
        addPoint(DIST_3, RPM_3, HOOD_3);
        addPoint(DIST_4, RPM_4, HOOD_4);
        addPoint(DIST_5, RPM_5, HOOD_5);
        addPoint(DIST_6, RPM_6, HOOD_6);
        addPoint(DIST_7, RPM_7, HOOD_7);
        addPoint(DIST_8, RPM_8, HOOD_8);
        addPoint(DIST_9, RPM_9, HOOD_9);
//        addPoint(DIST_10, RPM_10, HOOD_10);
//        addPoint(DIST_11, RPM_11, HOOD_11);
//        addPoint(DIST_12, RPM_12, HOOD_12);

        rpmLUT.createLUT();
        hoodLUT.createLUT();

        lastBuildTime = System.currentTimeMillis();
    }

    private void addPoint(double dist, double rpm, double hood) {
        rpmLUT.add(dist, rpm);
        hoodLUT.add(dist, hood);
    }

    public void update() {

        if (isAtSpeed()) {
            shotDetected = true;
        }
        buildLUTs();

        double distance = localization.getDistanceToGoal(isRedAlliance);
        if (autoShootMode) {
            targetRPM = rpmLUT.get(distance);
            hoodServo.setPosition(hoodLUT.get(distance));
        }

        double velocity = rpmToTicksPerSec(targetRPM);
        shooterLeft.setVelocity(velocity);
        shooterRight.setVelocity(velocity);
    }

    public void incrementHood() {
        hoodPosition += HOOD_STEP; clampAndSet();
    }

    public void decrementHood() {
        hoodPosition -= HOOD_STEP;
        clampAndSet(); }

    private void clampAndSet() {
//        hoodPosition = Math.max(HOOD_MIN, Math.min(HOOD_MAX, hoodPosition));
        hoodServo.setPosition(hoodPosition); }

    public void setRPM(double rpm) {
        targetRPM = rpm;
        autoShootMode = false;
    }

    public void setHood(double position) {
        hoodServo.setPosition(position);
    }

    public void stop() {
        targetRPM = 0;
        shooterLeft.setPower(0);
        shooterRight.setPower(0);
        autoShootMode = false;
    }

    public void setAutoShootMode(boolean enabled) {
        autoShootMode = enabled;
    }

    public void setAlliance(boolean isRed) {
        isRedAlliance = isRed;
    }


    public double getCurrentRPM() {
        double leftRPM  = ticksPerSecToRPM(shooterLeft.getVelocity());
        double rightRPM = ticksPerSecToRPM(shooterRight.getVelocity());
        return (leftRPM + rightRPM) / 2.0;
    }

    private void setPIDF(double p, double i, double d, double f) {
        shooterLeft.setVelocityPIDFCoefficients(p, i, d, f);
        shooterRight.setVelocityPIDFCoefficients(p, i, d, f);
    }

    public double getTargetRPM() {
        return targetRPM;
    }

    public boolean isAtSpeed() {
        return targetRPM > 0 && Math.abs(getCurrentRPM() - targetRPM) < 420;
    }
    public double getHPosition() { return hoodPosition; }
    public boolean hasShot() {
        return shotDetected;
    }


    public double getDistance() {
        if (localization != null) {
            return localization.getDistanceToGoal(isRedAlliance);
        }
        return 0; // fallback if localization is not initialized
    }
}