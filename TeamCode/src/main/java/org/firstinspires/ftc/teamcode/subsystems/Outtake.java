package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Outtake {

    public DcMotorEx outtakeTop;
    public DcMotorEx outtakeBottom;

    public void init(HardwareMap hardwareMap) {

        outtakeTop = hardwareMap.get(DcMotorEx.class, "sb");
        outtakeBottom = hardwareMap.get(DcMotorEx.class, "st");

        outtakeTop.setDirection(DcMotorSimple.Direction.REVERSE);
        outtakeBottom.setDirection(DcMotorSimple.Direction.FORWARD);

        outtakeTop.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        outtakeBottom.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);

        outtakeTop.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        outtakeBottom.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // ✅ Your tuned PIDF values
        outtakeTop.setVelocityPIDFCoefficients(580, 0, 0, 2);
        outtakeBottom.setVelocityPIDFCoefficients(580, 0, 0, 2);

        outtakeTop.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        outtakeBottom.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    /* ================= SHOOTER CONTROL ================= */

    // USE THIS instead of RPM
    public void setBothRPM(double ticksPerSecond) {
        outtakeTop.setVelocity(ticksPerSecond);
        outtakeBottom.setVelocity(ticksPerSecond);
    }

    public void stop() {
        outtakeTop.setVelocity(0);
        outtakeBottom.setVelocity(0);
    }

    /* ================= TELEMETRY ================= */

    public double getTopVelocity() {
        return outtakeTop.getVelocity();
    }

    public double getBottomVelocity() {
        return outtakeBottom.getVelocity();
    }
}