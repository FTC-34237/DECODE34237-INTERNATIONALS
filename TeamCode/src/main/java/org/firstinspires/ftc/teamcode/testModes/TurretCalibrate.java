package org.firstinspires.ftc.teamcode.testModes;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

@Config
@TeleOp(name = "TURRET CALIBRATE", group = "tuner")
public class TurretCalibrate extends LinearOpMode {

    public static String LEFT_SERVO_NAME = "tlb";
    public static String RIGHT_SERVO_NAME = "trb";

    public static boolean RIGHT_REVERSED = false;

    public static double STEP = 0.0015;

    @Override
    public void runOpMode() {

        Servo left = hardwareMap.get(Servo.class, LEFT_SERVO_NAME);
        Servo right = hardwareMap.get(Servo.class, RIGHT_SERVO_NAME);

        left.setDirection(Servo.Direction.FORWARD);
        right.setDirection(
                RIGHT_REVERSED
                        ? Servo.Direction.REVERSE
                        : Servo.Direction.FORWARD
        );

        double servoPos = 0.5;

        telemetry.addLine("Set servos to 0.5");
        telemetry.addLine("Mesh turret facing forward");
        telemetry.addLine("");
        telemetry.addLine("Move turret with bumpers");
        telemetry.addLine("Record servo position at -90 deg");
        telemetry.addLine("Record servo position at +90 deg");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            if (gamepad1.right_bumper) {
                servoPos += STEP;
            }

            if (gamepad1.left_bumper) {
                servoPos -= STEP;
            }

            servoPos = Math.max(0.0, Math.min(1.0, servoPos));

            left.setPosition(servoPos);
            right.setPosition(servoPos);

            telemetry.addData("Servo Position", "%.4f", servoPos);

            telemetry.addLine("");
            telemetry.addLine("1) Start at 0.5");
            telemetry.addLine("2) Mesh turret perfectly forward");
            telemetry.addLine("3) Move to estimated -90 deg");
            telemetry.addLine("4) Record Servo Position -> CAL_SERVO_A");
            telemetry.addLine("5) Move to estimated +90 deg");
            telemetry.addLine("6) Record Servo Position -> CAL_SERVO_B");

            telemetry.update();

            sleep(20);
        }
    }
}