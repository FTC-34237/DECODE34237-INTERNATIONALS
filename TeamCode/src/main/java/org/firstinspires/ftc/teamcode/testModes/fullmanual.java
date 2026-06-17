package org.firstinspires.ftc.teamcode.testModes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "fullmanual", group = "Debug")
public class fullmanual extends LinearOpMode {

    DcMotor motor;
    DcMotor motor1;

    Servo servoRight;
    Servo servoLeft;

    double motorPower = 1.0;
    double servoPos = 0.5;

    @Override
    public void runOpMode() {

        motor = hardwareMap.get(DcMotor.class, "inr");
        motor1 = hardwareMap.get(DcMotor.class, "inl");

        servoRight = hardwareMap.get(Servo.class, "trb");
        servoLeft = hardwareMap.get(Servo.class, "tlb");

        // Change these if the turret servos fight each other
        servoRight.setDirection(Servo.Direction.FORWARD);
        servoLeft.setDirection(Servo.Direction.FORWARD);

        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        motor1.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor1.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor1.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        servoRight.setPosition(servoPos);
        servoLeft.setPosition(servoPos);

        waitForStart();

        while (opModeIsActive()) {

            if (gamepad1.a) {
                motor.setPower(motorPower);
                motor1.setPower(-motorPower);
            } else if (gamepad1.b) {
                motor.setPower(-motorPower);
                motor1.setPower(motorPower);
            } else {
                motor.setPower(0);
                motor1.setPower(0);
            }

            if (gamepad1.x) {
                servoPos -= 0.005;
                sleep(40);
            }

            if (gamepad1.y) {
                servoPos += 0.005;
                sleep(40);
            }

            if (gamepad1.dpad_left) {
                servoPos = 0.0;
            }

            if (gamepad1.dpad_up) {
                servoPos = 0.5;
            }

            if (gamepad1.dpad_right) {
                servoPos = 1.0;
            }

            servoPos = Math.max(0.0, Math.min(1.0, servoPos));

            servoRight.setPosition(servoPos);
            servoLeft.setPosition(servoPos);

            if (gamepad1.left_bumper) {
                motor.setDirection(DcMotor.Direction.FORWARD);
            }

            if (gamepad1.right_bumper) {
                motor.setDirection(DcMotor.Direction.REVERSE);
            }

            telemetry.addData("Motor Right Power", motor.getPower());
            telemetry.addData("Motor Left Power", motor1.getPower());
            telemetry.addData("Motor Right Encoder", motor.getCurrentPosition());
            telemetry.addData("Motor Left Encoder", motor1.getCurrentPosition());
            telemetry.addData("Motor Direction", motor.getDirection());
            telemetry.addData("Turret Servo Position", servoPos);
            telemetry.update();
        }
    }
}