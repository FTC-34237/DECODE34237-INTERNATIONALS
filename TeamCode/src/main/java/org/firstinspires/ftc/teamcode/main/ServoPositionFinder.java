package org.firstinspires.ftc.teamcode.main;


import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.teamcode.subsystems.Shooter;

@TeleOp(name="ServoPositionFinder")
public class ServoPositionFinder extends OpMode {

    private Servo hoodServo, gateServo;
    private double hoodposition = 0.02;
    private double gateposition = 0.02;
    private double increment = 0.02;

    private boolean prevUp, prevDown, prevRight, prevLeft;


    @Override
    public void init () {
        hoodServo = hardwareMap.get(Servo.class,"hood");
        gateServo = hardwareMap.get(Servo.class,"sr");
        gateServo.setDirection(Servo.Direction.FORWARD);
    }


    @Override
    public void loop() {

        if (gamepad1.dpad_up && !prevUp){
            hoodposition += increment;
            gateposition += increment;
        }
        if(gamepad1.dpad_down && !prevDown){
            hoodposition -= increment;
            gateposition -= increment;
        }

        hoodServo.setPosition(hoodposition);

        if(gamepad1.dpad_right && !prevRight){
            gateposition += increment;
        }
        if(gamepad1.dpad_left && !prevLeft){
            gateposition -= increment;
        }

        gateposition = Range.clip(gateposition, 0.0, 1.0);
        gateServo.setPosition(gateposition);

        telemetry.addData("Hood position is",hoodposition);
        telemetry.addData("Increment is",increment);
        telemetry.addData("Gate position is", gateposition);
        telemetry.addData("Gate angle is", gateposition*300);
        telemetry.update();

        prevLeft = gamepad1.dpad_left;
        prevRight = gamepad1.dpad_right;
        prevDown = gamepad1.dpad_down;
        prevUp = gamepad1.dpad_up;


    }
}
