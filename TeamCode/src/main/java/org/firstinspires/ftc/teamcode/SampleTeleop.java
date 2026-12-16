package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.mechs.drive;
import org.firstinspires.ftc.teamcode.mechs.intake;

@TeleOp
public class SampleTeleop extends OpMode {

    drive mecanum = new drive();
    double forward, strafe, rotate;

    intake intake = new intake();

    double intakePower, transferPower;


    @Override
    public void init() {
        mecanum.init(hardwareMap);
        intake.init(hardwareMap);
    }

    @Override
    public void loop() {
    forward = gamepad1.left_stick_y;
    strafe = gamepad1.left_stick_x;
    rotate = gamepad1.right_stick_x;
    if(gamepad1.right_bumper){
        intakePower= -1.0;
    }else if (gamepad1.right_trigger_pressed){
        intakePower = 1.0;
    }else{
        intakePower = 0;
    }

    if (gamepad1.left_bumper){
            transferPower= -1.0;
        } else if (gamepad1.left_trigger_pressed){
            transferPower = 1.0;
        }else{
        transferPower = 0;
    }


        mecanum.driveRobotRelative(forward,strafe,rotate);
    intake.runIntake(intakePower, transferPower);
    }
}
