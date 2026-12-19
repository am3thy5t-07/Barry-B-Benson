package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.mechs.blocker;
import org.firstinspires.ftc.teamcode.mechs.drive;
import org.firstinspires.ftc.teamcode.mechs.intake;
import org.firstinspires.ftc.teamcode.mechs.ramp;
import org.firstinspires.ftc.teamcode.mechs.shooter;

@TeleOp
public class duoTeleop extends OpMode {

    drive mecanum = new drive();
    double forward, strafe, rotate;

    intake intake = new intake();

    blocker blocker = new blocker();
    double intakePower, transferPower, shooterSpeed, driveFactor;
    ramp ramp = new ramp();

    shooter shooter = new shooter();


    @Override
    public void init() {

        mecanum.init(hardwareMap);
        intake.init(hardwareMap);
        blocker.init(hardwareMap);
        ramp.init(hardwareMap);
        shooter.init(hardwareMap);

    }

    @Override
    public void loop() {
    rotate = driveFactor* Math.pow(-(gamepad1.left_stick_y),3);
    strafe = driveFactor* Math.pow((gamepad1.left_stick_x),3);
    forward = driveFactor * Math.pow(-(gamepad1.right_stick_x),3);

    if (gamepad1.left_trigger_pressed){
            driveFactor = .25;
    }else{
           driveFactor=.75;
    }

    if(gamepad2.right_bumper){
        intakePower= -1.0;
    }else if (gamepad2.right_trigger_pressed){
        intakePower = 1.0;
    }else{
        intakePower = 0;
    }

    if (gamepad2.left_bumper){
            transferPower= -1.0;
        }else if (gamepad2.left_trigger_pressed){
            transferPower = 1.0;
        }else{
        transferPower = 0;
    }

    if (gamepad2.a){
        blocker.runBlocker(-1.0);
        }else{
        blocker.runBlocker(1.0);
        }
    if (gamepad2.b){
            ramp.runRamp(1.0);
        }else{
            ramp.runRamp(-.5);
        }

        if (gamepad2.x){
            shooterSpeed = 1390;
        }if (gamepad2.y){
            shooterSpeed = 0;
        }
        if (gamepad2.dpad_up){
            shooterSpeed = shooterSpeed + 5;
        }else if (gamepad2.dpad_down){
            shooterSpeed = shooterSpeed - 5;
        }




        mecanum.driveRobotRelative(forward,strafe,rotate);
    intake.runIntake(intakePower, transferPower);
    shooter.runShooter(shooterSpeed);

    }
}
