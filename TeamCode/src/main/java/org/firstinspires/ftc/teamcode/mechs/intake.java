package org.firstinspires.ftc.teamcode.mechs;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;


public class intake {
    private DcMotorEx intake, transfer;
    public void init(HardwareMap hwMap){
        intake = hwMap.get(DcMotorEx.class, "intake");
        transfer = hwMap.get(DcMotorEx.class, "transfer");

        transfer.setDirection(DcMotorEx.Direction.REVERSE);
        intake.setDirection(DcMotorEx.Direction.FORWARD);

        intake.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
        transfer.setMode(DcMotorEx.RunMode.RUN_WITHOUT_ENCODER);
    }

    public void runIntake(double intakePower, double transferPower){

        intake.setPower(intakePower);
        transfer.setPower(transferPower);


    }
    }
