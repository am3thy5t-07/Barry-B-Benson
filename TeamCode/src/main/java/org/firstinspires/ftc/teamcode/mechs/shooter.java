package org.firstinspires.ftc.teamcode.mechs;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;


public class shooter {
    private DcMotorEx shooter;
    public void init(HardwareMap hwMap){
        shooter = hwMap.get(DcMotorEx.class, "shooter");

        shooter.setDirection(DcMotorEx.Direction.FORWARD);

        shooter.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
    }

    public void runShooter(double shooterVelocity){

        PIDFCoefficients pidfCoefficients = new PIDFCoefficients(100,0,0,14.5);
        shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, pidfCoefficients);
        shooter.setVelocity(shooterVelocity);

    }
}
