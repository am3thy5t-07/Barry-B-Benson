package org.firstinspires.ftc.teamcode.mechs;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class ramp {

    private Servo rampServo;

    public void init(HardwareMap hwMap) {
        rampServo= hwMap.get(Servo.class, "flower_intake");

    }
    public void runRamp(double rampPos){
        rampServo.setPosition(rampPos);
    }

}