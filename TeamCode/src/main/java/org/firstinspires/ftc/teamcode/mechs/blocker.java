package org.firstinspires.ftc.teamcode.mechs;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

public class blocker {

    private Servo blocker;

    public void init(HardwareMap hwMap) {
        blocker = hwMap.get(Servo.class, "blocker");

    }
    public void runBlocker(double blockerPos){
        blocker.setPosition(blockerPos);
    }

}
