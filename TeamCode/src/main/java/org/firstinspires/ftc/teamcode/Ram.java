package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.mechs.blocker;
import org.firstinspires.ftc.teamcode.mechs.drive;
import org.firstinspires.ftc.teamcode.mechs.intake;
import org.firstinspires.ftc.teamcode.mechs.ramp;
import org.firstinspires.ftc.teamcode.mechs.shooter;

@Autonomous
public class Ram extends OpMode {

    drive mecanum = new drive();
    double forward, strafe, rotate;



    @Override
    public void init() {

        mecanum.init(hardwareMap);

    }

    @Override
    public void loop() {
        rotate = 0;
        strafe = 0;
        forward= -.1;

        mecanum.driveRobotRelative(forward,strafe,rotate);

    }
}
