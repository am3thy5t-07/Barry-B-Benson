package org.firstinspires.ftc.teamcode.mechs;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class drive {
    private DcMotorEx frontLeft, backLeft, frontRight, backRight;
    public void init(HardwareMap hwMap){
        frontLeft = hwMap.get(DcMotorEx.class, "front_left" );
        backLeft = hwMap.get(DcMotorEx.class, "back_left" );
        frontRight = hwMap.get(DcMotorEx.class, "front_right" );
        backRight = hwMap.get(DcMotorEx.class, "back_right" );

        frontLeft.setDirection(DcMotorEx.Direction.REVERSE);
        backLeft.setDirection(DcMotorEx.Direction.REVERSE);

        frontLeft.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        backLeft.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        frontRight.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        backRight.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

            }

    public void driveRobotRelative(double forward,double strafe, double rotate){
        double frontLeftPower = forward + strafe + rotate;
        double backLeftPower = forward - strafe + rotate;
        double frontRightPower = forward - strafe - rotate;
        double backRightPower = forward + strafe - rotate;

        double maxPower = 1.0;
        double maxSpeed = .75;
        
        maxPower = Math.max(maxPower, Math.abs(frontLeftPower));
        maxPower = Math.max(maxPower, Math.abs(backLeftPower));
        maxPower = Math.max(maxPower, Math.abs(frontRightPower));
        maxPower = Math.max(maxPower, Math.abs(backRightPower));

        frontLeft.setPower(maxSpeed *(frontLeftPower/maxPower));
        backLeft.setPower(maxSpeed *(backLeftPower/maxPower));
        frontRight.setPower(maxSpeed *(frontRightPower/maxPower));
        backRight.setPower(maxSpeed *(backRightPower/maxPower));


    }
}
