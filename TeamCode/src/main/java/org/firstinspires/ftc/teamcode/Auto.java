
package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import com.qualcomm.robotcore.util.ElapsedTime;

@Autonomous(name = "Auto", group = "Competition")
public class Auto extends LinearOpMode {

    private DcMotorEx shooter;
    private DcMotorEx intake;
    private DcMotorEx transfer;
    private Servo blocker;

    private static final double SHOOTER_VELOCITY = 1375;
    private static final double SHOOTER_TOLERANCE = 40;

    private static final double INTAKE_POWER = 0.85;
    private static final double TRANSFER_POWER = 0.75;

    private static final long SHOOTING_TIME_MS = 5000;

    @Override
    public void runOpMode() {

        // Hardware mapping
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        intake = hardwareMap.get(DcMotorEx.class, "intake");
        transfer = hardwareMap.get(DcMotorEx.class, "transfer");
        blocker = hardwareMap.get(Servo.class, "blocker");

        // Motor setup
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transfer.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);

        // Shooter PIDF configuration
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        shooter.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(90, 0, 0, 14.5)
        );

        shooter.setPower(0);
        intake.setPower(0);
        transfer.setPower(0);

        // Starting pose
        Pose2d startPose = new Pose2d(0, 0, 0);

        // Initialize Road Runner and OctoQuad
        MecanumDrive drive = new MecanumDrive(hardwareMap, startPose);

        telemetry.addLine("AUTO READY");
        telemetry.addData("Shooter target", SHOOTER_VELOCITY);
        telemetry.addData("Transfer power", TRANSFER_POWER);
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            drive.stopMotors();
            return;
        }

        try {

            // =====================================
            // 1. SPIN UP SHOOTER
            // =====================================

            shooter.setVelocity(SHOOTER_VELOCITY);

            ElapsedTime spinupTimer = new ElapsedTime();
            ElapsedTime stableTimer = new ElapsedTime();

            boolean inRange = false;
            boolean shooterReady = false;

            // Maximum 8 seconds to reach target velocity
            while (opModeIsActive() && spinupTimer.seconds() < 8.0) {

                double actualVelocity = shooter.getVelocity();

                telemetry.addLine("SPINNING UP SHOOTER");
                telemetry.addData("Target velocity", SHOOTER_VELOCITY);
                telemetry.addData("Actual velocity", actualVelocity);
                telemetry.addData(
                        "Velocity error",
                        SHOOTER_VELOCITY - actualVelocity
                );
                telemetry.update();

                if (Math.abs(SHOOTER_VELOCITY - actualVelocity)
                        <= SHOOTER_TOLERANCE) {

                    if (!inRange) {
                        stableTimer.reset();
                        inRange = true;
                    }

                    if (stableTimer.milliseconds() >= 300) {
                        shooterReady = true;
                        break;
                    }

                } else {
                    inRange = false;
                }

                idle();
            }

            // Don't feed balls if shooter never reaches speed
            if (!opModeIsActive() || !shooterReady) {
                telemetry.addLine("SHOOTER FAILED TO REACH TARGET SPEED");
                telemetry.update();
                return;
            }

            // =====================================
            // 2. OPEN BLOCKER
            // =====================================

            blocker.setPosition(-1);

            // =====================================
            // 3. RUN INTAKE AND TRANSFER
            // =====================================

            intake.setPower(INTAKE_POWER);
            transfer.setPower(TRANSFER_POWER);

            // =====================================
            // 4. FEED ALL FOUR BALLS
            // =====================================

            ElapsedTime shootingTimer = new ElapsedTime();

            while (opModeIsActive()
                    && shootingTimer.milliseconds() < SHOOTING_TIME_MS) {

                telemetry.addLine("SHOOTING");
                telemetry.addData("Shooter velocity", shooter.getVelocity());
                telemetry.addData("Intake", INTAKE_POWER);
                telemetry.addData("Transfer", TRANSFER_POWER);
                telemetry.update();

                idle();
            }

            // =====================================
            // 5. STOP SHOOTING MECHANISMS
            // =====================================

            intake.setPower(0);
            transfer.setPower(0);
            shooter.setVelocity(0);

            blocker.setPosition(0);

            sleep(300);

            if (!opModeIsActive()) return;

            // =====================================
            // 6. BUILD PARKING PATH
            // =====================================

            // Get the robot's latest OctoQuad pose
            Pose2d currentPose = drive.localizer.getPose();

            telemetry.addLine("BUILDING PARKING PATH");
            telemetry.addData("Current X", currentPose.position.x);
            telemetry.addData("Current Y", currentPose.position.y);
            telemetry.update();

            // Move sideways first, then backward
            Action park = drive.actionBuilder(currentPose)
                    .strafeTo(new Vector2d(-48, currentPose.position.y))
                    .strafeTo(new Vector2d(-48, -96))
                    .build();

            // =====================================
            // 7. EXECUTE PARKING
            // =====================================

            while (opModeIsActive()) {

                TelemetryPacket packet = new TelemetryPacket();

                boolean running = park.run(packet);

                Pose2d pose = drive.localizer.getPose();

                telemetry.addLine("PARKING");
                telemetry.addData("X", pose.position.x);
                telemetry.addData("Y", pose.position.y);
                telemetry.addData("Heading", pose.heading.toDouble());
                telemetry.update();

                if (!running) {
                    break;
                }

                idle();
            }

        } finally {

            // =====================================
            // SAFETY SHUTDOWN
            // =====================================

            shooter.setVelocity(0);
            intake.setPower(0);
            transfer.setPower(0);

            drive.stopMotors();
        }
    }
}
