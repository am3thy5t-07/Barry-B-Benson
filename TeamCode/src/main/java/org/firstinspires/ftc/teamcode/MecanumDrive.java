
package org.firstinspires.ftc.teamcode;

import androidx.annotation.NonNull;

import com.acmerobotics.dashboard.canvas.Canvas;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;

import com.acmerobotics.roadrunner.*;
import com.acmerobotics.roadrunner.ftc.DownsampledWriter;
import com.acmerobotics.roadrunner.ftc.FlightRecorder;
import com.acmerobotics.roadrunner.ftc.LynxFirmware;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.teamcode.messages.DriveCommandMessage;
import org.firstinspires.ftc.teamcode.messages.MecanumCommandMessage;
import org.firstinspires.ftc.teamcode.messages.PoseMessage;

import java.util.Arrays;
import java.util.LinkedList;
import java.util.List;

@Config
public final class MecanumDrive {

    public static class Params {
        public double inPerTick = 1;
        public double lateralInPerTick = 1;
        public double trackWidthTicks = 0;

        public double kS = 0;
        public double kV = 0;
        public double kA = 0;

        public double maxWheelVel = 50;
        public double minProfileAccel = -30;
        public double maxProfileAccel = 50;

        public double maxAngVel = java.lang.Math.PI;
        public double maxAngAccel = java.lang.Math.PI;

        public double axialGain = 0;
        public double lateralGain = 0;
        public double headingGain = 0;

        public double axialVelGain = 0;
        public double lateralVelGain = 0;
        public double headingVelGain = 0;
    }

    public static Params PARAMS = new Params();

    public final MecanumKinematics kinematics =
            new MecanumKinematics(
                    PARAMS.inPerTick * PARAMS.trackWidthTicks,
                    PARAMS.inPerTick / PARAMS.lateralInPerTick
            );

    public final TurnConstraints defaultTurnConstraints =
            new TurnConstraints(
                    PARAMS.maxAngVel,
                    -PARAMS.maxAngAccel,
                    PARAMS.maxAngAccel
            );

    public final VelConstraint defaultVelConstraint =
            new MinVelConstraint(Arrays.asList(
                    kinematics.new WheelVelConstraint(PARAMS.maxWheelVel),
                    new AngularVelConstraint(PARAMS.maxAngVel)
            ));

    public final AccelConstraint defaultAccelConstraint =
            new ProfileAccelConstraint(
                    PARAMS.minProfileAccel,
                    PARAMS.maxProfileAccel
            );

    public final DcMotorEx leftFront;
    public final DcMotorEx leftBack;
    public final DcMotorEx rightFront;
    public final DcMotorEx rightBack;

    public final VoltageSensor voltageSensor;

    // Uses your own Localizer.java interface in this package
    public final Localizer localizer;

    private final LinkedList<Pose2d> poseHistory = new LinkedList<>();

    private final DownsampledWriter estimatedPoseWriter =
            new DownsampledWriter("ESTIMATED_POSE", 50_000_000);

    private final DownsampledWriter targetPoseWriter =
            new DownsampledWriter("TARGET_POSE", 50_000_000);

    private final DownsampledWriter driveCommandWriter =
            new DownsampledWriter("DRIVE_COMMAND", 50_000_000);

    private final DownsampledWriter mecanumCommandWriter =
            new DownsampledWriter("MECANUM_COMMAND", 50_000_000);


    public MecanumDrive(HardwareMap hardwareMap, Pose2d pose) {

        LynxFirmware.throwIfModulesAreOutdated(hardwareMap);

        for (LynxModule module :
                hardwareMap.getAll(LynxModule.class)) {
            module.setBulkCachingMode(
                    LynxModule.BulkCachingMode.AUTO
            );
        }

        leftFront = hardwareMap.get(DcMotorEx.class, "front_left");
        leftBack = hardwareMap.get(DcMotorEx.class, "back_left");
        rightFront = hardwareMap.get(DcMotorEx.class, "front_right");
        rightBack = hardwareMap.get(DcMotorEx.class, "back_right");

        leftFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFront.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightBack.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        voltageSensor = hardwareMap.voltageSensor.iterator().next();

        // Initialize the OctoQuad localization adapter
        localizer = new OctoQuadLocalizer(hardwareMap, pose);

        FlightRecorder.write("MECANUM_PARAMS", PARAMS);
    }


    public void setDrivePowers(PoseVelocity2d powers) {

        MecanumKinematics.WheelVelocities<Time> wheelVels =
                new MecanumKinematics(1).inverse(
                        PoseVelocity2dDual.constant(powers, 1)
                );

        double maxPower = 1;

        for (DualNum<Time> power : wheelVels.all()) {
            maxPower = java.lang.Math.max(
                    maxPower,
                    java.lang.Math.abs(power.value())
            );
        }

        leftFront.setPower(wheelVels.leftFront.get(0) / maxPower);
        leftBack.setPower(wheelVels.leftBack.get(0) / maxPower);
        rightBack.setPower(wheelVels.rightBack.get(0) / maxPower);
        rightFront.setPower(wheelVels.rightFront.get(0) / maxPower);
    }


    public final class FollowTrajectoryAction implements Action {

        public final TimeTrajectory timeTrajectory;

        private double beginTs = -1;

        private final double[] xPoints;
        private final double[] yPoints;

        public FollowTrajectoryAction(TimeTrajectory trajectory) {

            timeTrajectory = trajectory;

            List<Double> disps =
                    com.acmerobotics.roadrunner.Math.range(
                            0,
                            trajectory.path.length(),
                            java.lang.Math.max(
                                    2,
                                    (int) java.lang.Math.ceil(
                                            trajectory.path.length() / 2
                                    )
                            )
                    );

            xPoints = new double[disps.size()];
            yPoints = new double[disps.size()];

            for (int i = 0; i < disps.size(); i++) {
                Pose2d p =
                        trajectory.path.get(disps.get(i), 1).value();

                xPoints[i] = p.position.x;
                yPoints[i] = p.position.y;
            }
        }

        @Override
        public boolean run(@NonNull TelemetryPacket packet) {

            double t;

            if (beginTs < 0) {
                beginTs = Actions.now();
                t = 0;
            } else {
                t = Actions.now() - beginTs;
            }

            if (t >= timeTrajectory.duration) {
                stopMotors();
                return false;
            }

            Pose2dDual<Time> target = timeTrajectory.get(t);

            targetPoseWriter.write(new PoseMessage(target.value()));

            PoseVelocity2d robotVelocity = updatePoseEstimate();

            PoseVelocity2dDual<Time> command =
                    new HolonomicController(
                            PARAMS.axialGain,
                            PARAMS.lateralGain,
                            PARAMS.headingGain,
                            PARAMS.axialVelGain,
                            PARAMS.lateralVelGain,
                            PARAMS.headingVelGain
                    ).compute(
                            target,
                            localizer.getPose(),
                            robotVelocity
                    );

            driveCommandWriter.write(
                    new DriveCommandMessage(command)
            );

            MecanumKinematics.WheelVelocities<Time> wheelVels =
                    kinematics.inverse(command);

            double voltage = voltageSensor.getVoltage();

            MotorFeedforward feedforward =
                    new MotorFeedforward(
                            PARAMS.kS,
                            PARAMS.kV / PARAMS.inPerTick,
                            PARAMS.kA / PARAMS.inPerTick
                    );

            double lf = feedforward.compute(wheelVels.leftFront) / voltage;
            double lb = feedforward.compute(wheelVels.leftBack) / voltage;
            double rb = feedforward.compute(wheelVels.rightBack) / voltage;
            double rf = feedforward.compute(wheelVels.rightFront) / voltage;

            mecanumCommandWriter.write(
                    new MecanumCommandMessage(
                            voltage, lf, lb, rb, rf
                    )
            );

            leftFront.setPower(lf);
            leftBack.setPower(lb);
            rightBack.setPower(rb);
            rightFront.setPower(rf);

            packet.put("x", localizer.getPose().position.x);
            packet.put("y", localizer.getPose().position.y);

            packet.put(
                    "heading (deg)",
                    java.lang.Math.toDegrees(
                            localizer.getPose().heading.toDouble()
                    )
            );

            Pose2d error =
                    target.value().minusExp(localizer.getPose());

            packet.put("xError", error.position.x);
            packet.put("yError", error.position.y);

            packet.put(
                    "headingError (deg)",
                    java.lang.Math.toDegrees(error.heading.toDouble())
            );

            Canvas c = packet.fieldOverlay();

            drawPoseHistory(c);

            c.setStroke("#4CAF50");
            Drawing.drawRobot(c, target.value());

            c.setStroke("#3F51B5");
            Drawing.drawRobot(c, localizer.getPose());

            c.setStroke("#4CAF50FF");
            c.setStrokeWidth(1);
            c.strokePolyline(xPoints, yPoints);

            return true;
        }

        @Override
        public void preview(Canvas c) {
            c.setStroke("#4CAF507A");
            c.setStrokeWidth(1);
            c.strokePolyline(xPoints, yPoints);
        }
    }


    public final class TurnAction implements Action {

        private final TimeTurn turn;
        private double beginTs = -1;

        public TurnAction(TimeTurn turn) {
            this.turn = turn;
        }

        @Override
        public boolean run(@NonNull TelemetryPacket packet) {

            double t;

            if (beginTs < 0) {
                beginTs = Actions.now();
                t = 0;
            } else {
                t = Actions.now() - beginTs;
            }

            if (t >= turn.duration) {
                stopMotors();
                return false;
            }

            Pose2dDual<Time> target = turn.get(t);

            targetPoseWriter.write(new PoseMessage(target.value()));

            PoseVelocity2d robotVelocity = updatePoseEstimate();

            PoseVelocity2dDual<Time> command =
                    new HolonomicController(
                            PARAMS.axialGain,
                            PARAMS.lateralGain,
                            PARAMS.headingGain,
                            PARAMS.axialVelGain,
                            PARAMS.lateralVelGain,
                            PARAMS.headingVelGain
                    ).compute(
                            target,
                            localizer.getPose(),
                            robotVelocity
                    );

            driveCommandWriter.write(
                    new DriveCommandMessage(command)
            );

            MecanumKinematics.WheelVelocities<Time> wheelVels =
                    kinematics.inverse(command);

            double voltage = voltageSensor.getVoltage();

            MotorFeedforward feedforward =
                    new MotorFeedforward(
                            PARAMS.kS,
                            PARAMS.kV / PARAMS.inPerTick,
                            PARAMS.kA / PARAMS.inPerTick
                    );

            double lf = feedforward.compute(wheelVels.leftFront) / voltage;
            double lb = feedforward.compute(wheelVels.leftBack) / voltage;
            double rb = feedforward.compute(wheelVels.rightBack) / voltage;
            double rf = feedforward.compute(wheelVels.rightFront) / voltage;

            mecanumCommandWriter.write(
                    new MecanumCommandMessage(
                            voltage, lf, lb, rb, rf
                    )
            );

            leftFront.setPower(lf);
            leftBack.setPower(lb);
            rightBack.setPower(rb);
            rightFront.setPower(rf);

            Canvas c = packet.fieldOverlay();

            drawPoseHistory(c);

            c.setStroke("#4CAF50");
            Drawing.drawRobot(c, target.value());

            c.setStroke("#3F51B5");
            Drawing.drawRobot(c, localizer.getPose());

            c.setStroke("#7C4DFFFF");
            c.fillCircle(
                    turn.beginPose.position.x,
                    turn.beginPose.position.y,
                    2
            );

            return true;
        }

        @Override
        public void preview(Canvas c) {
            c.setStroke("#7C4DFF7A");
            c.fillCircle(
                    turn.beginPose.position.x,
                    turn.beginPose.position.y,
                    2
            );
        }
    }


    public PoseVelocity2d updatePoseEstimate() {

        PoseVelocity2d velocity = localizer.update();

        poseHistory.add(localizer.getPose());

        while (poseHistory.size() > 100) {
            poseHistory.removeFirst();
        }

        estimatedPoseWriter.write(
                new PoseMessage(localizer.getPose())
        );

        return velocity;
    }


    public void stopMotors() {
        leftFront.setPower(0);
        leftBack.setPower(0);
        rightFront.setPower(0);
        rightBack.setPower(0);
    }


    private void drawPoseHistory(Canvas c) {

        double[] xPoints = new double[poseHistory.size()];
        double[] yPoints = new double[poseHistory.size()];

        int i = 0;

        for (Pose2d pose : poseHistory) {
            xPoints[i] = pose.position.x;
            yPoints[i] = pose.position.y;
            i++;
        }

        c.setStrokeWidth(1);
        c.setStroke("#3F51B5");
        c.strokePolyline(xPoints, yPoints);
    }


    public TrajectoryActionBuilder actionBuilder(Pose2d beginPose) {

        return new TrajectoryActionBuilder(
                TurnAction::new,
                FollowTrajectoryAction::new,

                new TrajectoryBuilderParams(
                        1e-6,
                        new ProfileParams(
                                0.25,
                                0.1,
                                1e-2
                        )
                ),

                beginPose,
                0.0,

                defaultTurnConstraints,
                defaultVelConstraint,
                defaultAccelConstraint
        );
    }
}
