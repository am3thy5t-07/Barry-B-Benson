package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Rotation2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class OctoQuadLocalizer implements Localizer {

    private static final double MM_PER_INCH = 25.4;

    private final OctoQuad octoquad;

    private final OctoQuad.LocalizerDataBlock data =
            new OctoQuad.LocalizerDataBlock();

    private Pose2d pose;

    private PoseVelocity2d velocity =
            new PoseVelocity2d(new Vector2d(0, 0), 0);

    public OctoQuadLocalizer(
            HardwareMap hardwareMap,
            Pose2d initialPose
    ) {

        octoquad = hardwareMap.get(
                OctoQuad.class,
                "octoquad"
        );

        pose = initialPose;

        // Configure OctoQuad
        OctoQuadLocalizerSetup setup =
                new OctoQuadLocalizerSetup(hardwareMap);

        setup.initialize();

        // Wait for OctoQuad localization to become ready
        while (octoquad.getLocalizerStatus()
                != OctoQuad.LocalizerStatus.RUNNING) {

            try {
                Thread.sleep(20);
            } catch (InterruptedException e) {
                Thread.currentThread().interrupt();
                throw new RuntimeException(e);
            }
        }

        setPose(initialPose);
    }

    @Override
    public void setPose(Pose2d newPose) {

        pose = newPose;

        octoquad.setLocalizerPose(
                (int) Math.round(newPose.position.x * MM_PER_INCH),
                (int) Math.round(newPose.position.y * MM_PER_INCH),
                (float) newPose.heading.toDouble()
        );
    }

    @Override
    public Pose2d getPose() {
        return pose;
    }

    @Override
    public PoseVelocity2d update() {

        octoquad.readLocalizerData(data);

        if (!data.crcOk ||
                data.localizerStatus !=
                        OctoQuad.LocalizerStatus.RUNNING) {
            return velocity;
        }

        double x = data.posX_mm / MM_PER_INCH;
        double y = data.posY_mm / MM_PER_INCH;

        double heading = data.heading_rad;

        pose = new Pose2d(
                new Vector2d(x, y),
                Rotation2d.exp(heading)
        );

        velocity = new PoseVelocity2d(
                new Vector2d(
                        data.velX_mmS / MM_PER_INCH,
                        data.velY_mmS / MM_PER_INCH
                ),
                data.velHeading_radS
        );

        return velocity;
    }
}
