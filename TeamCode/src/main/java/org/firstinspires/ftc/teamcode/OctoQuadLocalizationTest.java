
package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@Disabled
public class OctoQuadLocalizationTest extends LinearOpMode {

    @Override
    public void runOpMode() {

        // Initialize OctoQuad
        OctoQuadLocalizerSetup setup =
                new OctoQuadLocalizerSetup(hardwareMap);

        setup.initialize();

        OctoQuad octoquad = setup.getOctoQuad();

        telemetry.addLine("OctoQuad initialized");
        telemetry.addLine("Waiting for localizer and IMU...");
        telemetry.update();

        // Wait for localization to become ready
        while (!isStopRequested() &&
                setup.getStatus() != OctoQuad.LocalizerStatus.RUNNING) {

            telemetry.addData("Status", setup.getStatus());
            telemetry.update();

            sleep(50);
        }

        if (isStopRequested()) return;

        // Start at origin
        octoquad.setLocalizerPose(0, 0, 0);

        telemetry.addLine("Localization ready!");
        telemetry.addLine("Move robot to test tracking.");
        telemetry.update();

        waitForStart();

        OctoQuad.LocalizerDataBlock data =
                new OctoQuad.LocalizerDataBlock();

        while (opModeIsActive()) {

            octoquad.readLocalizerData(data);

            telemetry.addData("Status", data.localizerStatus);
            telemetry.addData("CRC OK", data.crcOk);

            if (data.crcOk &&
                    data.localizerStatus ==
                            OctoQuad.LocalizerStatus.RUNNING) {

                telemetry.addData(
                        "X (in)",
                        "%.2f", data.posX_mm / 25.4
                );

                telemetry.addData(
                        "Y (in)",
                        "%.2f", data.posY_mm / 25.4
                );

                telemetry.addData(
                        "Heading (deg)",
                        "%.1f",
                        Math.toDegrees(data.heading_rad)
                );

                telemetry.addData(
                        "X Velocity (in/s)",
                        "%.2f", data.velX_mmS / 25.4
                );

                telemetry.addData(
                        "Y Velocity (in/s)",
                        "%.2f", data.velY_mmS / 25.4
                );

                telemetry.addData(
                        "Angular Velocity (deg/s)",
                        "%.1f",
                        Math.toDegrees(data.velHeading_radS)
                );
            }

            // Raw encoder readings
            telemetry.addData(
                    "CH0 Counts",
                    octoquad.readSinglePosition_Caching(0)
            );

            telemetry.addData(
                    "CH1 Counts",
                    octoquad.readSinglePosition_Caching(1)
            );

            telemetry.update();

            sleep(20);
        }
    }
}
