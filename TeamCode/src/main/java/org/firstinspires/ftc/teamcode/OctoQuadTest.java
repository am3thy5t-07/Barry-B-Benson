package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@Disabled
public class OctoQuadTest extends LinearOpMode {

    @Override
    public void runOpMode() {

        OctoQuad octoquad =
                hardwareMap.get(OctoQuad.class, "octoquad");

        telemetry.addData(
                "Firmware",
                octoquad.getFirmwareVersion()
        );

        telemetry.addLine("OctoQuad connected!");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            telemetry.addData(
                    "Firmware",
                    octoquad.getFirmwareVersion()
            );
            telemetry.update();
        }
    }
}