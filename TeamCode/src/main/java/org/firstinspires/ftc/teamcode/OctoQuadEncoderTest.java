
package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@Disabled
public class OctoQuadEncoderTest extends LinearOpMode {

    @Override
    public void runOpMode() {

        OctoQuad octoquad = hardwareMap.get(
                OctoQuad.class,
                "octoquad"
        );

        telemetry.addData(
                "Firmware",
                octoquad.getFirmwareVersionString()
        );

        telemetry.addLine("Ready");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {

            octoquad.refreshCache();

            int forward = octoquad.readSinglePosition_Caching(0);
            int lateral = octoquad.readSinglePosition_Caching(1);

            telemetry.addData("CH0 Forward", forward);
            telemetry.addData("CH1 Lateral", lateral);

            telemetry.update();
        }
    }
}
