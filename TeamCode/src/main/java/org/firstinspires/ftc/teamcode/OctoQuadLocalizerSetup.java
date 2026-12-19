
package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class OctoQuadLocalizerSetup {

    private final OctoQuad octoquad;

    // Physical OctoQuad channels
    public static final int X_PORT = 0; // CH0: forward pod
    public static final int Y_PORT = 1; // CH1: lateral pod

    // Default starting encoder resolution
    public static final float X_TICKS_PER_MM = 19.89f;
    public static final float Y_TICKS_PER_MM = 19.89f;

    // Replace with measured offsets later
    public static final float X_OFFSET_MM = 125.0f;
    public static final float Y_OFFSET_MM = 0.0f;

    // IMU heading scalar
    public static final float HEADING_SCALAR = 1.0f;

    public OctoQuadLocalizerSetup(HardwareMap hardwareMap) {
        octoquad = hardwareMap.get(
                OctoQuad.class,
                "octoquad"
        );
    }

    public void initialize() {

        // Encoder directions:
        // CH0 should increase when robot moves forward.
        // CH1 should increase when robot moves left.
        octoquad.setSingleEncoderDirection(
            X_PORT, OctoQuad.EncoderDirection.REVERSE);

        octoquad.setSingleEncoderDirection(
                Y_PORT, OctoQuad.EncoderDirection.REVERSE);

        // Assign odometry ports
        octoquad.setLocalizerPortX(X_PORT);
        octoquad.setLocalizerPortY(Y_PORT);

        // Encoder resolution
        octoquad.setLocalizerCountsPerMM_X(X_TICKS_PER_MM);
        octoquad.setLocalizerCountsPerMM_Y(Y_TICKS_PER_MM);

        // Pod offsets
        octoquad.setLocalizerTcpOffsetMM_X(X_OFFSET_MM);
        octoquad.setLocalizerTcpOffsetMM_Y(Y_OFFSET_MM);

        // IMU and velocity settings
        octoquad.setLocalizerImuHeadingScalar(HEADING_SCALAR);
        octoquad.setLocalizerVelocityIntervalMS(25);

        // Reset localizer and begin IMU calibration
        octoquad.resetLocalizerAndCalibrateIMU();
    }

    public OctoQuad getOctoQuad() {
        return octoquad;
    }

    public OctoQuad.LocalizerStatus getStatus() {
        return octoquad.getLocalizerStatus();
    }
}
