package org.firstinspires.ftc.teamcode.utils;

import com.bylazar.configurables.annotations.Configurable;

@Configurable
public final class Constants {
    public static final String MAIN_GROUP = "KronBot";

    public static final String RECORDING_DIRECTORY = "/sdcard";

    public static double CONTROLLER_DEADZONE = 0.05;
    public static double MANUAL_SPEED = 1.0;
    public static double PATH_MAX_POWER = 0.8;
    public static double BLUE_BASKET_1_X = 82.5;
    public static double BLUE_BASKET_1_Y = 58;
    public static double BLUE_BASKET_2_X = 80.5;

    public static double BLUE_BASKET_2_Y = 87;

    public static double RED_BASKET_1_X = 58.5;
    public static double RED_BASKET_2_X = 50.5;

    public static double RED_BASKET_1_Y = 53;
    public static double RED_BASKET_2_Y = 87;

    public static double AIM_KP = 1.3;
    public static double AIM_KI = 0.2;
    public static double AIM_KD = 0.1;
    public static double LIMELIGHT_AIM_KP = 0.6;
    public static double LIMELIGHT_AIM_KI = 0.8;
    public static double LIMELIGHT_AIM_KD = 0.05;
    public static double LIMELIGHT_AIM_HOLD_SECONDS = 0.1;
    public static double AIM_DEADBAND_RAD = Math.toRadians(2.5);
    public static double AIM_INTEGRAL_LIMIT = 0.5;

    public static double LEFT_START_X = 9.0;
    public static double RIGHT_START_X = 135.0;
    public static double START_Y = 9.0;
    public static double START_HEADING_DEG = 90.0;
    public static double CENTER_X = 72.0;
    public static double CENTER_Y = 72.0;
    public static double CENTER_HEADING_DEG = 90.0;

    // Recorder origins: X/Y in inches, heading in degrees. Set these for each alliance.
    // Defaults preserve the previous recorder origin until measured on the field.
    public static double BLUE_RECORDER_START_X = 9.0;
    public static double BLUE_RECORDER_START_Y = 9.0;
    public static double BLUE_RECORDER_START_HEADING_DEG = 90.0;
    public static double RED_RECORDER_START_X = 9.0;
    public static double RED_RECORDER_START_Y = 9.0;
    public static double RED_RECORDER_START_HEADING_DEG = 90.0;

    // Shooter velocities are encoder ticks per second, not motor power or RPM.
    public static double SHOOTER_DISTANCE_1_CM = 10;
    public static double SHOOTER_DISTANCE_2_CM = 20;
    public static double SHOOTER_DISTANCE_3_CM = 30;
    public static double SHOOTER_VELOCITY_1 = 2000;
    public static double SHOOTER_VELOCITY_2 = 4000;
    public static double SHOOTER_VELOCITY_3 = 6000;

    // PIDF configuration is sampled at INIT. Otherwise use the configured motor's defaults.
    public static boolean SHOOTER_CUSTOM_PIDF_ENABLED = false;
    public static double SHOOTER_KP = 0.0;
    public static double SHOOTER_KI = 0.0;
    public static double SHOOTER_KD = 0.0;
    public static double SHOOTER_KF = 0.0;

    // Normalized servo positions (0..1): calibrate to the physical ramp before use.
    public static double INTAKE_RAMP_RETRACTED_POSITION = 0.0;
    public static double INTAKE_RAMP_DEPLOYED_POSITION = 1.0;

    public static double INTAKE_POWER = 1;
    // Sampled at each INIT. When false, no transfer hardware is looked up or commanded.
    // Enable only after adding a DcMotorEx named "transfer" to the active configuration.
    public static boolean TRANSFER_ENABLED = true;
    public static double TRANSFER_POWER = 0.75;
    public static double FEEDER_REVERSE_POWER = 0.25;
    public static double FEEDER_FORWARD_POWER = 0.8;

    public static final int LIMELIGHT_RED_1_PIPELINE = 1;

    public static final int LIMELIGHT_RED_2_PIPELINE = 2;

    public static final int LIMELIGHT_BLUE_1_PIPELINE = 3;
    public static final int LIMELIGHT_BLUE_2_PIPELINE = 4;

    private Constants() {}

    public static double applyDeadzone(double value) {
        double magnitude = Math.abs(value);
        if (magnitude <= CONTROLLER_DEADZONE) return 0.0;
        double normalized = (magnitude - CONTROLLER_DEADZONE)
                / (1.0 - CONTROLLER_DEADZONE);
        return Math.copySign(normalized * MANUAL_SPEED, value);
    }
}
