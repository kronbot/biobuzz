package org.firstinspires.ftc.teamcode.utils;

import java.io.File;

/** Shared CSV contract between RecorderOp and ReplayOp, as in FTC_TestRobot. */
public final class RecordingFormat {
    public static final int SLOT_COUNT = 4;
    public static final String BLUE_FILE_NAME = "robot_recording_blue.csv";
    public static final String RED_FILE_NAME = "robot_recording_red.csv";
    public static final String LEGACY_HEADER =
            "Time,LR,RR,LF,RF,X,Y,Heading,Voltage,"
                    + "DriveFwd,DriveStr,DriveTurn,DriveMode,"
                    + "APressed,BPressed,VelX,VelY,AngularVelocity,"
                    + "FieldCentric,AimingAtTarget,AimingAtBlue,"
                    + "IntakePower,TransferPower,AimPipeline,PoseReset";
    public static final String WAIT_HEADER = LEGACY_HEADER + ",WaitForAprilTag";
    public static final String SHOOTER_HEADER = WAIT_HEADER + ",ShooterEnabled,ShooterTargetVelocity";
    public static final String HEADER = SHOOTER_HEADER + ",FeederPower";
    /** Recording format used by the adaptive autonomous recorder. */
    public static final String CHECKPOINT_HEADER = HEADER + ",CheckpointId";
    public static final int LEGACY_COLUMN_COUNT = 25;
    public static final int WAIT_COLUMN_COUNT = 26;
    public static final int SHOOTER_COLUMN_COUNT = 28;
    public static final int FEEDER_COLUMN_COUNT = 29;
    public static final int CHECKPOINT_COLUMN_COUNT = 30;
    public static final int COLUMN_COUNT = FEEDER_COLUMN_COUNT;
    public static final int MODE_MANUAL = 0;
    public static final int MODE_FOLLOWING_PATH = 1;
    public static final int MODE_HOLDING_POSE = 2;

    public static File file(boolean blueAlliance) {
        return file(blueAlliance, 1);
    }

    public static File file(boolean blueAlliance, int slot) {
        return file(fileName(blueAlliance, slot));
    }

    public static String fileName(boolean blueAlliance, int slot) {
        if (slot < 1 || slot > SLOT_COUNT) {
            throw new IllegalArgumentException("Recording slot must be between 1 and " + SLOT_COUNT);
        }
        String base = blueAlliance ? BLUE_FILE_NAME : RED_FILE_NAME;
        // Keep existing recordings available as slot 1.
        return slot == 1 ? base : base.substring(0, base.length() - 4) + "_slot" + slot + ".csv";
    }

    /** Allows each concrete Recorder/Replay OpMode pair to own one fixed CSV file. */
    public static File file(String fileName) {
        if (fileName == null || fileName.trim().isEmpty()
                || fileName.contains("/") || fileName.contains("\\")
                || !fileName.toLowerCase(java.util.Locale.US).endsWith(".csv")) {
            throw new IllegalArgumentException("Recording file must be a simple .csv file name");
        }
        return new File(Constants.RECORDING_DIRECTORY, fileName);
    }

    /** The same row checks are used before writing and while loading. */
    public static void validateRow(String[] values) {
        validateRow(values, COLUMN_COUNT);
    }

    public static void validateRow(String[] values, int expectedColumns) {
        if ((expectedColumns != CHECKPOINT_COLUMN_COUNT
                && expectedColumns != COLUMN_COUNT
                && expectedColumns != SHOOTER_COLUMN_COUNT
                && expectedColumns != WAIT_COLUMN_COUNT
                && expectedColumns != LEGACY_COLUMN_COUNT)
                || values.length != expectedColumns) {
            throw new NumberFormatException("Expected " + expectedColumns + " columns, got " + values.length);
        }
        for (int i = 0; i < values.length; i++) {
            if (!Double.isFinite(Double.parseDouble(values[i]))) {
                throw new NumberFormatException("Non-finite value in column " + (i + 1));
            }
        }
        int pipeline = Integer.parseInt(values[23]);
        if (Double.parseDouble(values[0]) < 0 || Double.parseDouble(values[8]) <= 1
                || Math.abs(Double.parseDouble(values[21])) > 1
                || Math.abs(Double.parseDouble(values[22])) > 1
                || pipeline < 0 || pipeline > 9) {
            throw new NumberFormatException("Invalid time, voltage, mechanism power, or pipeline");
        }
        if (expectedColumns >= WAIT_COLUMN_COUNT
                && !"0".equals(values[25]) && !"1".equals(values[25])) {
            throw new NumberFormatException("WaitForAprilTag must be 0 or 1");
        }
        if (expectedColumns >= SHOOTER_COLUMN_COUNT) {
            if (!"0".equals(values[26]) && !"1".equals(values[26])) {
                throw new NumberFormatException("ShooterEnabled must be 0 or 1");
            }
            double velocity = Double.parseDouble(values[27]);
            if (("1".equals(values[26]) && velocity <= 0)
                    || ("0".equals(values[26]) && velocity != 0)) {
                throw new NumberFormatException("Shooter velocity must be positive when enabled and zero when disabled");
            }
        }
        if (expectedColumns >= FEEDER_COLUMN_COUNT) {
            double feederPower = Double.parseDouble(values[28]);
            if (Math.abs(feederPower) > 1) {
                throw new NumberFormatException("FeederPower must be between -1 and 1");
            }
            if (feederPower > 0 && !"1".equals(values[26])) {
                throw new NumberFormatException("Forward feeder power requires ShooterEnabled=1");
            }
        }
        if (expectedColumns == CHECKPOINT_COLUMN_COUNT) {
            int checkpointId = Integer.parseInt(values[29]);
            if (checkpointId < 0) {
                throw new NumberFormatException("CheckpointId must be a non-negative integer");
            }
        }
    }

    private RecordingFormat() {}
}
