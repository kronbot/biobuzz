package org.firstinspires.ftc.teamcode.utils;

import java.io.File;

/** Shared CSV contract between RecorderOp and ReplayOp, as in FTC_TestRobot. */
public final class RecordingFormat {
    public static final String BLUE_FILE_NAME = "robot_recording_blue.csv";
    public static final String RED_FILE_NAME = "robot_recording_red.csv";
    public static final String LEGACY_HEADER =
            "Time,LR,RR,LF,RF,X,Y,Heading,Voltage,"
                    + "DriveFwd,DriveStr,DriveTurn,DriveMode,"
                    + "APressed,BPressed,VelX,VelY,AngularVelocity,"
                    + "FieldCentric,AimingAtTarget,AimingAtBlue,"
                    + "IntakePower,TransferPower,AimPipeline,PoseReset";
    /** Temporary proof-of-concept format used before numbered checkpoints. */
    public static final String WAIT_HEADER = LEGACY_HEADER + ",WaitForAprilTag";
    public static final String CHECKPOINT_HEADER = LEGACY_HEADER + ",CheckpointId";
    public static final String HEADER = CHECKPOINT_HEADER + ",ShooterVelocity,BackspinVelocity";
    public static final int LEGACY_COLUMN_COUNT = 25;
    public static final int CHECKPOINT_COLUMN_COUNT = 26;
    public static final int COLUMN_COUNT = 28;
    public static final int MODE_MANUAL = 0;
    public static final int MODE_FOLLOWING_PATH = 1;
    public static final int MODE_HOLDING_POSE = 2;

    public static File file(boolean blueAlliance) {
        return file(blueAlliance ? BLUE_FILE_NAME : RED_FILE_NAME);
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
        if ((expectedColumns != COLUMN_COUNT && expectedColumns != CHECKPOINT_COLUMN_COUNT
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
        if (expectedColumns >= CHECKPOINT_COLUMN_COUNT) {
            int checkpointId = Integer.parseInt(values[25]);
            if (checkpointId < 0) {
                throw new NumberFormatException("CheckpointId must be a non-negative integer");
            }
        }
        if (expectedColumns == COLUMN_COUNT) {
            double shooter = Double.parseDouble(values[26]);
            double backspin = Double.parseDouble(values[27]);
            if (shooter < 0 || backspin < 0 || (shooter == 0) != (backspin == 0)) {
                throw new NumberFormatException("Shooter/backspin velocities must both be positive or both zero");
            }
        }
    }

    public static void validateWaitRow(String[] values) {
        if (values.length != CHECKPOINT_COLUMN_COUNT) {
            throw new NumberFormatException("Expected " + CHECKPOINT_COLUMN_COUNT
                    + " columns, got " + values.length);
        }
        // The shared numeric and range checks are identical to the checkpoint format.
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
        if (!"0".equals(values[25]) && !"1".equals(values[25])) {
            throw new NumberFormatException("WaitForAprilTag must be 0 or 1");
        }
    }

    private RecordingFormat() {}
}
