package org.firstinspires.ftc.teamcode.utils;

import com.pedropathing.geometry.Pose;

import java.io.BufferedReader;
import java.io.BufferedWriter;
import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.io.IOException;

/** Last measured replay pose. Only a replay that reached PLAY may replace it. */
public final class PoseStorage {

    private static final String FILE_NAME = "lastPose.txt";

    private PoseStorage() {}

    public static File file() {
        return new File(Constants.RECORDING_DIRECTORY, FILE_NAME);
    }

    public static void savePose(Pose pose) throws IOException {
        savePose(file(), pose);
    }

    public static Pose loadPose() throws IOException {
        return loadPose(file());
    }

    static void savePose(File file, Pose pose) throws IOException {
        if (pose == null) throw new IOException("Cannot save a missing replay pose");
        validate(pose.getX(), pose.getY(), pose.getHeading());
        File directory = file.getAbsoluteFile().getParentFile();
        if (!directory.isDirectory() && !directory.mkdirs() && !directory.isDirectory()) {
            throw new IOException("Cannot create pose directory: " + directory);
        }

        // Replace only after a complete write; a failed save preserves the previous pose.
        File temporary = File.createTempFile("lastPose-", ".tmp", directory);
        try {
            try (BufferedWriter writer = new BufferedWriter(new FileWriter(temporary))) {
                writer.write(Double.toString(pose.getX()));
                writer.newLine();
                writer.write(Double.toString(pose.getY()));
                writer.newLine();
                writer.write(Double.toString(pose.getHeading()));
                writer.newLine();
            }
            if (!temporary.renameTo(file.getAbsoluteFile())) {
                throw new IOException("Cannot replace saved pose: " + file.getAbsolutePath());
            }
        } finally {
            if (temporary.exists()) temporary.delete();
        }
    }

    static Pose loadPose(File file) throws IOException {
        if (!file.isFile()) {
            throw new IOException("No saved replay position: " + file.getAbsolutePath());
        }
        try (BufferedReader reader = new BufferedReader(new FileReader(file))) {
            double x = readValue(reader);
            double y = readValue(reader);
            double heading = readValue(reader);
            validate(x, y, heading);
            return new Pose(x, y, heading);
        } catch (IOException | NumberFormatException failure) {
            throw new IOException("Invalid or unreadable saved pose: " + file.getAbsolutePath(), failure);
        }
    }

    private static double readValue(BufferedReader reader) throws IOException {
        String line = reader.readLine();
        if (line == null) throw new IOException("Saved pose is incomplete");
        return Double.parseDouble(line);
    }

    private static void validate(double x, double y, double heading) throws IOException {
        if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(heading)) {
            throw new IOException("Saved pose coordinates and heading must be finite");
        }
    }
}
