package org.firstinspires.ftc.teamcode.utils;

import static org.junit.Assert.*;

import com.pedropathing.geometry.Pose;

import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.nio.file.Files;

public class PoseStorageTest {
    @Rule public TemporaryFolder directory = new TemporaryFolder();

    @Test public void finalMeasuredPoseRoundTripsIntoDrivingWithoutLosingHeading() throws Exception {
        File file = new File(directory.getRoot(), "lastPose.txt");
        Pose measured = new Pose(51.375, 103.625, Math.toRadians(237.5));
        PoseStorage.savePose(file, measured);
        assertPose(measured, PoseStorage.loadPose(file));
    }

    @Test public void aLaterReplayReplacesThePreviousPosition() throws Exception {
        File file = new File(directory.getRoot(), "lastPose.txt");
        PoseStorage.savePose(file, new Pose(9, 9, Math.PI / 2));
        Pose latest = new Pose(80, 47, Math.PI);
        PoseStorage.savePose(file, latest);
        assertPose(latest, PoseStorage.loadPose(file));
        assertArrayEquals(new String[]{"lastPose.txt"}, directory.getRoot().list());
    }

    @Test public void readsExistingThreeLineFileWithHeadingInRadians() throws Exception {
        File file = write("135.25\n9.5\n1.5707963267948966\n");
        assertPose(new Pose(135.25, 9.5, Math.PI / 2), PoseStorage.loadPose(file));
    }

    @Test public void missingPositionReportsThePathInsteadOfInventingCoordinates() {
        File missing = new File(directory.getRoot(), "lastPose.txt");
        IOException error = assertThrows(IOException.class, () -> PoseStorage.loadPose(missing));
        assertTrue(error.getMessage().contains(missing.getAbsolutePath()));
        assertTrue(error.getMessage().contains("No saved replay position"));
        assertFalse(missing.exists());
    }

    @Test public void rejectsTruncatedMalformedAndNonFiniteSavedPositions() throws Exception {
        for (String contents : new String[]{"", "12\n", "12\n34\n", "12\nbad\n0\n",
                "NaN\n34\n0\n", "12\nInfinity\n0\n", "12\n34\n-Infinity\n"}) {
            File file = write(contents);
            IOException error = assertThrows(IOException.class, () -> PoseStorage.loadPose(file));
            assertTrue(error.getMessage().contains(file.getAbsolutePath()));
        }
    }

    @Test public void invalidMeasuredPositionPreservesThePreviousSave() throws Exception {
        File file = new File(directory.getRoot(), "lastPose.txt");
        Pose previous = new Pose(55, 77, 1.25);
        PoseStorage.savePose(file, previous);
        byte[] saved = Files.readAllBytes(file.toPath());
        for (Pose invalid : new Pose[]{null, new Pose(Double.NaN, 1, 0),
                new Pose(1, Double.POSITIVE_INFINITY, 0)}) {
            assertThrows(IOException.class, () -> PoseStorage.savePose(file, invalid));
            assertArrayEquals(saved, Files.readAllBytes(file.toPath()));
        }
        assertPose(previous, PoseStorage.loadPose(file));
    }

    @Test public void createsMissingDirectoryAndReportsBlockedDirectory() throws Exception {
        File nested = new File(directory.getRoot(), "poses/lastPose.txt");
        Pose expected = new Pose(40, 50, 0.7);
        PoseStorage.savePose(nested, expected);
        assertPose(expected, PoseStorage.loadPose(nested));

        File blocked = new File(directory.newFile(), "lastPose.txt");
        assertThrows(IOException.class, () -> PoseStorage.savePose(blocked, expected));
    }

    @Test public void failedReplacementCleansUpTemporaryFile() throws Exception {
        File blocked = directory.newFolder("lastPose.txt");
        File marker = new File(blocked, "keep.txt");
        assertTrue(marker.createNewFile());
        assertThrows(IOException.class, () -> PoseStorage.savePose(blocked, new Pose(1, 2, 0)));
        assertTrue(marker.exists());
        assertArrayEquals(new String[]{"lastPose.txt"}, directory.getRoot().list());
    }

    private File write(String contents) throws IOException {
        File file = directory.newFile();
        try (FileWriter writer = new FileWriter(file)) {
            writer.write(contents);
        }
        return file;
    }

    private static void assertPose(Pose expected, Pose actual) {
        assertEquals(expected.getX(), actual.getX(), 1e-9);
        assertEquals(expected.getY(), actual.getY(), 1e-9);
        assertEquals(expected.getHeading(), actual.getHeading(), 1e-9);
    }
}
