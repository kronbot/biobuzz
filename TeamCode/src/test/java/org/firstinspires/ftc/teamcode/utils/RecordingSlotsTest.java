package org.firstinspires.ftc.teamcode.utils;

import static org.junit.Assert.*;

import org.junit.Test;

import java.io.File;
import java.util.HashSet;
import java.util.Set;

public class RecordingSlotsTest {
    @Test public void allEightSlotsHaveIndependentFiles() {
        Set<File> files = new HashSet<>();
        for (boolean blue : new boolean[] {false, true}) {
            for (int slot = 1; slot <= RecordingFormat.SLOT_COUNT; slot++) {
                File file = RecordingFormat.file(blue, slot);
                assertEquals(new File(Constants.RECORDING_DIRECTORY), file.getParentFile());
                assertTrue("Duplicate recording file: " + file, files.add(file));
                assertEquals(file, RecordingFormat.file(RecordingFormat.fileName(blue, slot)));
            }
        }
        assertEquals(8, files.size());
    }

    @Test public void slotOnePreservesExistingRecordings() {
        assertEquals(RecordingFormat.file(RecordingFormat.BLUE_FILE_NAME), RecordingFormat.file(true, 1));
        assertEquals(RecordingFormat.file(RecordingFormat.RED_FILE_NAME), RecordingFormat.file(false, 1));
        assertEquals(RecordingFormat.file(true), RecordingFormat.file(true, 1));
        assertEquals(RecordingFormat.file(false), RecordingFormat.file(false, 1));
    }

    @Test public void invalidSlotsAreRejectedForBothAlliances() {
        for (boolean blue : new boolean[] {false, true}) {
            for (int slot : new int[] {Integer.MIN_VALUE, -1, 0, 5, Integer.MAX_VALUE}) {
                assertThrows(IllegalArgumentException.class, () -> RecordingFormat.file(blue, slot));
            }
        }
    }
}
