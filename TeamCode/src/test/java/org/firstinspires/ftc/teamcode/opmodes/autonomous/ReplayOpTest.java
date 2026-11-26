package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import static org.junit.Assert.*;

import org.firstinspires.ftc.teamcode.utils.RecordingFormat;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.List;
import java.util.ArrayList;
import java.util.Arrays;
import java.nio.file.Files;

public class ReplayOpTest {
    @Rule public TemporaryFolder directory = new TemporaryFolder();

    private String row(double time, boolean blue, double intake, double transfer, boolean reset) {
        return time + ",0.2,0.2,0.2,0.2,9,9,1.5708,13,0.4,-0.2,0.1,0,0,0,10,0,0,1,0,"
                + (blue ? 1 : 0) + "," + intake + "," + transfer + ","
                + (blue ? 3 : 1) + "," + (reset ? 1 : 0) + ",0";
    }

    private String checkpoint(String row, int checkpointId) {
        return row.substring(0, row.lastIndexOf(',') + 1) + checkpointId;
    }

    private ReplayOp.RobotFrame checkpointFrame(
            double time, int checkpointId, double x, double y, double heading) {
        String[] values = checkpoint(
                row(time, true, 0, 0, false), checkpointId).split(",");
        values[5] = Double.toString(x);
        values[6] = Double.toString(y);
        values[7] = Double.toString(heading);
        return new ReplayOp.RobotFrame(values);
    }

    private File write(String header, String... rows) throws IOException {
        File file = directory.newFile();
        try (FileWriter writer = new FileWriter(file)) {
            writer.write(header + "\n");
            for (String row : rows) writer.write(row + "\n");
        }
        return file;
    }

    @Test public void readsFlushedCsvBeforeWriterIsClosed() throws Exception {
        File file = directory.newFile();
        try (BufferedWriter writer = new BufferedWriter(new FileWriter(file))) {
            writer.write(RecordingFormat.CHECKPOINT_HEADER + "\n");
            writer.write(row(0, true, 0, 0, false) + "\n");
            writer.write(row(0.02, true, -1, 0, true) + "\n");
            writer.flush();
            List<ReplayOp.RobotFrame> frames = ReplayOp.loadRecording(file, true, false);
            assertEquals(2, frames.size());
            assertEquals(-1, frames.get(1).intakePower, 0);
            assertTrue(frames.get(1).poseReset);
        }
    }

    @Test public void redAllianceAndTransferAreLoaded() throws Exception {
        File file = write(RecordingFormat.CHECKPOINT_HEADER,
                row(0, false, 1, -1, false), row(0.02, false, 0, 0, false));
        List<ReplayOp.RobotFrame> frames = ReplayOp.loadRecording(file, false, true);
        assertFalse(frames.get(0).aimingAtBlue);
        assertEquals(-1, frames.get(0).transferPower, 0);
        assertEquals(1, frames.get(0).aimPipeline);
    }

    @Test public void missingFileReportsExactPath() {
        File missing = new File(directory.getRoot(), "missing.csv");
        IOException error = assertThrows(IOException.class,
                () -> ReplayOp.loadRecording(missing, true, false));
        assertTrue(error.getMessage().contains(missing.getAbsolutePath()));
    }

    @Test public void rejectsWrongAllianceAndAbsentRequiredTransfer() throws Exception {
        File file = write(RecordingFormat.CHECKPOINT_HEADER,
                row(0, true, 0, 1, false), row(0.02, true, 0, 0, false));
        assertThrows(IOException.class, () -> ReplayOp.loadRecording(file, false, true));
        assertThrows(IOException.class, () -> ReplayOp.loadRecording(file, true, false));
    }

    @Test public void rejectsOldFormatAndTruncatedRecording() throws Exception {
        File old = write("Time,X,Y", "0,9,9");
        File truncated = write(RecordingFormat.CHECKPOINT_HEADER, row(0, true, 0, 0, false), "0.02,9");
        assertThrows(IOException.class, () -> ReplayOp.loadRecording(old, true, false));
        assertThrows(IOException.class, () -> ReplayOp.loadRecording(truncated, true, false));
    }

    @Test public void rejectsBackwardTimeAndNoActiveRecording() throws Exception {
        File backwards = write(RecordingFormat.CHECKPOINT_HEADER,
                row(1, true, 0, 0, false), row(0, true, 0, 0, false));
        File empty = write(RecordingFormat.CHECKPOINT_HEADER);
        assertThrows(IOException.class, () -> ReplayOp.loadRecording(backwards, true, false));
        assertThrows(IOException.class, () -> ReplayOp.loadRecording(empty, true, false));
    }

    @Test public void rejectsNonFiniteVelocityBeforeDriving() throws Exception {
        String[] bad = row(0.02, true, 0, 0, false).split(",");
        bad[15] = "NaN";
        File file = write(RecordingFormat.CHECKPOINT_HEADER, row(0, true, 0, 0, false),
                String.join(",", bad), row(0.04, true, 0, 0, false));
        assertThrows(IOException.class, () -> ReplayOp.loadRecording(file, true, false));
    }

    @Test public void recoversOneTruncatedFinalRowWithoutChangingTheFile() throws Exception {
        File file = write(RecordingFormat.CHECKPOINT_HEADER,
                row(0, true, 0, 0, false), row(0.02, true, 0, 0, false));
        try (FileWriter writer = new FileWriter(file, true)) {
            writer.write("0.04,0.2,0.2,0.2"); // Interrupted write: no remaining columns or newline.
        }
        byte[] original = Files.readAllBytes(file.toPath());
        List<String> warnings = new ArrayList<>();
        List<ReplayOp.RobotFrame> frames = ReplayOp.loadRecording(file, true, false, warnings::add);
        assertEquals(2, frames.size());
        assertEquals(1, warnings.size());
        assertTrue(warnings.get(0).contains("line 4"));
        assertArrayEquals(original, Files.readAllBytes(file.toPath()));
    }

    @Test public void recoversOneFinalRowWithNonFiniteSensorValue() throws Exception {
        String[] invalid = row(0.04, true, 0, 0, false).split(",");
        invalid[17] = "NaN";
        File file = write(RecordingFormat.CHECKPOINT_HEADER,
                row(0, true, 0, 0, false), row(0.02, true, 0, 0, false),
                String.join(",", invalid));
        List<String> warnings = new ArrayList<>();
        assertEquals(2, ReplayOp.loadRecording(file, true, false, warnings::add).size());
        assertTrue(warnings.get(0).contains("Non-finite"));
    }

    @Test public void keepsCompleteFinalRowEvenWithoutNewline() throws Exception {
        File file = write(RecordingFormat.CHECKPOINT_HEADER,
                row(0, true, 0, 0, false), row(0.02, true, 0, 0, false));
        try (FileWriter writer = new FileWriter(file, true)) {
            writer.write(row(0.04, true, 0, 0, false));
        }
        List<String> warnings = new ArrayList<>();
        assertEquals(3, ReplayOp.loadRecording(file, true, false, warnings::add).size());
        assertTrue(warnings.isEmpty());
    }

    @Test public void rejectsTruncatedRowInMiddleAndMultipleBrokenFinalRows() throws Exception {
        for (String following : new String[]{row(0.06, true, 0, 0, false), "0.06,9"}) {
            File file = write(RecordingFormat.CHECKPOINT_HEADER,
                    row(0, true, 0, 0, false), row(0.02, true, 0, 0, false),
                    "0.04,9", following);
            assertThrows(IOException.class, () -> ReplayOp.loadRecording(file, true, false));
        }
    }

    @Test public void rejectsWrongAllianceAndUnavailableTransferEvenOnFinalRow() throws Exception {
        for (String last : new String[]{row(0.04, false, 0, 0, false),
                row(0.04, true, 0, 1, false)}) {
            File file = write(RecordingFormat.CHECKPOINT_HEADER,
                    row(0, true, 0, 0, false), row(0.02, true, 0, 0, false), last);
            assertThrows(IOException.class, () -> ReplayOp.loadRecording(file, true, false));
        }
    }

    @Test public void rejectsInvalidSensorRowsBeforeRecording() {
        for (int column : new int[]{5, 8, 15, 17}) {
            String[] values = row(0, true, 0, 0, false).split(",");
            values[column] = "NaN";
            assertThrows(NumberFormatException.class, () -> RecordingFormat.validateRow(values, values.length));
        }
        String[] invalidVoltage = row(0, true, 0, 0, false).split(",");
        invalidVoltage[8] = "0";
        assertThrows(NumberFormatException.class, () -> RecordingFormat.validateRow(invalidVoltage, invalidVoltage.length));
    }

    @Test public void manualFeedforwardMatchesRecordedSticks() throws Exception {
        File file = write(RecordingFormat.CHECKPOINT_HEADER,
                row(0, true, 0, 0, false), row(0.02, true, 0, 0, false));
        ReplayOp.RobotFrame frame = ReplayOp.loadRecording(file, true, false).get(0);
        // Commands are preserved even for field-centric driving; the loop chooses the frame.
        assertEquals(0.4, frame.driveForward, 0);
        assertEquals(-0.2, frame.driveStrafe, 0);
        assertEquals(0.1, frame.driveTurn, 0);
        assertTrue(frame.fieldCentric);
    }

    @Test public void readsLegacy25ColumnRecordingWithoutCheckpoints() throws Exception {
        String first = row(0, true, 0, 0, false);
        String second = row(0.02, true, -1, 0, true);
        File file = write(RecordingFormat.LEGACY_HEADER,
                first.substring(0, first.lastIndexOf(',')),
                second.substring(0, second.lastIndexOf(',')));
        List<ReplayOp.RobotFrame> frames = ReplayOp.loadRecording(file, true, false);
        assertEquals(0, frames.get(0).checkpointId);
        assertEquals(0, frames.get(1).checkpointId);
        assertTrue(frames.get(1).poseReset);
        assertEquals(-1, frames.get(1).intakePower, 0);
    }

    @Test public void loadsAutomaticallyNumberedCheckpointsAlongsideMechanismCommands() throws Exception {
        String first = row(0, true, 1, 0, false);
        String last = row(0.04, true, -1, 0, false);
        File file = write(RecordingFormat.CHECKPOINT_HEADER,
                checkpoint(first, 1),
                row(0.02, true, 0, 0, false),
                checkpoint(last, 2));
        List<ReplayOp.RobotFrame> frames = ReplayOp.loadRecording(file, true, false);
        assertEquals(1, frames.get(0).checkpointId);
        assertEquals(0, frames.get(1).checkpointId);
        assertEquals(2, frames.get(2).checkpointId);
        assertEquals(1, frames.get(0).intakePower, 0);
        assertEquals(-1, frames.get(2).intakePower, 0);
    }

    @Test public void rejectsInvalidCheckpointIdsBeforeRecordingAndInsideReplay() throws Exception {
        for (String flag : new String[]{"-1", "0.5", "1.0", "true", "", "NaN"}) {
            String[] values = row(0.02, true, 0, 0, false).split(",", -1);
            values[25] = flag;
            assertThrows(NumberFormatException.class, () -> RecordingFormat.validateRow(values, values.length));
            File file = write(RecordingFormat.CHECKPOINT_HEADER, row(0, true, 0, 0, false),
                    String.join(",", values), row(0.04, true, 0, 0, false));
            assertThrows(IOException.class, () -> ReplayOp.loadRecording(file, true, false));
        }
    }

    @Test public void rejectsSkippedOrRepeatedCheckpointIds() throws Exception {
        for (int invalidSecond : new int[]{1, 3}) {
            File file = write(RecordingFormat.CHECKPOINT_HEADER,
                    checkpoint(row(0, true, 0, 0, false), 1),
                    checkpoint(row(0.02, true, 0, 0, false), invalidSecond),
                    row(0.04, true, 0, 0, false));
            assertThrows(IOException.class, () -> ReplayOp.loadRecording(file, true, false));
        }
    }

    @Test public void convertsProofOfConceptWaitMarkersIntoNumberedCheckpoints() throws Exception {
        File file = write(RecordingFormat.WAIT_HEADER,
                checkpoint(row(0, true, 0, 0, false), 1),
                row(0.02, true, 0, 0, false),
                checkpoint(row(0.04, true, 0, 0, false), 1));
        List<ReplayOp.RobotFrame> frames = ReplayOp.loadRecording(file, true, false);
        assertEquals(1, frames.get(0).checkpointId);
        assertEquals(0, frames.get(1).checkpointId);
        assertEquals(2, frames.get(2).checkpointId);
    }

    @Test public void requiresRowWidthToMatchHeader() throws Exception {
        String fullRow = row(0, true, 0, 0, false);
        String legacyRow = fullRow.substring(0, fullRow.lastIndexOf(','));
        File newHeader = write(RecordingFormat.CHECKPOINT_HEADER, legacyRow, legacyRow);
        File oldHeader = write(RecordingFormat.LEGACY_HEADER, fullRow, fullRow);
        assertThrows(IOException.class, () -> ReplayOp.loadRecording(newHeader, true, false));
        assertThrows(IOException.class, () -> ReplayOp.loadRecording(oldHeader, true, false));
    }

    @Test public void waitPipelineUsesRecordedAllianceAndBasketRatherThanAimPipeline() {
        for (boolean blue : new boolean[]{true, false}) {
            for (double y : new double[]{71.99, 72, 100}) {
                String[] values = row(0, blue, 0, 0, false).split(",");
                values[6] = Double.toString(y);
                values[23] = "9"; // A stale aiming pipeline must not select the wait target.
                int expected = blue ? (y < 72 ? 3 : 4) : (y < 72 ? 1 : 2);
                assertEquals(expected, ReplayOp.waitPipeline(new ReplayOp.RobotFrame(values)));
            }
        }
    }

    @Test public void derivesReturnCyclesAndForwardSwitchFromCheckpointGeometry() {
        ReplayOp.CheckpointPlan plan = new ReplayOp.CheckpointPlan(Arrays.asList(
                checkpointFrame(1, 1, 20, 40, 1.5),
                checkpointFrame(5, 2, 21, 40.5, 1.52),
                checkpointFrame(9, 3, 19.5, 39.5, 1.48),
                checkpointFrame(12, 4, 120, 90, -1.5)));

        assertEquals(4, plan.checkpointCount());
        assertFalse(plan.nextLeavesCurrentPosition(0));
        assertTrue(plan.nextLeavesCurrentPosition(2));

        ReplayOp.CheckpointSegment earlySwitch = plan.findNextSwitch(0);
        assertEquals(3, earlySwitch.startId);
        assertEquals(4, earlySwitch.endId);

        ReplayOp.CheckpointSegment repeat = plan.findLatestReturnCycle(2);
        assertEquals(2, repeat.startId);
        assertEquals(3, repeat.endId);
    }

    @Test public void doesNotDeriveUnsafeSegmentsFromIncompatibleCheckpointPoses() {
        ReplayOp.CheckpointPlan plan = new ReplayOp.CheckpointPlan(Arrays.asList(
                checkpointFrame(1, 1, 20, 40, 1.5),
                checkpointFrame(5, 2, 30, 40, 1.5),
                checkpointFrame(9, 3, 40, 40, 1.5)));
        assertNull(plan.findLatestReturnCycle(2));
        assertNull(plan.findNextSwitch(2));
    }
    @Test public void loadsBothShooterVelocitiesAndStopsWithoutButtonEdges() throws Exception {
        File file = write(RecordingFormat.HEADER,
                row(0, true, 0, 0, false) + ",1700,4080",
                checkpoint(row(0.02, true, 1, 0, false), 1) + ",1800,4320",
                row(0.04, true, 0, 0, false) + ",0,0");
        List<ReplayOp.RobotFrame> frames = ReplayOp.loadRecording(file, true, false);
        assertEquals(1700, frames.get(0).shooterVelocity, 0);
        assertEquals(4080, frames.get(0).backspinVelocity, 0);
        assertEquals(1800, frames.get(1).shooterVelocity, 0);
        assertEquals(4320, frames.get(1).backspinVelocity, 0);
        assertEquals(1, frames.get(1).checkpointId);
        assertEquals(0, frames.get(2).shooterVelocity, 0);
        assertEquals(0, frames.get(2).backspinVelocity, 0);
        assertFalse(frames.get(0).aPressed);
    }

    @Test public void oldCheckpointRecordingsKeepBothShooterMotorsOff() throws Exception {
        File file = write(RecordingFormat.CHECKPOINT_HEADER,
                row(0, true, 0, 0, false), row(0.02, true, 0, 0, false));
        for (ReplayOp.RobotFrame frame : ReplayOp.loadRecording(file, true, false)) {
            assertEquals(0, frame.shooterVelocity, 0);
            assertEquals(0, frame.backspinVelocity, 0);
        }
    }

    @Test public void rejectsInvalidShooterPairsAndMismatchedNewHeader() throws Exception {
        String valid = row(0, true, 0, 0, false) + ",1000,2400";
        for (String pair : new String[]{"-1,2400", "1000,-1", "NaN,2400",
                "1000,Infinity", "0,2400", "1000,0"}) {
            String invalid = row(0.02, true, 0, 0, false) + "," + pair;
            assertThrows(NumberFormatException.class,
                    () -> RecordingFormat.validateRow(invalid.split(",")));
            File file = write(RecordingFormat.HEADER, valid, invalid,
                    row(0.04, true, 0, 0, false) + ",0,0");
            assertThrows(IOException.class, () -> ReplayOp.loadRecording(file, true, false));
        }
        File missing = write(RecordingFormat.HEADER,
                row(0, true, 0, 0, false), row(0.02, true, 0, 0, false));
        assertThrows(IOException.class, () -> ReplayOp.loadRecording(missing, true, false));
    }

    @Test public void liveAimOwnsRotationEvenWhenRecordedHeadingDisagrees() {
        assertEquals(0.2, ReplayOp.selectReplayTurn(true, 0.2, -0.5, -0.3), 0);
        assertEquals(-0.4, ReplayOp.selectReplayTurn(true, -0.4, 0.5, 0.3), 0);
        assertEquals(0, ReplayOp.selectReplayTurn(true, 0, 0.5, 0.3), 0);
        assertEquals(0.8, ReplayOp.selectReplayTurn(false, -0.4, 0.5, 0.3), 1e-9);
        assertEquals(1, ReplayOp.selectReplayTurn(false, 0, 0.9, 0.3), 0);
    }

}
