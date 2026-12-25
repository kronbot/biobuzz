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
import java.nio.file.Files;

public class ReplayOpTest {
    @Rule public TemporaryFolder directory = new TemporaryFolder();

    private String row(double time, boolean blue, double intake, double transfer, boolean reset) {
        return time + ",0.2,0.2,0.2,0.2,9,9,1.5708,13,0.4,-0.2,0.1,0,0,0,10,0,0,1,0,"
                + (blue ? 1 : 0) + "," + intake + "," + transfer + ","
                + (blue ? 3 : 1) + "," + (reset ? 1 : 0) + ",0";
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
            writer.write(RecordingFormat.WAIT_HEADER + "\n");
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
        File file = write(RecordingFormat.WAIT_HEADER,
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
        File file = write(RecordingFormat.WAIT_HEADER,
                row(0, true, 0, 1, false), row(0.02, true, 0, 0, false));
        assertThrows(IOException.class, () -> ReplayOp.loadRecording(file, false, true));
        assertThrows(IOException.class, () -> ReplayOp.loadRecording(file, true, false));
    }

    @Test public void rejectsOldFormatAndTruncatedRecording() throws Exception {
        File old = write("Time,X,Y", "0,9,9");
        File truncated = write(RecordingFormat.WAIT_HEADER, row(0, true, 0, 0, false), "0.02,9");
        assertThrows(IOException.class, () -> ReplayOp.loadRecording(old, true, false));
        assertThrows(IOException.class, () -> ReplayOp.loadRecording(truncated, true, false));
    }

    @Test public void rejectsBackwardTimeAndNoActiveRecording() throws Exception {
        File backwards = write(RecordingFormat.WAIT_HEADER,
                row(1, true, 0, 0, false), row(0, true, 0, 0, false));
        File empty = write(RecordingFormat.WAIT_HEADER);
        assertThrows(IOException.class, () -> ReplayOp.loadRecording(backwards, true, false));
        assertThrows(IOException.class, () -> ReplayOp.loadRecording(empty, true, false));
    }

    @Test public void rejectsNonFiniteVelocityBeforeDriving() throws Exception {
        String[] bad = row(0.02, true, 0, 0, false).split(",");
        bad[15] = "NaN";
        File file = write(RecordingFormat.WAIT_HEADER, row(0, true, 0, 0, false),
                String.join(",", bad), row(0.04, true, 0, 0, false));
        assertThrows(IOException.class, () -> ReplayOp.loadRecording(file, true, false));
    }

    @Test public void recoversOneTruncatedFinalRowWithoutChangingTheFile() throws Exception {
        File file = write(RecordingFormat.WAIT_HEADER,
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
        File file = write(RecordingFormat.WAIT_HEADER,
                row(0, true, 0, 0, false), row(0.02, true, 0, 0, false),
                String.join(",", invalid));
        List<String> warnings = new ArrayList<>();
        assertEquals(2, ReplayOp.loadRecording(file, true, false, warnings::add).size());
        assertTrue(warnings.get(0).contains("Non-finite"));
    }

    @Test public void keepsCompleteFinalRowEvenWithoutNewline() throws Exception {
        File file = write(RecordingFormat.WAIT_HEADER,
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
            File file = write(RecordingFormat.WAIT_HEADER,
                    row(0, true, 0, 0, false), row(0.02, true, 0, 0, false),
                    "0.04,9", following);
            assertThrows(IOException.class, () -> ReplayOp.loadRecording(file, true, false));
        }
    }

    @Test public void rejectsWrongAllianceAndUnavailableTransferEvenOnFinalRow() throws Exception {
        for (String last : new String[]{row(0.04, false, 0, 0, false),
                row(0.04, true, 0, 1, false)}) {
            File file = write(RecordingFormat.WAIT_HEADER,
                    row(0, true, 0, 0, false), row(0.02, true, 0, 0, false), last);
            assertThrows(IOException.class, () -> ReplayOp.loadRecording(file, true, false));
        }
    }

    @Test public void rejectsInvalidSensorRowsBeforeRecording() {
        for (int column : new int[]{5, 8, 15, 17}) {
            String[] values = row(0, true, 0, 0, false).split(",");
            values[column] = "NaN";
            assertThrows(NumberFormatException.class, () -> RecordingFormat.validateRow(values, RecordingFormat.WAIT_COLUMN_COUNT));
        }
        String[] invalidVoltage = row(0, true, 0, 0, false).split(",");
        invalidVoltage[8] = "0";
        assertThrows(NumberFormatException.class, () -> RecordingFormat.validateRow(invalidVoltage, RecordingFormat.WAIT_COLUMN_COUNT));
    }

    @Test public void manualFeedforwardMatchesRecordedSticks() throws Exception {
        File file = write(RecordingFormat.WAIT_HEADER,
                row(0, true, 0, 0, false), row(0.02, true, 0, 0, false));
        ReplayOp.RobotFrame frame = ReplayOp.loadRecording(file, true, false).get(0);
        // Commands are preserved even for field-centric driving; the loop chooses the frame.
        assertEquals(0.4, frame.driveForward, 0);
        assertEquals(-0.2, frame.driveStrafe, 0);
        assertEquals(0.1, frame.driveTurn, 0);
        assertTrue(frame.fieldCentric);
    }

    @Test public void readsLegacy25ColumnRecordingWithoutWaitMarkers() throws Exception {
        String first = row(0, true, 0, 0, false);
        String second = row(0.02, true, -1, 0, true);
        File file = write(RecordingFormat.LEGACY_HEADER,
                first.substring(0, first.lastIndexOf(',')),
                second.substring(0, second.lastIndexOf(',')));
        List<ReplayOp.RobotFrame> frames = ReplayOp.loadRecording(file, true, false);
        assertFalse(frames.get(0).waitForAprilTag);
        assertFalse(frames.get(1).waitForAprilTag);
        assertTrue(frames.get(1).poseReset);
        assertEquals(-1, frames.get(1).intakePower, 0);
    }

    @Test public void loadsMultipleWaitMarkersAlongsideMechanismCommands() throws Exception {
        String first = row(0, true, 1, 0, false);
        String last = row(0.04, true, -1, 0, false);
        File file = write(RecordingFormat.WAIT_HEADER,
                first.substring(0, first.length() - 1) + "1",
                row(0.02, true, 0, 0, false),
                last.substring(0, last.length() - 1) + "1");
        List<ReplayOp.RobotFrame> frames = ReplayOp.loadRecording(file, true, false);
        assertTrue(frames.get(0).waitForAprilTag);
        assertFalse(frames.get(1).waitForAprilTag);
        assertTrue(frames.get(2).waitForAprilTag);
        assertEquals(1, frames.get(0).intakePower, 0);
        assertEquals(-1, frames.get(2).intakePower, 0);
    }

    @Test public void rejectsInvalidWaitMarkersBeforeRecordingAndInsideReplay() throws Exception {
        for (String flag : new String[]{"-1", "2", "0.5", "1.0", "true", "", "NaN"}) {
            String[] values = row(0.02, true, 0, 0, false).split(",", -1);
            values[25] = flag;
            assertThrows(NumberFormatException.class, () -> RecordingFormat.validateRow(values, RecordingFormat.WAIT_COLUMN_COUNT));
            File file = write(RecordingFormat.WAIT_HEADER, row(0, true, 0, 0, false),
                    String.join(",", values), row(0.04, true, 0, 0, false));
            assertThrows(IOException.class, () -> ReplayOp.loadRecording(file, true, false));
        }
    }

    @Test public void requiresRowWidthToMatchHeader() throws Exception {
        String fullRow = row(0, true, 0, 0, false);
        String legacyRow = fullRow.substring(0, fullRow.lastIndexOf(','));
        File newHeader = write(RecordingFormat.WAIT_HEADER, legacyRow, legacyRow);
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
    private String shooterRow(double time, boolean enabled, double velocity, boolean wait, boolean reset) {
        return feederRow(time, enabled, velocity, wait, reset, 0);
    }

    private String feederRow(double time, boolean enabled, double velocity, boolean wait,
                             boolean reset, double feederPower) {
        String[] values = row(time, true, 0, 0, reset).split(",");
        values[25] = wait ? "1" : "0";
        return String.join(",", values) + "," + (enabled ? 1 : 0) + "," + velocity
                + "," + feederPower;
    }

    private String checkpointRow(double time, int checkpointId) {
        return shooterRow(time, false, 0, false, false) + "," + checkpointId;
    }

    @Test public void loads29ColumnMotorSetpointsAndLeavesLegacyMechanismsOff() throws Exception {
        File file = write(RecordingFormat.HEADER,
                shooterRow(0, false, 0, false, false),
                feederRow(0.02, true, 1600, false, false, 0.8),
                shooterRow(0.04, false, 0, false, false));
        List<ReplayOp.RobotFrame> frames = ReplayOp.loadRecording(file, true, false);
        assertFalse(frames.get(0).shooterEnabled);
        assertEquals(1600, frames.get(1).shooterTargetVelocity, 0);
        assertTrue(frames.get(1).shooterEnabled);
        assertEquals(0.8, frames.get(1).feederPower, 0);
        assertEquals(0, frames.get(2).shooterTargetVelocity, 0);
        for (boolean legacy : new boolean[]{true, false}) {
            String old = row(0, true, 0, 0, false);
            String old2 = row(1, true, 0, 0, false);
            if (legacy) {
                old = old.substring(0, old.lastIndexOf(','));
                old2 = old2.substring(0, old2.lastIndexOf(','));
            }
            List<ReplayOp.RobotFrame> oldFrames = ReplayOp.loadRecording(write(
                    legacy ? RecordingFormat.LEGACY_HEADER : RecordingFormat.WAIT_HEADER,
                    old, old2), true, false);
            assertFalse(oldFrames.get(0).shooterEnabled);
            assertEquals(0, oldFrames.get(1).shooterTargetVelocity, 0);
            assertEquals(0, oldFrames.get(1).feederPower, 0);
        }

        String oldShooterRow = shooterRow(0, true, 1600, false, false);
        oldShooterRow = oldShooterRow.substring(0, oldShooterRow.lastIndexOf(','));
        String oldShooterRow2 = shooterRow(1, false, 0, false, false);
        oldShooterRow2 = oldShooterRow2.substring(0, oldShooterRow2.lastIndexOf(','));
        List<ReplayOp.RobotFrame> shooterFrames = ReplayOp.loadRecording(write(
                RecordingFormat.SHOOTER_HEADER, oldShooterRow, oldShooterRow2), true, false);
        assertTrue(shooterFrames.get(0).shooterEnabled);
        assertEquals(0, shooterFrames.get(0).feederPower, 0);
    }

    @Test public void rejectsInvalidShooterFieldsAndHeaderWidths() throws Exception {
        for (String[] pair : new String[][]{{"2", "1000"}, {"1.0", "1000"},
                {"1", "0"}, {"1", "-1"}, {"0", "1000"}, {"1", "NaN"},
                {"1", "Infinity"}}) {
            String[] values = shooterRow(0.02, true, 1000, false, false).split(",");
            values[26] = pair[0]; values[27] = pair[1];
            assertThrows(NumberFormatException.class, () -> RecordingFormat.validateRow(values));
            File file = write(RecordingFormat.HEADER,
                    shooterRow(0, false, 0, false, false), String.join(",", values),
                    shooterRow(0.04, false, 0, false, false));
            assertThrows(IOException.class, () -> ReplayOp.loadRecording(file, true, false));
        }
        File mismatch = write(RecordingFormat.HEADER,
                row(0, true, 0, 0, false), row(1, true, 0, 0, false));
        assertThrows(IOException.class, () -> ReplayOp.loadRecording(mismatch, true, false));
    }

    @Test public void rejectsInvalidFeederPower() throws Exception {
        for (String power : new String[]{"-1.01", "1.01", "NaN", "Infinity"}) {
            String[] values = shooterRow(0.02, true, 1000, false, false).split(",");
            values[28] = power;
            assertThrows(NumberFormatException.class, () -> RecordingFormat.validateRow(values));
        }
        String[] shooterOff = shooterRow(0.02, false, 0, false, false).split(",");
        shooterOff[28] = "0.8";
        assertThrows(NumberFormatException.class,
                () -> RecordingFormat.validateRow(shooterOff));
    }

    @Test public void holdsPreMarkerEnabledStateThroughWaitAndAppliesMarkerAfterResume() {
        for (boolean detected : new boolean[]{true, false}) {
            org.firstinspires.ftc.teamcode.mechanisms.ShooterController shooter =
                    new org.firstinspires.ftc.teamcode.mechanisms.ShooterController();
            ReplayOp.RobotFrame before = new ReplayOp.RobotFrame(
                    shooterRow(0, true, 1500, false, false).split(","));
            ReplayOp.RobotFrame marker = new ReplayOp.RobotFrame(
                    shooterRow(1, false, 0, true, false).split(","));
            shooter.observeDistance(200);
            double expected = org.firstinspires.ftc.teamcode.mechanisms.ShooterController.velocityForDistance(200);
            ReplayTimeline timeline = new ReplayTimeline(java.util.Arrays.asList(before, marker));
            assertTrue(timeline.advance(10));
            ReplayOp.applyShooterFrame(shooter, before, timeline.isWaiting());
            assertTrue(timeline.advance(10));
            ReplayOp.applyShooterFrame(shooter, marker, timeline.isWaiting());
            assertEquals(expected, shooter.getTargetVelocity(), 0);
            shooter.update();
            assertFalse(timeline.finishWait(11, false));
            assertEquals(expected, shooter.getTargetVelocity(), 0);
            assertTrue(timeline.finishWait(detected ? 11 : 13, detected));
            ReplayOp.applyShooterFrame(shooter, marker, false);
            assertFalse(shooter.isOn());
        }
    }

    @Test public void firstMarkerCannotStartShooterUntilWaitFinishes() {
        org.firstinspires.ftc.teamcode.mechanisms.ShooterController shooter =
                new org.firstinspires.ftc.teamcode.mechanisms.ShooterController();
        ReplayOp.RobotFrame marker = new ReplayOp.RobotFrame(
                shooterRow(0, true, 1500, true, false).split(","));
        shooter.observeDistance(200);
        double expected = org.firstinspires.ftc.teamcode.mechanisms.ShooterController.velocityForDistance(200);
        ReplayTimeline timeline = new ReplayTimeline(java.util.Arrays.asList(marker, marker));
        assertTrue(timeline.advance(0));
        ReplayOp.applyShooterFrame(shooter, marker, timeline.isWaiting());
        assertFalse(shooter.isOn());
        assertTrue(timeline.finishWait(1, true));
        ReplayOp.applyShooterFrame(shooter, marker, false);
        assertEquals(expected, shooter.getTargetVelocity(), 0);
    }
    @Test public void liveAimOwnsRotationEvenWhenRecordedHeadingDisagrees() {
        assertEquals(0.2, ReplayOp.selectReplayTurn(true, 0.2, -0.5, -0.3), 0);
        assertEquals(-0.4, ReplayOp.selectReplayTurn(true, -0.4, 0.5, 0.3), 0);
        assertEquals(0, ReplayOp.selectReplayTurn(true, 0, 0.5, 0.3), 0);
        assertEquals(0.8, ReplayOp.selectReplayTurn(false, -0.4, 0.5, 0.3), 1e-9);
        assertEquals(1, ReplayOp.selectReplayTurn(false, 0, 0.9, 0.3), 0);
    }

    @Test public void loadsCheckpointRecordingsWithCurrentMechanismFields() throws Exception {
        File file = write(RecordingFormat.CHECKPOINT_HEADER,
                checkpointRow(0, 1), checkpointRow(1, 0), checkpointRow(2, 2));
        List<ReplayOp.RobotFrame> frames = ReplayOp.loadRecording(file, true, false);
        assertEquals(1, frames.get(0).checkpointId);
        assertEquals(0, frames.get(1).checkpointId);
        assertEquals(2, frames.get(2).checkpointId);
        assertEquals(RecordingFormat.CHECKPOINT_COLUMN_COUNT,
                RecordingFormat.CHECKPOINT_HEADER.split(",").length);
    }

    @Test public void rejectsNonSequentialCheckpointIds() throws Exception {
        File file = write(RecordingFormat.CHECKPOINT_HEADER,
                checkpointRow(0, 1), checkpointRow(1, 3));
        assertThrows(IOException.class, () -> ReplayOp.loadRecording(file, true, false));
    }

    @Test public void checkpointPlanFindsReturnCyclesAndNextSwitch() {
        String[] first = checkpointRow(0, 1).split(",");
        String[] second = checkpointRow(1, 2).split(",");
        String[] third = checkpointRow(2, 3).split(",");
        second[5] = "20";
        second[6] = "9";
        third[5] = "9";
        third[6] = "9";
        List<ReplayOp.RobotFrame> frames = java.util.Arrays.asList(
                new ReplayOp.RobotFrame(first, 1),
                new ReplayOp.RobotFrame(second, 2),
                new ReplayOp.RobotFrame(third, 3));
        ReplayOp.CheckpointPlan plan = new ReplayOp.CheckpointPlan(frames);
        assertTrue(plan.hasCheckpoints());
        assertEquals(3, plan.checkpointCount());
        assertTrue(plan.nextLeavesCurrentPosition(0));
        assertEquals(1, plan.sequential(0).startId);
    }

    @Test public void checkpointPlanIdentifiesADeferredLocalCycle() {
        String[] before = checkpointRow(0, 1).split(",");
        String[] after = checkpointRow(1, 2).split(",");
        String[] nextHive = checkpointRow(2, 3).split(",");
        after[5] = "9";
        after[6] = "9";
        nextHive[5] = "20";
        nextHive[6] = "9";
        ReplayOp.CheckpointPlan plan = new ReplayOp.CheckpointPlan(java.util.Arrays.asList(
                new ReplayOp.RobotFrame(before, 1),
                new ReplayOp.RobotFrame(after, 2),
                new ReplayOp.RobotFrame(nextHive, 3)));
        assertTrue(plan.hasLocalCycles());
        assertNotNull(plan.localCycle(0));
        assertFalse(plan.nextLeavesCurrentPosition(0));
        assertEquals(1, plan.localCycle(0).startId);
        assertEquals(2, plan.localCycle(0).endId);
    }

    @Test public void rejectsCheckpointHeadersInsteadOfInterpretingThemAsWaitMarkers() throws Exception {
        for (String header : new String[]{RecordingFormat.LEGACY_HEADER + ",CheckpointId",
                RecordingFormat.LEGACY_HEADER + ",CheckpointId,ShooterVelocity"}) {
            File file = write(header, row(0, true, 0, 0, false), row(1, true, 0, 0, false));
            IOException error = assertThrows(IOException.class,
                    () -> ReplayOp.loadRecording(file, true, false));
            assertTrue(error.getMessage().contains("record again"));
        }
    }

}
