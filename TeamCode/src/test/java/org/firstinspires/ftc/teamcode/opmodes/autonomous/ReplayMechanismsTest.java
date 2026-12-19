package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import static org.junit.Assert.*;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.mechanisms.ShooterController;
import org.firstinspires.ftc.teamcode.mechanisms.IntakeRamp;
import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.RecordingFormat;
import org.junit.After;
import org.junit.Before;
import org.junit.Rule;
import org.junit.Test;
import org.junit.rules.TemporaryFolder;

import java.io.File;
import java.io.FileWriter;
import java.lang.reflect.Field;
import java.lang.reflect.Proxy;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/** CSV -> timeline -> real shooter controller, with motor commands captured. */
public class ReplayMechanismsTest {
    @Rule public TemporaryFolder directory = new TemporaryFolder();
    private final Map<Field, Object> originalConstants = new LinkedHashMap<>();
    private final ShooterController shooter = new ShooterController();
    private double shooterCommand;

    private void configure(String name, double value) throws Exception {
        Field field = Constants.class.getField(name);
        originalConstants.put(field, field.get(null));
        field.setDouble(null, value);
    }

    @Before public void initializeMechanisms() throws Exception {
        configure("SHOOTER_DISTANCE_1_CM", 100);
        configure("SHOOTER_DISTANCE_2_CM", 200);
        configure("SHOOTER_DISTANCE_3_CM", 300);
        configure("SHOOTER_VELOCITY_1", 1000);
        configure("SHOOTER_VELOCITY_2", 1500);
        configure("SHOOTER_VELOCITY_3", 2200);
        shooter.initialize(new HardwareMap(null, null) {
            @Override public <T> T get(Class<? extends T> type, String name) {
                switch (name) {
                    case "shooter": return type.cast(motor());
                    default: throw new AssertionError("Unexpected hardware: " + name);
                }
            }
        });
    }

    private DcMotorEx motor() {
        return (DcMotorEx) Proxy.newProxyInstance(DcMotorEx.class.getClassLoader(),
                new Class<?>[]{DcMotorEx.class}, (proxy, method, args) -> {
                    if (method.getName().equals("setVelocity") || method.getName().equals("setPower")) {
                        double command = method.getName().equals("setPower") ? 0 : (Double) args[0];
                        shooterCommand = command;
                    }
                    return null;
                });
    }

    @After public void restoreConstants() throws Exception {
        for (Map.Entry<Field, Object> entry : originalConstants.entrySet()) {
            entry.getKey().set(null, entry.getValue());
        }
    }

    private String row(double time, boolean wait, double velocity) {
        return time + ",0,0,0,0,9,9,0,13,0,0,0,0,0,0,0,0,0,0,0,1,0,0,3,0,"
                + (wait ? 1 : 0) + "," + (velocity > 0 ? 1 : 0) + "," + velocity + ",0,0";
    }

    private List<ReplayOp.RobotFrame> load(String... rows) throws Exception {
        File file = directory.newFile();
        try (FileWriter writer = new FileWriter(file)) {
            writer.write(RecordingFormat.HEADER + "\n");
            for (String row : rows) writer.write(row + "\n");
        }
        return ReplayOp.loadRecording(file, true, false);
    }

    private void assertCommands(double velocity) {
        assertEquals(velocity, shooterCommand, 1e-9);
    }

    @Test public void rampHoldsPreviousPositionDuringWaitAndAppliesMarkerAfterResume() throws Exception {
        double[] position = {Double.NaN};
        Servo rampServo = (Servo) Proxy.newProxyInstance(Servo.class.getClassLoader(),
                new Class<?>[]{Servo.class}, (proxy, method, args) -> {
                    if ("setPosition".equals(method.getName())) position[0] = (Double) args[0];
                    return null;
                });
        IntakeRamp ramp = new IntakeRamp();
        ramp.initialize(new HardwareMap(null, null) {
            @Override public <T> T get(Class<? extends T> type, String name) {
                assertEquals("intakeRamp", name);
                return type.cast(rampServo);
            }
        });
        for (boolean detected : new boolean[]{true, false}) {
            String deployed = row(0, false, 0);
            deployed = deployed.substring(0, deployed.lastIndexOf(',')) + ",1";
            List<ReplayOp.RobotFrame> frames = load(deployed, row(1, true, 0));
            ReplayTimeline timeline = new ReplayTimeline(frames);
            while (timeline.advance(10)) {
                ReplayOp.applyIntakeRampFrame(ramp, frames.get(timeline.frameIndex()), timeline.isWaiting());
            }
            assertTrue(timeline.isWaiting());
            assertTrue(ramp.isDeployed());
            assertEquals(Constants.INTAKE_RAMP_DEPLOYED_POSITION, position[0], 0);
            assertTrue(timeline.finishWait(detected ? 11 : 13, detected));
            ReplayOp.applyIntakeRampFrame(ramp, frames.get(1), false);
            assertFalse(ramp.isDeployed());
            assertEquals(Constants.INTAKE_RAMP_RETRACTED_POSITION, position[0], 0);
        }
    }

    @Test public void recordedSpeedsAreIgnoredWhileMotorTracksLiveDistance() throws Exception {
        List<ReplayOp.RobotFrame> frames = load(row(0, false, 1000),
                row(1, false, 2000));
        shooter.observeDistance(150);
        ReplayOp.applyShooterFrame(shooter, frames.get(0), false);
        assertCommands(1250);
        // A different recorded speed must have no effect at the same live distance.
        ReplayOp.applyShooterFrame(shooter, frames.get(1), false);
        assertCommands(1250);
        shooter.observeDistance(300);
        shooter.update();
        assertCommands(2200);
        Constants.SHOOTER_VELOCITY_3 = 2400;
        shooter.update();
        assertCommands(2400);
        shooter.turnOff();
        assertCommands(0);
    }

    @Test public void detectionAndTimeoutKeepShooterEnabledWhileLiveTargetsChangeDuringWait() throws Exception {
        for (boolean detected : new boolean[]{true, false}) {
            List<ReplayOp.RobotFrame> frames = load(row(0, false, 1000),
                    row(1, true, 1800), row(2, false, 0));
            ReplayTimeline timeline = new ReplayTimeline(frames);
            shooter.observeDistance(100);
            // Simulate a slow loop that passes both the marker and the recording's end.
            while (timeline.advance(10)) {
                ReplayOp.applyShooterFrame(shooter, frames.get(timeline.frameIndex()), timeline.isWaiting());
            }
            assertTrue(timeline.isWaiting());
            assertEquals(1, timeline.frameIndex());
            assertCommands(1000);
            shooter.observeDistance(200);
            shooter.update();
            assertCommands(1500);
            assertFalse(timeline.finishWait(10.5, false));
            double resumeTime = detected ? 11 : 13;
            assertTrue(timeline.finishWait(resumeTime, detected));
            ReplayOp.applyShooterFrame(shooter, frames.get(1), false);
            assertCommands(1500);
            assertFalse(timeline.advance(resumeTime));
            assertTrue(timeline.advance(resumeTime + 1));
            ReplayOp.applyShooterFrame(shooter, frames.get(2), false);
            assertCommands(0);
        }
    }

    @Test public void firstWaitMarkerKeepsMotorOffUntilResume() throws Exception {
        List<ReplayOp.RobotFrame> frames = load(row(0, true, 1700), row(1, false, 0));
        ReplayTimeline timeline = new ReplayTimeline(frames);
        shooter.observeDistance(300);
        assertTrue(timeline.advance(0));
        ReplayOp.applyShooterFrame(shooter, frames.get(0), timeline.isWaiting());
        shooter.update();
        assertCommands(0);
        assertTrue(timeline.finishWait(1, true));
        ReplayOp.applyShooterFrame(shooter, frames.get(0), false);
        assertCommands(2200);
    }

    @Test public void recordedStopAtWaitMarkerAppliesOnlyAfterDetectionOrTimeout() throws Exception {
        for (boolean detected : new boolean[]{true, false}) {
            List<ReplayOp.RobotFrame> frames = load(row(0, false, 1700), row(1, true, 0));
            ReplayTimeline timeline = new ReplayTimeline(frames);
            shooter.observeDistance(100);
            while (timeline.advance(10)) {
                ReplayOp.applyShooterFrame(shooter, frames.get(timeline.frameIndex()), timeline.isWaiting());
            }
            assertTrue(timeline.isWaiting());
            assertCommands(1000);
            shooter.observeDistance(150);
            shooter.update();
            assertCommands(1250);
            assertTrue(timeline.finishWait(detected ? 11 : 13, detected));
            ReplayOp.applyShooterFrame(shooter, frames.get(1), false);
            assertCommands(0);
            shooter.observeDistance(300);
            shooter.update();
            assertCommands(0);
        }
    }

    @Test public void recordedStartAndStopUseStateWithoutRequiringRecordedButtonEdges() throws Exception {
        List<ReplayOp.RobotFrame> frames = load(row(0, false, 0),
                row(1, false, 1700), row(2, false, 0));
        shooter.observeDistance(100);
        ReplayOp.applyShooterFrame(shooter, frames.get(0), false);
        assertCommands(0);
        assertFalse(frames.get(1).aPressed);
        ReplayOp.applyShooterFrame(shooter, frames.get(1), false);
        assertCommands(1000);
        assertFalse(frames.get(2).bPressed);
        ReplayOp.applyShooterFrame(shooter, frames.get(2), false);
        assertCommands(0);
    }

    @Test public void invalidLivePositionDuringWaitStopsOutputsAndRecoversWithinRecordedOnInterval() throws Exception {
        List<ReplayOp.RobotFrame> frames = load(row(0, false, 1700), row(1, true, 0));
        ReplayTimeline timeline = new ReplayTimeline(frames);
        shooter.observeDistance(100);
        while (timeline.advance(10)) {
            ReplayOp.applyShooterFrame(shooter, frames.get(timeline.frameIndex()), timeline.isWaiting());
        }
        shooter.observeDistance(Double.NaN);
        shooter.update();
        assertCommands(0);
        shooter.observeDistance(200);
        shooter.update();
        assertCommands(1500);
        assertTrue(timeline.finishWait(11, true));
        ReplayOp.applyShooterFrame(shooter, frames.get(1), false);
        assertCommands(0);
    }
}
