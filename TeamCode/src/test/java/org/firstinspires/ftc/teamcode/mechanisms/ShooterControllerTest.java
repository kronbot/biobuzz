package org.firstinspires.ftc.teamcode.mechanisms;

import static org.junit.Assert.*;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.KronBot;
import org.firstinspires.ftc.teamcode.utils.Constants;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;
import java.lang.reflect.Proxy;

public class ShooterControllerTest {
    private final double[] original = {Constants.SHOOTER_DISTANCE_1_CM, Constants.SHOOTER_DISTANCE_2_CM,
            Constants.SHOOTER_DISTANCE_3_CM, Constants.SHOOTER_VELOCITY_1, Constants.SHOOTER_VELOCITY_2,
            Constants.SHOOTER_VELOCITY_3, Constants.SHOOTER_KP, Constants.SHOOTER_KI,
            Constants.SHOOTER_KD, Constants.SHOOTER_KF};
    private final boolean custom = Constants.SHOOTER_CUSTOM_PIDF_ENABLED;
    private double command;
    private double power;
    private DcMotor.RunMode mode;
    private DcMotor.ZeroPowerBehavior zeroBehavior;
    private double[] gains;
    private ShooterController shooter;

    @Before public void configure() {
        Constants.SHOOTER_DISTANCE_1_CM = 100;
        Constants.SHOOTER_DISTANCE_2_CM = 200;
        Constants.SHOOTER_DISTANCE_3_CM = 300;
        Constants.SHOOTER_VELOCITY_1 = 1000;
        Constants.SHOOTER_VELOCITY_2 = 1500;
        Constants.SHOOTER_VELOCITY_3 = 2200;
        Constants.SHOOTER_CUSTOM_PIDF_ENABLED = false;
        shooter = new ShooterController();
        shooter.initialize(hardware());
    }

    private HardwareMap hardware() {
        DcMotorEx motor = (DcMotorEx) Proxy.newProxyInstance(DcMotorEx.class.getClassLoader(),
                new Class<?>[]{DcMotorEx.class}, (proxy, method, args) -> {
                    switch (method.getName()) {
                        case "setVelocity": command = (Double) args[0]; break;
                        case "setPower": power = (Double) args[0]; command = 0; break;
                        case "getPower": return power;
                        case "getVelocity": return 900.0;
                        case "setMode": mode = (DcMotor.RunMode) args[0]; break;
                        case "setZeroPowerBehavior": zeroBehavior = (DcMotor.ZeroPowerBehavior) args[0]; break;
                        case "setVelocityPIDFCoefficients":
                            gains = new double[]{(Double) args[0], (Double) args[1],
                                    (Double) args[2], (Double) args[3]}; break;
                    }
                    return null;
                });
        return new HardwareMap(null, null) {
            @Override public <T> T get(Class<? extends T> type, String name) {
                assertEquals(DcMotorEx.class, type);
                assertEquals("shooter", name);
                return type.cast(motor);
            }
        };
    }

    @After public void restore() {
        Constants.SHOOTER_DISTANCE_1_CM = original[0];
        Constants.SHOOTER_DISTANCE_2_CM = original[1];
        Constants.SHOOTER_DISTANCE_3_CM = original[2];
        Constants.SHOOTER_VELOCITY_1 = original[3];
        Constants.SHOOTER_VELOCITY_2 = original[4];
        Constants.SHOOTER_VELOCITY_3 = original[5];
        Constants.SHOOTER_KP = original[6]; Constants.SHOOTER_KI = original[7];
        Constants.SHOOTER_KD = original[8]; Constants.SHOOTER_KF = original[9];
        Constants.SHOOTER_CUSTOM_PIDF_ENABLED = custom;
    }

    @Test public void usesEncoderFloatAndDefaultGainsUntilCustomPidfEnabled() {
        assertEquals(DcMotor.RunMode.RUN_USING_ENCODER, mode);
        assertEquals(DcMotor.ZeroPowerBehavior.FLOAT, zeroBehavior);
        assertNull(gains);
        assertEquals(0, command, 0);
        Constants.SHOOTER_CUSTOM_PIDF_ENABLED = true;
        Constants.SHOOTER_KP = 12; Constants.SHOOTER_KI = 1;
        Constants.SHOOTER_KD = 2; Constants.SHOOTER_KF = 15;
        shooter.initialize(hardware());
        assertArrayEquals(new double[]{12, 1, 2, 15}, gains, 0);
    }

    @Test public void interpolatesAllPointsAndClampsOutsideCalibration() {
        double[] distances = {0, 100, 150, 200, 250, 300, 500};
        double[] velocities = {1000, 1000, 1250, 1500, 1850, 2200, 2200};
        for (int i = 0; i < distances.length; i++)
            assertEquals(velocities[i], ShooterController.velocityForDistance(distances[i]), 1e-9);
    }

    @Test public void crossLatchesCircleWinsAndVelocityTracksDistance() {
        shooter.handleButtons(true, false, 100);
        assertEquals(1000, command, 0);
        shooter.handleButtons(false, false, 250);
        assertEquals(1850, command, 0);
        shooter.handleButtons(true, false, 250);
        assertTrue(shooter.isOn());
        assertEquals(900, shooter.getMeasuredVelocity(), 0);
        shooter.handleButtons(true, true, 200);
        assertFalse(shooter.isOn());
        assertEquals(0, command, 0);
        shooter.handleButtons(false, false, 100);
        assertFalse(shooter.isOn());
    }

    @Test public void velocityToggleHoldsFixedTargetAndReturnsToLiveDistance() {
        shooter.handleButtons(true, false, false, 100);
        shooter.handleButtons(false, false, true, 200);
        assertEquals(1750, command, 0);
        shooter.handleButtons(false, false, false, 300);
        shooter.update();
        assertEquals(1750, command, 0);
        shooter.handleButtons(false, false, true, 250);
        assertEquals(1850, command, 0);
        shooter.handleButtons(false, false, false, 100);
        assertEquals(1000, command, 0);
    }

    @Test public void velocityToggleCannotStartShooterAndStopPreservesSelectedMode() {
        shooter.handleButtons(false, false, true, 100);
        assertFalse(shooter.isOn());
        shooter.handleButtons(true, false, false, 100);
        assertEquals(1000, command, 0);
        shooter.handleButtons(false, false, true, 100);
        assertEquals(1750, command, 0);
        shooter.handleButtons(true, true, true, 200);
        assertFalse(shooter.isOn());
        assertEquals(0, command, 0);
        shooter.handleButtons(true, false, false, 200);
        assertEquals(1750, command, 0);
        shooter.handleButtons(false, false, true, 200);
        assertEquals(1500, command, 0);
        shooter.turnOff();
        shooter.handleButtons(true, false, false, 200);
        assertEquals(1500, command, 0);
    }

    @Test public void initializationResetsSelectedModeToAutomatic() {
        shooter.handleButtons(true, false, false, 100);
        shooter.handleButtons(false, false, true, 100);
        assertEquals(1750, command, 0);
        shooter.initialize(hardware());
        assertFalse(shooter.isOn());
        shooter.handleButtons(true, false, false, 200);
        assertEquals(1500, command, 0);
    }

    @Test public void fixedVelocityDoesNotDependOnPositionOrCalibration() {
        shooter.handleButtons(true, false, false, 100);
        shooter.handleButtons(false, false, true, 100);
        Constants.SHOOTER_VELOCITY_1 = 0;
        shooter.handleButtons(false, false, false, Double.NaN);
        assertEquals(1750, command, 0);
        shooter.handleButtons(false, false, true, Double.NaN);
        assertFalse(shooter.isOn());
        assertEquals(0, command, 0);
    }

    @Test public void invalidPositionAndCalibrationCancelUntilNewCrossPress() {
        shooter.turnOn(100);
        shooter.handleButtons(false, false, Double.NaN);
        assertFalse(shooter.isOn());
        assertTrue(shooter.getStatus().contains("position"));
        shooter.handleButtons(false, false, 100);
        assertFalse(shooter.isOn());
        shooter.handleButtons(true, false, 100);
        assertTrue(shooter.isOn());
        Constants.SHOOTER_VELOCITY_3 = 0;
        shooter.handleButtons(false, false, 100);
        assertFalse(shooter.isOn());
        assertTrue(shooter.getStatus().contains("Calibration"));
        Constants.SHOOTER_VELOCITY_3 = 2200;
        shooter.handleButtons(false, false, 100);
        assertFalse(shooter.isOn());
    }

    @Test public void rejectsBadPointsAndNonFiniteDistances() {
        for (double value : new double[]{0, -1, Double.NaN, Double.POSITIVE_INFINITY}) {
            Constants.SHOOTER_VELOCITY_3 = value;
            assertFalse(ShooterController.isCalibrationValid());
            assertEquals(0, ShooterController.velocityForDistance(100), 0);
        }
        Constants.SHOOTER_VELOCITY_3 = 2200;
        Constants.SHOOTER_DISTANCE_2_CM = 100;
        assertFalse(ShooterController.isCalibrationValid());
        Constants.SHOOTER_DISTANCE_2_CM = 200;
        Constants.SHOOTER_DISTANCE_3_CM = Double.POSITIVE_INFINITY;
        assertFalse(ShooterController.isCalibrationValid());
        Constants.SHOOTER_DISTANCE_3_CM = 300;
        for (double value : new double[]{-1, Double.NaN, Double.POSITIVE_INFINITY})
            assertEquals(0, ShooterController.velocityForDistance(value), 0);
    }

    @Test public void explicitSetpointWorksWithoutVelocityCalibrationAndStopsInvalidCommands() {
        Constants.SHOOTER_VELOCITY_1 = 0;
        shooter.setTargetVelocity(1700);
        shooter.observeDistance(300);
        assertEquals(300, shooter.getDistanceCm(), 0);
        assertEquals(1700, command, 0);
        shooter.update();
        assertEquals(1700, command, 0);
        for (double value : new double[]{0, -1, Double.NaN, Double.POSITIVE_INFINITY}) {
            shooter.setTargetVelocity(value);
            assertFalse(shooter.isOn());
            assertEquals(0, command, 0);
        }
    }

    @Test public void robotStopClearsShooterCommand() {
        KronBot robot = new KronBot();
        robot.shooter.initialize(hardware());
        robot.shooter.observeDistance(200);
        robot.shooter.setReplayEnabled(true);
        robot.stop();
        robot.shooter.observeDistance(300);
        robot.shooter.update();
        assertFalse(robot.shooter.isOn());
        assertEquals(0, command, 0);
    }

    @Test public void invalidCustomGainsBlockInitWithMotorStopped() {
        shooter.turnOn(100);
        Constants.SHOOTER_CUSTOM_PIDF_ENABLED = true;
        Constants.SHOOTER_KP = Double.NaN;
        assertThrows(IllegalArgumentException.class, () -> shooter.initialize(hardware()));
        assertFalse(shooter.isOn());
        assertEquals(0, command, 0);
    }
    @Test public void replayRecalculatesMotorTargetFromLiveDistanceAndCalibration() {
        shooter.observeDistance(150);
        shooter.setReplayEnabled(true);
        assertEquals(1250, command, 1e-9);
        shooter.observeDistance(300);
        shooter.update();
        assertEquals(2200, command, 1e-9);
        Constants.SHOOTER_VELOCITY_3 = 2400;
        shooter.update();
        assertEquals(2400, command, 1e-9);
        shooter.setReplayEnabled(false);
        shooter.observeDistance(100);
        shooter.update();
        assertEquals(0, command, 0);
        assertFalse(shooter.isOn());
    }

    @Test public void replayStopsOnInvalidLiveInputsAndRecoversOnlyWhileRecordedStateIsOn() {
        shooter.observeDistance(100);
        shooter.setReplayEnabled(true);
        for (double invalid : new double[]{-1, Double.NaN, Double.POSITIVE_INFINITY}) {
            shooter.observeDistance(invalid);
            shooter.update();
            assertFalse(shooter.isOn());
            assertEquals(0, command, 0);
            shooter.observeDistance(100);
            shooter.update();
            assertEquals(1000, command, 0);
        }
        Constants.SHOOTER_VELOCITY_1 = 0;
        shooter.update();
        assertEquals(0, command, 0);
        shooter.setReplayEnabled(false);
        Constants.SHOOTER_VELOCITY_1 = 1000;
        shooter.update();
        assertFalse(shooter.isOn());
        assertEquals(0, command, 0);
    }

    @Test public void explicitVelocityCommandExitsLiveReplayMode() {
        shooter.observeDistance(100);
        shooter.setReplayEnabled(true);
        shooter.setTargetVelocity(1700);
        shooter.observeDistance(300);
        shooter.update();
        assertEquals(1700, command, 0);
    }

}
