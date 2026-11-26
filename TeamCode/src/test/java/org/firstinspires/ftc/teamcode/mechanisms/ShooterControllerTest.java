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
    private final double[] originalDrive = {Constants.SHOOTER_WHEEL_DIAMETER_CM,
            Constants.BACKSPIN_WHEEL_DIAMETER_CM, Constants.SHOOTER_GEAR_RATIO,
            Constants.BACKSPIN_GEAR_RATIO};
    private final boolean originalReversed = Constants.BACKSPIN_REVERSED;
    private final boolean originalBackspinCustom = Constants.BACKSPIN_CUSTOM_PIDF_ENABLED;
    private double backspinCommand;
    private double backspinPower;
    private DcMotor.Direction backspinDirection;
    private DcMotor.RunMode backspinMode;
    private DcMotor.ZeroPowerBehavior backspinZeroBehavior;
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
        Constants.SHOOTER_WHEEL_DIAMETER_CM = 6;
        Constants.BACKSPIN_WHEEL_DIAMETER_CM = 2.5;
        Constants.SHOOTER_GEAR_RATIO = 1;
        Constants.BACKSPIN_GEAR_RATIO = 1;
        Constants.BACKSPIN_REVERSED = true;
        Constants.BACKSPIN_CUSTOM_PIDF_ENABLED = false;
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
        DcMotorEx backspin = (DcMotorEx) Proxy.newProxyInstance(DcMotorEx.class.getClassLoader(),
                new Class<?>[]{DcMotorEx.class}, (proxy, method, args) -> {
                    switch (method.getName()) {
                        case "setVelocity": backspinCommand = (Double) args[0]; break;
                        case "setPower": backspinPower = (Double) args[0]; backspinCommand = 0; break;
                        case "getPower": return backspinPower;
                        case "getVelocity": return 2100.0;
                        case "setDirection": backspinDirection = (DcMotor.Direction) args[0]; break;
                        case "setMode": backspinMode = (DcMotor.RunMode) args[0]; break;
                        case "setZeroPowerBehavior": backspinZeroBehavior = (DcMotor.ZeroPowerBehavior) args[0]; break;
                    }
                    return null;
                });
        return new HardwareMap(null, null) {
            @Override public <T> T get(Class<? extends T> type, String name) {
                assertTrue(name.equals("shooter") || name.equals("backspin"));
                assertEquals(DcMotorEx.class, type);
                return type.cast(name.equals("shooter") ? motor : backspin);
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
        Constants.SHOOTER_WHEEL_DIAMETER_CM = originalDrive[0];
        Constants.BACKSPIN_WHEEL_DIAMETER_CM = originalDrive[1];
        Constants.SHOOTER_GEAR_RATIO = originalDrive[2];
        Constants.BACKSPIN_GEAR_RATIO = originalDrive[3];
        Constants.BACKSPIN_REVERSED = originalReversed;
        Constants.BACKSPIN_CUSTOM_PIDF_ENABLED = originalBackspinCustom;
    }

    @Test public void usesEncoderFloatAndDefaultGainsUntilCustomPidfEnabled() {
        assertEquals(DcMotor.RunMode.RUN_USING_ENCODER, mode);
        assertEquals(DcMotor.ZeroPowerBehavior.FLOAT, zeroBehavior);
        assertNull(gains);
        assertEquals(0, command, 0);
        assertEquals(0, backspinCommand, 0);
        Constants.SHOOTER_CUSTOM_PIDF_ENABLED = true;
        Constants.SHOOTER_KP = 12; Constants.SHOOTER_KI = 1;
        Constants.SHOOTER_KD = 2; Constants.SHOOTER_KF = 15;
        shooter.initialize(hardware());
        assertArrayEquals(new double[]{12, 1, 2, 15}, gains, 0);
    }

    @Test public void backspinMatchesSurfaceSpeedAndTracksTransmissionChanges() {
        assertEquals(DcMotor.Direction.REVERSE, backspinDirection);
        assertEquals(DcMotor.RunMode.RUN_USING_ENCODER, backspinMode);
        assertEquals(DcMotor.ZeroPowerBehavior.FLOAT, backspinZeroBehavior);
        shooter.setTargetVelocity(1000);
        assertEquals(2400, backspinCommand, 1e-9);
        assertEquals(2400, shooter.getBackspinTargetVelocity(), 1e-9);
        assertEquals(2100, shooter.getBackspinMeasuredVelocity(), 0);
        Constants.BACKSPIN_GEAR_RATIO = 0.5;
        Constants.SHOOTER_GEAR_RATIO = 2;
        shooter.update();
        assertEquals(600, backspinCommand, 1e-9);
        shooter.turnOff();
        assertEquals(0, shooter.getBackspinTargetVelocity(), 0);
        assertEquals(0, backspinCommand, 0);
        assertEquals(0, backspinPower, 0);
    }

    @Test public void invalidTransmissionStopsBothMotorsAndRequiresRestart() {
        for (double invalid : new double[]{0, -1, Double.NaN, Double.POSITIVE_INFINITY}) {
            Constants.BACKSPIN_GEAR_RATIO = 1;
            shooter.setTargetVelocity(1000);
            Constants.BACKSPIN_GEAR_RATIO = invalid;
            shooter.update();
            assertFalse(shooter.isOn());
            assertEquals(0, command, 0);
            assertEquals(0, backspinCommand, 0);
            Constants.BACKSPIN_GEAR_RATIO = 1;
            shooter.update();
            assertFalse(shooter.isOn());
        }
        Constants.BACKSPIN_WHEEL_DIAMETER_CM = 0;
        shooter.setTargetVelocity(1000);
        assertFalse(shooter.isOn());
        Constants.BACKSPIN_WHEEL_DIAMETER_CM = 2.5;
        Constants.SHOOTER_WHEEL_DIAMETER_CM = Double.MAX_VALUE;
        shooter.setTargetVelocity(1000);
        assertFalse(shooter.isOn());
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
        assertEquals(0, backspinCommand, 0);
        shooter.handleButtons(false, false, 100);
        assertFalse(shooter.isOn());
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

    @Test public void replaySetpointWorksWithoutDistanceCalibrationAndStopsInvalidCommands() {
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
        assertEquals(0, backspinCommand, 0);
        }
    }

    @Test public void robotStopClearsShooterCommand() {
        KronBot robot = new KronBot();
        robot.shooter.initialize(hardware());
        robot.shooter.setTargetVelocity(1500);
        robot.stop();
        assertFalse(robot.shooter.isOn());
        assertEquals(0, command, 0);
        assertEquals(0, backspinCommand, 0);
    }

    @Test public void invalidCustomGainsBlockInitWithMotorStopped() {
        shooter.turnOn(100);
        Constants.SHOOTER_CUSTOM_PIDF_ENABLED = true;
        Constants.SHOOTER_KP = Double.NaN;
        assertThrows(IllegalArgumentException.class, () -> shooter.initialize(hardware()));
        assertFalse(shooter.isOn());
        assertEquals(0, command, 0);
        assertEquals(0, backspinCommand, 0);
    }
    @Test public void replayPreservesBothMotorSetpointsAcrossUpdatesAndCalibrationChanges() {
        shooter.setReplayVelocities(1700, 3900);
        Constants.SHOOTER_VELOCITY_1 = 0;
        Constants.BACKSPIN_GEAR_RATIO = 2;
        shooter.observeDistance(300);
        shooter.update();
        assertEquals(1700, command, 0);
        assertEquals(3900, backspinCommand, 0);
        shooter.setTargetVelocity(1000);
        assertEquals(4800, backspinCommand, 1e-9);
        shooter.setReplayVelocities(1700, 3900);
        shooter.setReplayVelocities(0, 0);
        shooter.update();
        assertEquals(0, command, 0);
        assertEquals(0, backspinCommand, 0);
        assertFalse(shooter.isOn());
    }

    @Test public void invalidReplayPairStopsBothMotors() {
        for (double[] pair : new double[][]{{-1, 2400}, {1000, Double.NaN},
                {Double.POSITIVE_INFINITY, 2400}, {0, 2400}, {1000, 0}}) {
            shooter.setReplayVelocities(1000, 2400);
            shooter.setReplayVelocities(pair[0], pair[1]);
            assertFalse(shooter.isOn());
            assertEquals(0, command, 0);
            assertEquals(0, backspinCommand, 0);
        }
    }

}
