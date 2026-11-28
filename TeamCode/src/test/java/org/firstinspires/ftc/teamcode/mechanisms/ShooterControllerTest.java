package org.firstinspires.ftc.teamcode.mechanisms;

import static org.junit.Assert.*;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.utils.Constants;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.lang.reflect.Proxy;

public class ShooterControllerTest {
    private final double[] original = {
            Constants.SHOOTER_DISTANCE_1_CM, Constants.SHOOTER_DISTANCE_2_CM,
            Constants.SHOOTER_DISTANCE_3_CM, Constants.SHOOTER_VELOCITY_1,
            Constants.SHOOTER_VELOCITY_2, Constants.SHOOTER_VELOCITY_3,
            Constants.BACKSPIN_VELOCITY_1, Constants.BACKSPIN_VELOCITY_2,
            Constants.BACKSPIN_VELOCITY_3, Constants.SHOOTER_MAX_VELOCITY,
            Constants.BACKSPIN_MAX_VELOCITY, Constants.AUTOAIM_FIXED_SHOOTER_VELOCITY,
            Constants.AUTOAIM_FIXED_BACKSPIN_VELOCITY, Constants.MANUAL_SHOOTER_VELOCITY,
            Constants.MANUAL_BACKSPIN_VELOCITY, Constants.MANUAL_SHOOTER_STEP,
            Constants.MANUAL_BACKSPIN_STEP, Constants.MANUAL_MIN_VELOCITY};
    private final boolean originalInterpolationEnabled =
            Constants.AUTOAIM_SPEED_INTERPOLATION_ENABLED;
    private double shooterCommand;
    private double backspinCommand;
    private double shooterPower;
    private double backspinPower;
    private DcMotor.RunMode shooterMode;
    private DcMotor.RunMode backspinMode;
    private DcMotor.ZeroPowerBehavior shooterZero;
    private DcMotor.ZeroPowerBehavior backspinZero;
    private ShooterController shooter;

    @Before public void configure() {
        Constants.SHOOTER_DISTANCE_1_CM = 100;
        Constants.SHOOTER_DISTANCE_2_CM = 200;
        Constants.SHOOTER_DISTANCE_3_CM = 300;
        Constants.SHOOTER_VELOCITY_1 = 1000;
        Constants.SHOOTER_VELOCITY_2 = 1600;
        Constants.SHOOTER_VELOCITY_3 = 2200;
        Constants.BACKSPIN_VELOCITY_1 = 800;
        Constants.BACKSPIN_VELOCITY_2 = 1200;
        Constants.BACKSPIN_VELOCITY_3 = 1800;
        Constants.SHOOTER_MAX_VELOCITY = 2600;
        Constants.BACKSPIN_MAX_VELOCITY = 2600;
        Constants.AUTOAIM_SPEED_INTERPOLATION_ENABLED = false;
        Constants.AUTOAIM_FIXED_SHOOTER_VELOCITY = 1800;
        Constants.AUTOAIM_FIXED_BACKSPIN_VELOCITY = 1800;
        Constants.MANUAL_SHOOTER_VELOCITY = 1500;
        Constants.MANUAL_BACKSPIN_VELOCITY = 1100;
        Constants.MANUAL_SHOOTER_STEP = 100;
        Constants.MANUAL_BACKSPIN_STEP = 50;
        Constants.MANUAL_MIN_VELOCITY = 500;
        shooter = new ShooterController();
        shooter.initialize(hardware());
    }

    @After public void restore() {
        Constants.SHOOTER_DISTANCE_1_CM = original[0];
        Constants.SHOOTER_DISTANCE_2_CM = original[1];
        Constants.SHOOTER_DISTANCE_3_CM = original[2];
        Constants.SHOOTER_VELOCITY_1 = original[3];
        Constants.SHOOTER_VELOCITY_2 = original[4];
        Constants.SHOOTER_VELOCITY_3 = original[5];
        Constants.BACKSPIN_VELOCITY_1 = original[6];
        Constants.BACKSPIN_VELOCITY_2 = original[7];
        Constants.BACKSPIN_VELOCITY_3 = original[8];
        Constants.SHOOTER_MAX_VELOCITY = original[9];
        Constants.BACKSPIN_MAX_VELOCITY = original[10];
        Constants.AUTOAIM_SPEED_INTERPOLATION_ENABLED = originalInterpolationEnabled;
        Constants.AUTOAIM_FIXED_SHOOTER_VELOCITY = original[11];
        Constants.AUTOAIM_FIXED_BACKSPIN_VELOCITY = original[12];
        Constants.MANUAL_SHOOTER_VELOCITY = original[13];
        Constants.MANUAL_BACKSPIN_VELOCITY = original[14];
        Constants.MANUAL_SHOOTER_STEP = original[15];
        Constants.MANUAL_BACKSPIN_STEP = original[16];
        Constants.MANUAL_MIN_VELOCITY = original[17];
    }

    private HardwareMap hardware() {
        DcMotorEx shooterDevice = motor(false);
        DcMotorEx backspinDevice = motor(true);
        return new HardwareMap(null, null) {
            @Override public <T> T get(Class<? extends T> type, String name) {
                assertEquals(DcMotorEx.class, type);
                if (name.equals("shooter")) return type.cast(shooterDevice);
                if (name.equals("backspin")) return type.cast(backspinDevice);
                fail("Unexpected hardware lookup: " + name);
                return null;
            }
        };
    }

    private DcMotorEx motor(boolean backspin) {
        return (DcMotorEx) Proxy.newProxyInstance(DcMotorEx.class.getClassLoader(),
                new Class<?>[]{DcMotorEx.class}, (proxy, method, args) -> {
                    switch (method.getName()) {
                        case "setVelocity":
                            if (backspin) backspinCommand = (Double) args[0];
                            else shooterCommand = (Double) args[0];
                            break;
                        case "setPower":
                            if (backspin) { backspinPower = (Double) args[0]; backspinCommand = 0; }
                            else { shooterPower = (Double) args[0]; shooterCommand = 0; }
                            break;
                        case "getPower": return backspin ? backspinPower : shooterPower;
                        case "getVelocity": return backspin ? 1000.0 : 1400.0;
                        case "setMode":
                            if (backspin) backspinMode = (DcMotor.RunMode) args[0];
                            else shooterMode = (DcMotor.RunMode) args[0];
                            break;
                        case "setZeroPowerBehavior":
                            if (backspin) backspinZero = (DcMotor.ZeroPowerBehavior) args[0];
                            else shooterZero = (DcMotor.ZeroPowerBehavior) args[0];
                            break;
                    }
                    return null;
                });
    }

    @Test public void fixedHoodInitializationOnlyRequiresTwoMotors() {
        assertEquals(DcMotor.RunMode.RUN_USING_ENCODER, shooterMode);
        assertEquals(DcMotor.RunMode.RUN_USING_ENCODER, backspinMode);
        assertEquals(DcMotor.ZeroPowerBehavior.FLOAT, shooterZero);
        assertEquals(DcMotor.ZeroPowerBehavior.FLOAT, backspinZero);
        assertFalse(shooter.isOn());
    }

    @Test public void autoCalibrationInterpolatesMotorsIndependently() {
        assertEquals(1300, ShooterController.shooterVelocityForDistance(150), 1e-9);
        assertEquals(1000, ShooterController.backspinVelocityForDistance(150), 1e-9);
        assertEquals(1900, ShooterController.shooterVelocityForDistance(250), 1e-9);
        assertEquals(1500, ShooterController.backspinVelocityForDistance(250), 1e-9);
    }

    @Test public void autoModeUsesFixedSpeedsAndIgnoresDistance() {
        shooter.handleButtons(true, false, 150, true, false, false);
        assertEquals(1800, shooterCommand, 0);
        assertEquals(1800, backspinCommand, 0);
        shooter.observeDistance(250);
        shooter.update();
        assertEquals(1800, shooterCommand, 0);
        assertEquals(1800, backspinCommand, 0);
    }

    @Test public void manualModeAdjustsBothTargetsTogether() {
        shooter.handleButtons(true, false, 150, false, false, false);
        assertEquals(1500, shooterCommand, 0);
        assertEquals(1100, backspinCommand, 0);
        shooter.handleButtons(false, false, 150, false, true, false);
        assertEquals(1600, shooterCommand, 0);
        assertEquals(1150, backspinCommand, 0);
        shooter.handleButtons(false, false, 150, false, false, true);
        assertEquals(1500, shooterCommand, 0);
        assertEquals(1100, backspinCommand, 0);
    }

    @Test public void changingAutoAimWhileRunningSwitchesModes() {
        shooter.handleButtons(true, false, 200, false, false, false);
        assertEquals(1500, shooterCommand, 0);
        shooter.handleButtons(false, false, 200, true, false, false);
        assertTrue(shooter.isAutomatic());
        assertEquals(1800, shooterCommand, 0);
        assertEquals(1800, backspinCommand, 0);
    }

    @Test public void replayUsesRecordedManualTargetsButLiveAutomaticDistance() {
        shooter.setReplayState(true, false, 1750, 1350);
        assertEquals(1750, shooterCommand, 0);
        assertEquals(1350, backspinCommand, 0);
        shooter.observeDistance(250);
        shooter.setReplayState(true, true, 1, 1);
        assertEquals(1800, shooterCommand, 0);
        assertEquals(1800, backspinCommand, 0);
    }

    @Test public void impossibleFixedBackspinTargetStopsBothOutputs() {
        Constants.AUTOAIM_FIXED_BACKSPIN_VELOCITY = 2700;
        shooter.handleButtons(true, false, 200, true, false, false);
        assertEquals(0, shooterCommand, 0);
        assertEquals(0, backspinCommand, 0);
        assertTrue(shooter.getStatus().contains("fixed"));
    }

    @Test public void stopImmediatelyCoastsBothMotors() {
        shooter.handleButtons(true, false, 200, false, false, false);
        shooter.handleButtons(false, true, 200, false, false, false);
        assertFalse(shooter.isOn());
        assertEquals(0, shooterCommand, 0);
        assertEquals(0, backspinCommand, 0);
    }
}
