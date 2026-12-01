package org.firstinspires.ftc.teamcode.opmodes.teleop;

import static org.junit.Assert.*;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.utils.Constants;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

import java.lang.reflect.Proxy;
import java.util.Arrays;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

public class MotorDebugOpTest {
    private final double[] originalHood = {Constants.SHOOTER_HOOD_MIN_ANGLE_DEG,
            Constants.SHOOTER_HOOD_MAX_ANGLE_DEG, Constants.SHOOTER_HOOD_NEUTRAL_ANGLE_DEG,
            Constants.SHOOTER_HOOD_ANGLE_1_DEG, Constants.SHOOTER_VELOCITY_1};
    private final boolean originalHoodReversed = Constants.SHOOTER_HOOD_REVERSED;

    @Before public void configureHood() {
        Constants.SHOOTER_HOOD_MIN_ANGLE_DEG = 30;
        Constants.SHOOTER_HOOD_MAX_ANGLE_DEG = 150;
        Constants.SHOOTER_HOOD_NEUTRAL_ANGLE_DEG = 90;
        Constants.SHOOTER_HOOD_REVERSED = false;
    }

    @After public void restoreHood() {
        Constants.SHOOTER_HOOD_MIN_ANGLE_DEG = originalHood[0];
        Constants.SHOOTER_HOOD_MAX_ANGLE_DEG = originalHood[1];
        Constants.SHOOTER_HOOD_NEUTRAL_ANGLE_DEG = originalHood[2];
        Constants.SHOOTER_HOOD_ANGLE_1_DEG = originalHood[3];
        Constants.SHOOTER_VELOCITY_1 = originalHood[4];
        Constants.SHOOTER_HOOD_REVERSED = originalHoodReversed;
    }

    @Test public void menuListsRequestedGroupsInOrderAndWraps() {
        MotorDebugOp.Menu menu = new MotorDebugOp.Menu();
        String[] expected = {"Drivetrain", "Intake + transfer", "Transfer", "Intake",
                "Shooter", "Backspin", "Transfer + shooter + backspin",
                "Transfer + shooter + backspin + hood + intake", "Hood"};
        for (String label : expected) {
            assertEquals(label, menu.group().label);
            menu.update(false, false, false, true, false, false);
            menu.update(false, false, false, false, false, false);
        }
        assertEquals(MotorDebugOp.Group.DRIVETRAIN, menu.group());
        menu.update(false, false, true, false, false, false);
        assertEquals(MotorDebugOp.Group.HOOD, menu.group());
    }

    @Test public void directionsAreIndependentAndSurviveGroupChanges() {
        MotorDebugOp.Menu menu = new MotorDebugOp.Menu();
        menu.groupIndex = MotorDebugOp.Group.TRANSFER_SHOOTER_BACKSPIN.ordinal();
        menu.row = 3; // Shooter row.
        boolean transferDirection = menu.reversed[MotorDebugOp.Motor.TRANSFER.ordinal()];
        boolean backspinDirection = menu.reversed[MotorDebugOp.Motor.BACKSPIN.ordinal()];
        menu.update(false, false, true, false, false, false);
        assertTrue(menu.reversed[MotorDebugOp.Motor.SHOOTER.ordinal()]);
        assertEquals(transferDirection, menu.reversed[MotorDebugOp.Motor.TRANSFER.ordinal()]);
        assertEquals(backspinDirection, menu.reversed[MotorDebugOp.Motor.BACKSPIN.ordinal()]);
        menu.row = 0;
        menu.update(false, false, false, true, false, false);
        menu.update(false, false, false, false, false, false);
        menu.update(false, false, true, false, false, false);
        assertTrue(menu.reversed[MotorDebugOp.Motor.SHOOTER.ordinal()]);
    }

    @Test public void heldArrowMovesOnceAndPowerStaysWithinZeroAndOne() {
        MotorDebugOp.Menu menu = new MotorDebugOp.Menu();
        menu.update(false, true, false, false, false, false);
        menu.update(false, true, false, false, false, false);
        assertEquals(1, menu.row);
        for (int i = 0; i < 30; i++) {
            menu.update(false, false, false, true, false, false);
            menu.update(false, false, false, false, false, false);
        }
        assertEquals(1, menu.power(), 0);
        for (int i = 0; i < 30; i++) {
            menu.update(false, false, true, false, false, false);
            menu.update(false, false, false, false, false, false);
        }
        assertEquals(0, menu.power(), 0);
    }

    @Test public void runRequiresReleaseAfterStartNavigationAndStop() {
        MotorDebugOp.Menu menu = new MotorDebugOp.Menu();
        assertFalse(menu.update(false, false, false, false, true, false));
        assertFalse(menu.update(false, false, false, false, false, false));
        assertTrue(menu.update(false, false, false, false, true, false));
        assertFalse(menu.update(false, false, false, true, true, false));
        assertFalse(menu.update(false, false, false, false, true, false));
        menu.update(false, false, false, false, false, false);
        assertTrue(menu.update(false, false, false, false, true, false));
        assertFalse(menu.update(false, false, false, false, true, true));
        assertFalse(menu.update(false, false, false, false, true, false));
        menu.update(false, false, false, false, false, false);
        assertTrue(menu.update(false, false, false, false, true, false));
        assertFalse(menu.update(false, false, false, false, false, false));
    }

    private static final class MotorState {
        double power;
        int zeroPowerCommands;
        DcMotorSimple.Direction direction = DcMotorSimple.Direction.FORWARD;
        final DcMotorEx device = (DcMotorEx) Proxy.newProxyInstance(
                DcMotorEx.class.getClassLoader(), new Class<?>[]{DcMotorEx.class},
                (proxy, method, args) -> {
                    switch (method.getName()) {
                        case "setPower":
                            power = (Double) args[0];
                            if (power == 0) zeroPowerCommands++;
                            break;
                        case "getPower": return power;
                        case "setDirection": direction = (DcMotorSimple.Direction) args[0]; break;
                        case "getDirection": return direction;
                        case "getVelocity": return 0.0;
                        case "getCurrentPosition": return 0;
                    }
                    return null;
                });
    }

    private MotorDebugOp opMode(Map<String, MotorState> devices) {
        return opMode(devices, null);
    }

    private static final class HoodState {
        double position = Double.NaN;
        int commands;
        Servo.Direction direction;
        final Servo device = (Servo) Proxy.newProxyInstance(
                Servo.class.getClassLoader(), new Class<?>[]{Servo.class},
                (proxy, method, args) -> {
                    switch (method.getName()) {
                        case "setPosition":
                            position = (Double) args[0];
                            assertTrue(Double.isFinite(position) && position >= 0 && position <= 1);
                            commands++;
                            break;
                        case "setDirection": direction = (Servo.Direction) args[0]; break;
                    }
                    return null;
                });
    }

    private MotorDebugOp opMode(Map<String, MotorState> devices, HoodState hood) {
        MotorDebugOp op = initializeOpMode(devices, hood);
        op.start();
        op.loop(); // Release run to arm.
        return op;
    }

    private MotorDebugOp initializeOpMode(Map<String, MotorState> devices, HoodState hood) {
        MotorDebugOp op = new MotorDebugOp();
        op.gamepad1 = new Gamepad();
        op.hardwareMap = new HardwareMap(null, null) {
            @Override public <T> T tryGet(Class<? extends T> type, String name) {
                if (name.equals("hood")) {
                    assertEquals(Servo.class, type);
                    return hood == null ? null : type.cast(hood.device);
                }
                MotorState state = devices.get(name);
                return state == null ? null : type.cast(state.device);
            }
            @Override public <T> List<T> getAll(Class<? extends T> type) {
                return Collections.emptyList();
            }
        };
        op.telemetry = (Telemetry) Proxy.newProxyInstance(Telemetry.class.getClassLoader(),
                new Class<?>[]{Telemetry.class}, (proxy, method, args) ->
                        method.getReturnType() == boolean.class ? false : null);
        op.init();
        return op;
    }

    @Test public void onlySelectedGroupRunsAndStopRestoresDirections() {
        Map<String, MotorState> devices = new HashMap<>();
        for (MotorDebugOp.Motor motor : MotorDebugOp.Motor.values())
            devices.put(motor.hardwareName, new MotorState());
        MotorDebugOp op = opMode(devices);
        op.gamepad1.a = true;
        op.loop();
        assertEquals(0.1, devices.get("leftFront").power, 1e-9);
        assertEquals(0, devices.get("backspin").power, 0);
        op.gamepad1.dpad_right = true; // Intake + transfer, cancels run immediately.
        op.loop();
        for (MotorState state : devices.values()) assertEquals(0, state.power, 0);
        op.gamepad1.dpad_right = false;
        op.gamepad1.a = false;
        op.loop();
        op.gamepad1.a = true;
        op.loop();
        assertEquals(0.1, devices.get("intake").power, 1e-9);
        assertEquals(0.1, devices.get("transfer").power, 1e-9);
        assertEquals(0, devices.get("leftFront").power, 0);
        op.stop();
        for (MotorState state : devices.values()) {
            assertEquals(0, state.power, 0);
            assertEquals(DcMotorSimple.Direction.FORWARD, state.direction);
        }
    }

    @Test public void missingMotorBlocksEntireGroup() {
        Map<String, MotorState> devices = new HashMap<>();
        devices.put("leftFront", new MotorState());
        MotorDebugOp op = opMode(devices);
        op.gamepad1.a = true;
        op.loop();
        assertEquals(0, devices.get("leftFront").power, 0);
        op.stop();
    }

    @Test public void hoodAngleMovesOncePerArrowPressAndClampsWithoutChangingMotorPower() {
        MotorDebugOp.Menu menu = new MotorDebugOp.Menu();
        menu.groupIndex = MotorDebugOp.Group.HOOD.ordinal();
        menu.row = 1;
        menu.update(false, false, false, true, false, false);
        menu.update(false, false, false, true, false, false);
        assertEquals(91, menu.hoodAngleDeg, 0);
        for (int i = 0; i < 200; i++) {
            menu.update(false, false, false, false, false, false);
            menu.update(false, false, false, true, false, false);
        }
        assertEquals(150, menu.hoodAngleDeg, 0);
        for (int i = 0; i < 200; i++) {
            menu.update(false, false, false, false, false, false);
            menu.update(false, false, true, false, false, false);
        }
        assertEquals(30, menu.hoodAngleDeg, 0);
        assertEquals(0.1, menu.power(), 1e-9);
    }

    @Test public void hoodStaysNeutralDuringInitEvenWithRunHeldAndAngleEdited() {
        HoodState hood = new HoodState();
        MotorDebugOp op = initializeOpMode(Collections.emptyMap(), hood);
        assertEquals(0.5, hood.position, 1e-9);
        op.gamepad1.a = true;
        op.gamepad1.dpad_left = true; // Wrap to Hood.
        op.init_loop();
        op.gamepad1.dpad_left = false;
        op.gamepad1.dpad_down = true; // Angle row.
        op.init_loop();
        op.gamepad1.dpad_down = false;
        op.gamepad1.dpad_right = true; // 91 degrees.
        op.init_loop();
        assertEquals(0.5, hood.position, 1e-9);
        op.start();
        op.gamepad1.dpad_right = false;
        op.loop();
        assertEquals(0.5, hood.position, 1e-9);
        op.gamepad1.a = false;
        op.loop();
        op.gamepad1.a = true;
        op.loop();
        assertEquals(61.0 / 120, hood.position, 1e-9);
        op.stop();
        assertEquals(0.5, hood.position, 1e-9);
    }

    private void selectHoodAngle(MotorDebugOp op) {
        op.gamepad1.dpad_left = true;
        op.loop();
        op.gamepad1.dpad_left = false;
        op.gamepad1.dpad_down = true;
        op.loop();
        op.gamepad1.dpad_down = false;
        op.gamepad1.dpad_right = true;
        op.loop();
        op.gamepad1.dpad_right = false;
        op.loop();
    }

    @Test public void hoodGroupSupportsLiveAngleEditsAndReturnsToNeutralOnReleaseOrStop() {
        Map<String, MotorState> devices = new HashMap<>();
        for (MotorDebugOp.Motor motor : MotorDebugOp.Motor.values())
            devices.put(motor.hardwareName, new MotorState());
        HoodState hood = new HoodState();
        MotorDebugOp op = opMode(devices, hood);
        selectHoodAngle(op);
        assertEquals(0.5, hood.position, 1e-9);
        op.gamepad1.a = true;
        op.loop();
        assertEquals(61.0 / 120, hood.position, 1e-9);
        for (MotorState motor : devices.values()) assertEquals(0, motor.power, 0);
        op.gamepad1.a = false;
        op.loop();
        assertEquals(0.5, hood.position, 1e-9);
        op.gamepad1.a = true;
        op.loop();
        op.gamepad1.b = true;
        op.loop();
        assertEquals(0.5, hood.position, 1e-9);
        op.gamepad1.b = false;
        op.loop();
        assertEquals(0.5, hood.position, 1e-9);
        op.gamepad1.a = false;
        op.loop();
        op.gamepad1.a = true;
        op.loop();
        assertEquals(61.0 / 120, hood.position, 1e-9);
        op.gamepad1.dpad_right = true; // Edit to 92 while running, without releasing run.
        op.loop();
        op.gamepad1.dpad_right = false;
        op.loop();
        assertEquals(62.0 / 120, hood.position, 1e-9);
        op.gamepad1.a = false;
        op.loop();
        op.gamepad1.a = true;
        op.loop();
        assertEquals(62.0 / 120, hood.position, 1e-9);
        op.stop();
        assertEquals(0.5, hood.position, 1e-9);
    }

    @Test public void hoodDebugUsesConfiguredDirectionWithoutShootingCalibrationOrMotors() {
        Constants.SHOOTER_HOOD_REVERSED = true;
        Constants.SHOOTER_HOOD_ANGLE_1_DEG = Double.NaN;
        Constants.SHOOTER_VELOCITY_1 = 0;
        HoodState hood = new HoodState();
        MotorDebugOp op = opMode(Collections.emptyMap(), hood);
        selectHoodAngle(op);
        op.gamepad1.a = true;
        op.loop();
        assertEquals(Servo.Direction.REVERSE, hood.direction);
        assertEquals(61.0 / 120, hood.position, 1e-9);
        op.stop();
    }

    @Test public void missingHoodBlocksOnlyHoodGroup() {
        Map<String, MotorState> devices = new HashMap<>();
        for (MotorDebugOp.Motor motor : MotorDebugOp.Motor.values())
            devices.put(motor.hardwareName, new MotorState());
        MotorDebugOp op = opMode(devices);
        selectHoodAngle(op);
        op.gamepad1.a = true;
        op.loop();
        for (MotorState motor : devices.values()) assertEquals(0, motor.power, 0);
        op.gamepad1.a = false;
        op.gamepad1.dpad_up = true;
        op.loop();
        op.gamepad1.dpad_up = false;
        op.gamepad1.dpad_right = true; // Back to drivetrain.
        op.loop();
        op.gamepad1.dpad_right = false;
        op.loop();
        op.gamepad1.a = true;
        op.loop();
        assertEquals(0.1, devices.get("leftFront").power, 1e-9);
        op.stop();
    }

    @Test public void invalidHoodRangeOrNeutralNeverSendsInvalidServoCommands() {
        HoodState hood = new HoodState();
        MotorDebugOp op = opMode(Collections.emptyMap(), hood);
        selectHoodAngle(op);
        int previousCommands = hood.commands;
        Constants.SHOOTER_HOOD_MAX_ANGLE_DEG = Double.NaN;
        op.gamepad1.a = true;
        op.loop();
        assertEquals(previousCommands, hood.commands);
        Constants.SHOOTER_HOOD_MAX_ANGLE_DEG = 150;
        Constants.SHOOTER_HOOD_NEUTRAL_ANGLE_DEG = 151;
        op.loop();
        op.stop();
        assertEquals(previousCommands, hood.commands);
        assertEquals(0.5, hood.position, 1e-9);
    }

    @Test public void combinedMenuSeparatesPowerHoodAngleAndEachMotorDirection() {
        MotorDebugOp.Menu menu = new MotorDebugOp.Menu();
        menu.groupIndex = MotorDebugOp.Group.TRANSFER_SHOOTER_BACKSPIN_HOOD.ordinal();
        menu.row = 1; // Common motor power.
        menu.update(false, false, false, true, false, false);
        menu.update(false, false, false, false, false, false);
        menu.row = 2; // Hood angle.
        menu.update(false, false, false, true, false, false);
        menu.update(false, false, false, false, false, false);
        menu.row = 3; // Transfer direction.
        menu.update(false, false, false, true, false, false);
        menu.update(false, false, false, false, false, false);
        menu.row = 4; // Shooter direction.
        menu.update(false, false, true, false, false, false);
        menu.update(false, false, false, false, false, false);
        menu.row = 5; // Backspin direction.
        menu.update(false, false, false, true, false, false);
        menu.update(false, false, false, false, false, false);
        // Editing backspin must not change the intake's default reversed direction.
        assertTrue(menu.reversed[MotorDebugOp.Motor.INTAKE.ordinal()]);
        menu.row = 6; // Intake direction.
        menu.update(false, false, false, true, false, false);
        assertEquals(0.15, menu.power(), 1e-9);
        assertEquals(91, menu.hoodAngleDeg, 0);
        assertFalse(menu.reversed[MotorDebugOp.Motor.TRANSFER.ordinal()]);
        assertTrue(menu.reversed[MotorDebugOp.Motor.SHOOTER.ordinal()]);
        assertFalse(menu.reversed[MotorDebugOp.Motor.BACKSPIN.ordinal()]);
        assertFalse(menu.reversed[MotorDebugOp.Motor.INTAKE.ordinal()]);
        menu.row = 0;
        menu.update(true, false, false, false, false, false);
        assertEquals(6, menu.row);
        menu.update(false, true, false, false, false, false);
        assertEquals(0, menu.row);
    }

    private Map<String, MotorState> allMotors() {
        Map<String, MotorState> devices = new HashMap<>();
        for (MotorDebugOp.Motor motor : MotorDebugOp.Motor.values())
            devices.put(motor.hardwareName, new MotorState());
        return devices;
    }

    private void assertCombinedPower(Map<String, MotorState> devices, double power) {
        assertMotorPower(devices, power, MotorDebugOp.Motor.TRANSFER, MotorDebugOp.Motor.SHOOTER,
                MotorDebugOp.Motor.BACKSPIN, MotorDebugOp.Motor.INTAKE);
    }

    private void assertMotorPower(Map<String, MotorState> devices, double power,
                                  MotorDebugOp.Motor... selectedMotors) {
        for (MotorDebugOp.Motor motor : MotorDebugOp.Motor.values()) {
            MotorState state = devices.get(motor.hardwareName);
            if (state == null) continue;
            boolean selected = Arrays.asList(selectedMotors).contains(motor);
            assertEquals(motor.hardwareName, selected ? power : 0, state.power, 1e-9);
        }
    }

    private void selectCombinedHoodAngle(MotorDebugOp op) {
        // From Drivetrain, wrap through Hood to the combined group.
        for (int i = 0; i < 2; i++) {
            op.gamepad1.dpad_left = true;
            op.loop();
            op.gamepad1.dpad_left = false;
            op.loop();
        }
        for (int i = 0; i < 2; i++) {
            op.gamepad1.dpad_down = true;
            op.loop();
            op.gamepad1.dpad_down = false;
            op.loop();
        }
        op.gamepad1.dpad_right = true; // Select 91 degrees without starting anything.
        op.loop();
        op.gamepad1.dpad_right = false;
        op.loop();
    }

    @Test public void combinedGroupRunsFourMotorsAndHoodAndStopsAllOnReleaseCancelOrStop() {
        Map<String, MotorState> devices = allMotors();
        HoodState hood = new HoodState();
        MotorDebugOp op = opMode(devices, hood);
        selectCombinedHoodAngle(op);
        assertCombinedPower(devices, 0);
        assertEquals(0.5, hood.position, 1e-9);
        op.gamepad1.a = true;
        op.loop();
        assertCombinedPower(devices, 0.1);
        assertEquals(61.0 / 120, hood.position, 1e-9);
        op.gamepad1.a = false;
        op.loop();
        assertCombinedPower(devices, 0);
        assertEquals(0.5, hood.position, 1e-9);
        op.gamepad1.a = true;
        op.loop();
        assertCombinedPower(devices, 0.1);
        op.gamepad1.b = true;
        op.loop();
        op.gamepad1.b = false;
        op.loop();
        assertCombinedPower(devices, 0);
        assertEquals(0.5, hood.position, 1e-9);
        op.gamepad1.a = false;
        op.loop();
        op.gamepad1.a = true;
        op.loop();
        assertCombinedPower(devices, 0.1);
        op.stop();
        assertCombinedPower(devices, 0);
        assertEquals(0.5, hood.position, 1e-9);
    }

    @Test public void combinedAngleEditsKeepMotorsRunningButPowerEditsRequireRunRelease() {
        Map<String, MotorState> devices = allMotors();
        HoodState hood = new HoodState();
        MotorDebugOp op = opMode(devices, hood);
        selectCombinedHoodAngle(op);
        op.gamepad1.a = true;
        op.loop();
        assertCombinedPower(devices, 0.1);
        int previousZeroCommands = combinedZeroPowerCommands(devices);
        op.gamepad1.dpad_right = true; // Edit hood to 92 degrees while holding run.
        op.loop();
        assertCombinedPower(devices, 0.1);
        assertEquals(62.0 / 120, hood.position, 1e-9);
        op.gamepad1.dpad_right = false;
        op.loop();
        assertCombinedPower(devices, 0.1);
        assertEquals(62.0 / 120, hood.position, 1e-9);
        assertEquals(previousZeroCommands, combinedZeroPowerCommands(devices));
        op.gamepad1.dpad_up = true; // Power row.
        op.loop();
        op.gamepad1.dpad_up = false;
        op.gamepad1.dpad_right = true; // Select 15%.
        op.loop();
        op.gamepad1.dpad_right = false;
        op.loop();
        assertCombinedPower(devices, 0);
        assertEquals(0.5, hood.position, 1e-9);
        op.gamepad1.a = false;
        op.loop();
        op.gamepad1.a = true;
        op.loop();
        assertCombinedPower(devices, 0.15);
        assertEquals(62.0 / 120, hood.position, 1e-9);
        op.stop();
    }

    private int combinedZeroPowerCommands(Map<String, MotorState> devices) {
        int count = 0;
        for (MotorDebugOp.Motor motor : MotorDebugOp.Group.TRANSFER_SHOOTER_BACKSPIN_HOOD.motors)
            count += devices.get(motor.hardwareName).zeroPowerCommands;
        return count;
    }

    @Test public void liveAngleEditsNeverRearmAfterStartNavigationOrStopWithoutRunRelease() {
        for (MotorDebugOp.Group group : new MotorDebugOp.Group[]{MotorDebugOp.Group.HOOD,
                MotorDebugOp.Group.TRANSFER_SHOOTER_BACKSPIN_HOOD}) {
            MotorDebugOp.Menu menu = new MotorDebugOp.Menu();
            menu.groupIndex = group.ordinal();
            menu.row = group.hoodAngleRow();
            assertFalse(menu.update(false, false, false, true, true, false));
            menu.update(false, false, false, false, false, false);
            assertTrue(menu.update(false, false, false, false, true, false));
            assertTrue(menu.update(false, false, true, false, true, false));
            assertTrue(menu.update(false, false, false, true, true, false));
            // Simultaneous row navigation and angle editing must still cancel the run.
            assertFalse(menu.update(true, false, true, false, true, false));
            assertFalse(menu.update(false, true, false, false, true, false));
            assertFalse(menu.update(false, false, false, true, true, false));
            menu.update(false, false, false, false, false, false);
            assertTrue(menu.update(false, false, false, false, true, false));
            assertFalse(menu.update(false, false, true, false, true, true));
            assertFalse(menu.update(false, false, false, true, true, false));
            menu.update(false, false, false, false, false, false);
            assertTrue(menu.update(false, false, false, false, true, false));
        }
    }

    @Test public void repeatedLiveAngleEditsClampAtBothLimitsWithoutAnyMotorStopCommand() {
        Map<String, MotorState> devices = allMotors();
        HoodState hood = new HoodState();
        MotorDebugOp op = opMode(devices, hood);
        selectCombinedHoodAngle(op);
        op.gamepad1.a = true;
        op.loop();
        int previousZeroCommands = combinedZeroPowerCommands(devices);
        op.gamepad1.dpad_right = true;
        op.loop();
        op.loop(); // Holding an arrow still changes the angle only once.
        assertEquals(62.0 / 120, hood.position, 1e-9);
        op.gamepad1.dpad_right = false;
        op.loop();
        for (int i = 0; i < 200; i++) {
            op.gamepad1.dpad_right = true;
            op.loop();
            op.gamepad1.dpad_right = false;
            op.loop();
            assertCombinedPower(devices, 0.1);
        }
        assertEquals(1, hood.position, 1e-9);
        for (int i = 0; i < 200; i++) {
            op.gamepad1.dpad_left = true;
            op.loop();
            op.gamepad1.dpad_left = false;
            op.loop();
            assertCombinedPower(devices, 0.1);
        }
        assertEquals(0, hood.position, 1e-9);
        assertEquals(previousZeroCommands, combinedZeroPowerCommands(devices));
        // O/B must win even when pressed together with an angle adjustment.
        op.gamepad1.dpad_left = true;
        op.gamepad1.b = true;
        op.loop();
        assertCombinedPower(devices, 0);
        assertEquals(0.5, hood.position, 1e-9);
        op.gamepad1.b = false;
        op.gamepad1.dpad_left = false;
        op.gamepad1.dpad_right = true;
        op.loop();
        assertCombinedPower(devices, 0);
        assertEquals(0.5, hood.position, 1e-9);
        op.stop();
    }

    @Test public void anyMissingCombinedMechanismBlocksTheWholeGroup() {
        for (String missing : new String[]{"transfer", "shooter", "backspin", "hood", "intake"}) {
            Map<String, MotorState> devices = allMotors();
            devices.remove(missing);
            HoodState hood = missing.equals("hood") ? null : new HoodState();
            MotorDebugOp op = opMode(devices, hood);
            selectCombinedHoodAngle(op);
            op.gamepad1.a = true;
            op.loop();
            assertCombinedPower(devices, 0);
            if (hood != null) assertEquals(0.5, hood.position, 1e-9);
            op.stop();
        }
    }

    @Test public void invalidHoodCalibrationStopsCombinedMotorsWhileKeepingOtherGroupsUsable() {
        Map<String, MotorState> devices = allMotors();
        HoodState hood = new HoodState();
        MotorDebugOp op = opMode(devices, hood);
        selectCombinedHoodAngle(op);
        op.gamepad1.a = true;
        op.loop();
        assertCombinedPower(devices, 0.1);
        Constants.SHOOTER_HOOD_MAX_ANGLE_DEG = Double.NaN;
        int previousCommands = hood.commands;
        op.loop();
        assertCombinedPower(devices, 0);
        assertEquals(previousCommands, hood.commands);
        op.gamepad1.a = false;
        op.gamepad1.dpad_up = true; // Power row.
        op.loop();
        op.gamepad1.dpad_up = false;
        op.loop();
        op.gamepad1.dpad_up = true; // Group row.
        op.loop();
        op.gamepad1.dpad_up = false;
        op.gamepad1.dpad_left = true; // Motor-only transfer + shooter + backspin.
        op.loop();
        op.gamepad1.dpad_left = false;
        op.loop();
        op.gamepad1.a = true;
        op.loop();
        assertMotorPower(devices, 0.1, MotorDebugOp.Motor.TRANSFER,
                MotorDebugOp.Motor.SHOOTER, MotorDebugOp.Motor.BACKSPIN);
        op.stop();
    }
}
