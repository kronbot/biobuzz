package org.firstinspires.ftc.teamcode.opmodes.teleop;

import static org.junit.Assert.*;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.junit.Test;

import java.lang.reflect.Proxy;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

public class MotorDebugOpTest {
    @Test public void menuListsRequestedGroupsInOrderAndWraps() {
        MotorDebugOp.Menu menu = new MotorDebugOp.Menu();
        String[] expected = {"Drivetrain", "Intake + transfer", "Transfer", "Intake",
                "Shooter", "Backspin", "Transfer + shooter + backspin"};
        for (String label : expected) {
            assertEquals(label, menu.group().label);
            menu.update(false, false, false, true, false, false);
            menu.update(false, false, false, false, false, false);
        }
        assertEquals(MotorDebugOp.Group.DRIVETRAIN, menu.group());
        menu.update(false, false, true, false, false, false);
        assertEquals(MotorDebugOp.Group.TRANSFER_SHOOTER_BACKSPIN, menu.group());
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
        DcMotorSimple.Direction direction = DcMotorSimple.Direction.FORWARD;
        final DcMotorEx device = (DcMotorEx) Proxy.newProxyInstance(
                DcMotorEx.class.getClassLoader(), new Class<?>[]{DcMotorEx.class},
                (proxy, method, args) -> {
                    switch (method.getName()) {
                        case "setPower": power = (Double) args[0]; break;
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
        MotorDebugOp op = new MotorDebugOp();
        op.gamepad1 = new Gamepad();
        op.hardwareMap = new HardwareMap(null, null) {
            @Override public <T> T tryGet(Class<? extends T> type, String name) {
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
        op.start();
        op.loop(); // Release run to arm.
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
}
