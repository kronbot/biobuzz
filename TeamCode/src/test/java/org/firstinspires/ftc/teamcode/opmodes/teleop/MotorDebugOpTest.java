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
    @Test public void menuHasOnlyRealMotorGroupsAndWraps() {
        MotorDebugOp.Menu menu = new MotorDebugOp.Menu();
        String[] expected = {"Drivetrain", "Intake + transfer", "Transfer", "Intake",
                "Shooter", "Backspin", "Transfer + shooter + backspin",
                "Transfer + shooter + backspin + intake"};
        for (String label : expected) {
            assertEquals(label, menu.group().label);
            pressRight(menu);
        }
        assertEquals(MotorDebugOp.Group.DRIVETRAIN, menu.group());
    }

    @Test public void directionsAndPowerRemainIndependent() {
        MotorDebugOp.Menu menu = new MotorDebugOp.Menu();
        menu.groupIndex = MotorDebugOp.Group.TRANSFER_SHOOTER_BACKSPIN.ordinal();
        menu.row = 3;
        boolean transfer = menu.reversed[MotorDebugOp.Motor.TRANSFER.ordinal()];
        menu.update(false, false, true, false, false, false);
        assertTrue(menu.reversed[MotorDebugOp.Motor.SHOOTER.ordinal()]);
        assertEquals(transfer, menu.reversed[MotorDebugOp.Motor.TRANSFER.ordinal()]);
        menu.row = 1;
        for (int i = 0; i < 30; i++) pressRight(menu);
        assertEquals(1, menu.power(), 0);
    }

    @Test public void navigationRequiresRunButtonRelease() {
        MotorDebugOp.Menu menu = new MotorDebugOp.Menu();
        assertFalse(menu.update(false, false, false, false, true, false));
        menu.update(false, false, false, false, false, false);
        assertTrue(menu.update(false, false, false, false, true, false));
        assertFalse(menu.update(false, false, false, true, true, false));
        assertFalse(menu.update(false, false, false, false, true, false));
    }

    @Test public void selectedGroupRunsAndStopRestoresDirections() {
        Map<String, MotorState> devices = allMotors();
        MotorDebugOp op = opMode(devices);
        op.gamepad1.a = true;
        op.loop();
        assertEquals(0.1, devices.get("leftFront").power, 1e-9);
        assertEquals(0, devices.get("shooter").power, 0);
        op.stop();
        for (MotorState state : devices.values()) {
            assertEquals(0, state.power, 0);
            assertEquals(DcMotorSimple.Direction.FORWARD, state.direction);
        }
    }

    @Test public void missingMotorBlocksWholeSelectedGroup() {
        Map<String, MotorState> devices = new HashMap<>();
        devices.put("leftFront", new MotorState());
        MotorDebugOp op = opMode(devices);
        op.gamepad1.a = true;
        op.loop();
        assertEquals(0, devices.get("leftFront").power, 0);
    }

    private static void pressRight(MotorDebugOp.Menu menu) {
        menu.update(false, false, false, true, false, false);
        menu.update(false, false, false, false, false, false);
    }

    private static Map<String, MotorState> allMotors() {
        Map<String, MotorState> devices = new HashMap<>();
        for (MotorDebugOp.Motor motor : MotorDebugOp.Motor.values()) {
            devices.put(motor.hardwareName, new MotorState());
        }
        return devices;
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

    private static MotorDebugOp opMode(Map<String, MotorState> devices) {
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
        op.loop();
        return op;
    }
}
