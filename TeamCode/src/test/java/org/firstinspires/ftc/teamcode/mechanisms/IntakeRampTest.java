package org.firstinspires.ftc.teamcode.mechanisms;

import static org.junit.Assert.*;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.utils.Constants;
import org.firstinspires.ftc.teamcode.utils.Controls;
import org.junit.Test;

import java.lang.reflect.Proxy;

public class IntakeRampTest {
    @Test public void squareTogglesOncePerPressAndInitializationRetracts() {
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
        assertFalse(ramp.isDeployed());
        assertEquals(Constants.INTAKE_RAMP_RETRACTED_POSITION, position[0], 0);
        Gamepad gamepad = new Gamepad();
        Controls controls = new Controls(gamepad);
        for (boolean pressed : new boolean[]{true, true, true, false}) {
            gamepad.square = pressed;
            controls.update();
            if (controls.square.justPressed()) ramp.toggle();
            assertTrue(ramp.isDeployed());
            assertEquals(Constants.INTAKE_RAMP_DEPLOYED_POSITION, position[0], 0);
        }
        gamepad.square = true;
        controls.update();
        if (controls.square.justPressed()) ramp.toggle();
        assertFalse(ramp.isDeployed());
        assertEquals(Constants.INTAKE_RAMP_RETRACTED_POSITION, position[0], 0);
        ramp.deploy();
        ramp.retract();
        assertFalse(ramp.isDeployed());
        assertEquals(Constants.INTAKE_RAMP_RETRACTED_POSITION, position[0], 0);
    }
}
