package org.firstinspires.ftc.teamcode.mechanisms;

import static org.junit.Assert.*;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.utils.Constants;
import org.junit.Test;

import java.lang.reflect.Proxy;

public class FeederControllerTest {
    @Test public void bumpersReverseAndTriggerFeedsOnlyWhileShooterIsOn() {
        double[] power = {Double.NaN};
        FeederController feeder = new FeederController();
        feeder.initialize(hardware(power));

        feeder.handleControls(true, false, false);
        assertEquals(-Constants.FEEDER_REVERSE_POWER, power[0], 0);

        feeder.handleControls(false, true, false);
        assertEquals(0, power[0], 0);

        feeder.handleControls(false, true, true);
        assertEquals(Constants.FEEDER_FORWARD_POWER, power[0], 0);

        feeder.handleControls(true, true, true);
        assertEquals(Constants.FEEDER_FORWARD_POWER, power[0], 0);

        feeder.handleControls(false, false, true);
        assertEquals(0, power[0], 0);

        feeder.setReplayPower(Constants.FEEDER_FORWARD_POWER, false);
        assertEquals(0, power[0], 0);
        feeder.setReplayPower(-Constants.FEEDER_REVERSE_POWER, false);
        assertEquals(-Constants.FEEDER_REVERSE_POWER, power[0], 0);
        feeder.setReplayPower(Constants.FEEDER_FORWARD_POWER, true);
        assertEquals(Constants.FEEDER_FORWARD_POWER, power[0], 0);
    }

    private HardwareMap hardware(double[] power) {
        DcMotorEx motor = (DcMotorEx) Proxy.newProxyInstance(
                DcMotorEx.class.getClassLoader(), new Class<?>[]{DcMotorEx.class},
                (proxy, method, args) -> {
                    if ("setPower".equals(method.getName())) power[0] = (Double) args[0];
                    if ("getPower".equals(method.getName())) return power[0];
                    return null;
                });
        return new HardwareMap(null, null) {
            @Override public <T> T get(Class<? extends T> type, String name) {
                assertEquals("feeder", name);
                return type.cast(motor);
            }
        };
    }
}
