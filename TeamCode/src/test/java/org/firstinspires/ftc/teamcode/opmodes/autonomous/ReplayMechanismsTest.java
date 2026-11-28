package org.firstinspires.ftc.teamcode.opmodes.autonomous;

import static org.junit.Assert.*;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.mechanisms.ShooterController;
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
import java.util.Arrays;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/** CSV -> replay -> real fixed-hood shooter controller with motor commands captured. */
public class ReplayMechanismsTest {
    @Rule public TemporaryFolder directory = new TemporaryFolder();
    private final Map<Field, Object> originalConstants = new LinkedHashMap<>();
    private final ShooterController shooter = new ShooterController();
    private double shooterCommand;
    private double backspinCommand;

    private void configure(String name, double value) throws Exception {
        Field field = Constants.class.getField(name);
        originalConstants.put(field, field.get(null));
        field.setDouble(null, value);
    }

    private void configure(String name, boolean value) throws Exception {
        Field field = Constants.class.getField(name);
        originalConstants.put(field, field.get(null));
        field.setBoolean(null, value);
    }

    @Before public void initializeMechanisms() throws Exception {
        configure("SHOOTER_DISTANCE_1_CM", 100);
        configure("SHOOTER_DISTANCE_2_CM", 200);
        configure("SHOOTER_DISTANCE_3_CM", 300);
        configure("SHOOTER_VELOCITY_1", 1000);
        configure("SHOOTER_VELOCITY_2", 1500);
        configure("SHOOTER_VELOCITY_3", 2200);
        configure("BACKSPIN_VELOCITY_1", 700);
        configure("BACKSPIN_VELOCITY_2", 1100);
        configure("BACKSPIN_VELOCITY_3", 1700);
        configure("SHOOTER_MAX_VELOCITY", 2600);
        configure("BACKSPIN_MAX_VELOCITY", 2600);
        configure("AUTOAIM_SPEED_INTERPOLATION_ENABLED", false);
        configure("AUTOAIM_FIXED_SHOOTER_VELOCITY", 1800);
        configure("AUTOAIM_FIXED_BACKSPIN_VELOCITY", 1800);
        DcMotorEx shooterMotor = motor(false);
        DcMotorEx backspinMotor = motor(true);
        shooter.initialize(new HardwareMap(null, null) {
            @Override public <T> T get(Class<? extends T> type, String name) {
                if (name.equals("shooter")) return type.cast(shooterMotor);
                if (name.equals("backspin")) return type.cast(backspinMotor);
                throw new AssertionError("Unexpected hardware: " + name);
            }
        });
    }

    private DcMotorEx motor(boolean backspin) {
        return (DcMotorEx) Proxy.newProxyInstance(DcMotorEx.class.getClassLoader(),
                new Class<?>[]{DcMotorEx.class}, (proxy, method, args) -> {
                    if (method.getName().equals("setVelocity") || method.getName().equals("setPower")) {
                        double command = method.getName().equals("setPower") ? 0 : (Double) args[0];
                        if (backspin) backspinCommand = command;
                        else shooterCommand = command;
                    }
                    return null;
                });
    }

    @After public void restoreConstants() throws Exception {
        for (Map.Entry<Field, Object> entry : originalConstants.entrySet()) {
            entry.getKey().set(null, entry.getValue());
        }
    }

    private String row(double time, boolean wait, boolean aiming, boolean enabled,
                       double velocity, double backspin) {
        String[] values = new String[RecordingFormat.COLUMN_COUNT];
        Arrays.fill(values, "0");
        values[0] = Double.toString(time);
        values[5] = "9";
        values[6] = "9";
        values[8] = "13";
        values[19] = aiming ? "1" : "0";
        values[20] = "1";
        values[23] = "3";
        values[25] = wait ? "1" : "0";
        values[26] = enabled ? "1" : "0";
        values[27] = Double.toString(velocity);
        values[28] = Double.toString(backspin);
        return String.join(",", values);
    }

    private List<ReplayOp.RobotFrame> load(String... rows) throws Exception {
        File file = directory.newFile();
        try (FileWriter writer = new FileWriter(file)) {
            writer.write(RecordingFormat.HEADER + "\n");
            for (String row : rows) writer.write(row + "\n");
        }
        return ReplayOp.loadRecording(file, true, false);
    }

    @Test public void manualReplayUsesBothRecordedMotorTargets() throws Exception {
        List<ReplayOp.RobotFrame> frames = load(
                row(0, false, false, true, 1400, 900),
                row(1, false, false, true, 1800, 1300));
        ReplayOp.applyShooterFrame(shooter, frames.get(0), false);
        assertEquals(1400, shooterCommand, 0);
        assertEquals(900, backspinCommand, 0);
        ReplayOp.applyShooterFrame(shooter, frames.get(1), false);
        assertEquals(1800, shooterCommand, 0);
        assertEquals(1300, backspinCommand, 0);
    }

    @Test public void automaticReplayUsesFixedSpeedsAndIgnoresDistance() throws Exception {
        List<ReplayOp.RobotFrame> frames = load(
                row(0, false, true, true, 1, 1),
                row(1, false, true, true, 2, 2));
        shooter.observeDistance(150);
        ReplayOp.applyShooterFrame(shooter, frames.get(0), false);
        assertEquals(1800, shooterCommand, 0);
        assertEquals(1800, backspinCommand, 0);
        shooter.observeDistance(250);
        shooter.update();
        assertEquals(1800, shooterCommand, 0);
        assertEquals(1800, backspinCommand, 0);
    }

    @Test public void waitMarkerDoesNotApplyItsShooterTransitionEarly() throws Exception {
        List<ReplayOp.RobotFrame> frames = load(
                row(0, false, false, true, 1400, 900),
                row(1, true, false, false, 0, 0));
        ReplayOp.applyShooterFrame(shooter, frames.get(0), false);
        ReplayOp.applyShooterFrame(shooter, frames.get(1), true);
        assertEquals(1400, shooterCommand, 0);
        ReplayOp.applyShooterFrame(shooter, frames.get(1), false);
        assertEquals(0, shooterCommand, 0);
        assertEquals(0, backspinCommand, 0);
    }
}
