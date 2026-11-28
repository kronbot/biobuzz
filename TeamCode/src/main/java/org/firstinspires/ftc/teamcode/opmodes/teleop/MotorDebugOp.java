package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.utils.Constants;

/** Direct motor test: no follower, camera, distance calibration or velocity PID. */
@TeleOp(name = "Debug - Motors", group = Constants.MAIN_GROUP)
public final class MotorDebugOp extends OpMode {
    enum Motor {
        LEFT_FRONT("leftFront", true), RIGHT_FRONT("rightFront", false),
        LEFT_REAR("leftRear", true), RIGHT_REAR("rightRear", false),
        INTAKE("intake", true), TRANSFER("transfer", true),
        SHOOTER("shooter", false), BACKSPIN("backspin", false);

        final String hardwareName;
        final boolean defaultReversed;

        Motor(String hardwareName, boolean defaultReversed) {
            this.hardwareName = hardwareName;
            this.defaultReversed = defaultReversed;
        }
    }

    enum Group {
        DRIVETRAIN("Drivetrain", Motor.LEFT_FRONT, Motor.RIGHT_FRONT,
                Motor.LEFT_REAR, Motor.RIGHT_REAR),
        INTAKE_TRANSFER("Intake + transfer", Motor.INTAKE, Motor.TRANSFER),
        TRANSFER("Transfer", Motor.TRANSFER), INTAKE("Intake", Motor.INTAKE),
        SHOOTER("Shooter", Motor.SHOOTER), BACKSPIN("Backspin", Motor.BACKSPIN),
        TRANSFER_SHOOTER_BACKSPIN("Transfer + shooter + backspin",
                Motor.TRANSFER, Motor.SHOOTER, Motor.BACKSPIN),
        TRANSFER_SHOOTER_BACKSPIN_INTAKE("Transfer + shooter + backspin + intake",
                Motor.TRANSFER, Motor.SHOOTER, Motor.BACKSPIN, Motor.INTAKE);

        final String label;
        final Motor[] motors;

        Group(String label, Motor... motors) {
            this.label = label;
            this.motors = motors;
        }

        int firstMotorRow() { return 2; }
        int rowCount() { return firstMotorRow() + motors.length; }

        boolean contains(Motor motor) {
            for (Motor member : motors) if (member == motor) return true;
            return false;
        }
    }

    /** Menu and hold-to-run interlock, independent of robot hardware. */
    static final class Menu {
        int groupIndex;
        int row;
        int powerStep = 2; // 10%, adjustable in steps of 5%.
        final boolean[] reversed = new boolean[Motor.values().length];
        private boolean armed;
        private boolean wasUp, wasDown, wasLeft, wasRight;

        Menu() {
            for (Motor motor : Motor.values()) reversed[motor.ordinal()] = motor.defaultReversed;
            reversed[Motor.BACKSPIN.ordinal()] = Constants.BACKSPIN_REVERSED;
        }

        Group group() { return Group.values()[groupIndex]; }
        double power() { return powerStep / 20.0; }

        boolean update(boolean up, boolean down, boolean left, boolean right,
                       boolean runHeld, boolean stopHeld) {
            boolean upPressed = up && !wasUp;
            boolean downPressed = down && !wasDown;
            boolean leftPressed = left && !wasLeft;
            boolean rightPressed = right && !wasRight;
            wasUp = up;
            wasDown = down;
            wasLeft = left;
            wasRight = right;

            boolean navigation = upPressed || downPressed || leftPressed || rightPressed;
            boolean stopForNavigation = navigation;
            if (upPressed != downPressed) {
                row = Math.floorMod(row + (downPressed ? 1 : -1), group().rowCount());
            }
            if (leftPressed != rightPressed) {
                int step = rightPressed ? 1 : -1;
                if (row == 0) {
                    groupIndex = Math.floorMod(groupIndex + step, Group.values().length);
                } else if (row == 1) {
                    powerStep = Math.max(0, Math.min(20, powerStep + step));
                } else {
                    Motor motor = group().motors[row - group().firstMotorRow()];
                    // Left selects REVERSE, right selects FORWARD for this motor only.
                    reversed[motor.ordinal()] = leftPressed;
                }
            }
            if (stopForNavigation || stopHeld) armed = false;
            else if (!runHeld) armed = true;
            return armed && runHeld && !stopHeld && !stopForNavigation;
        }

        void disarm() { armed = false; }
    }

    private final DcMotorEx[] motors = new DcMotorEx[Motor.values().length];
    private final DcMotorSimple.Direction[] originalDirections =
            new DcMotorSimple.Direction[Motor.values().length];
    private Menu menu;
    private boolean running;

    @Override public void init() {
        menu = new Menu();
        telemetry.setMsTransmissionInterval(100);
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }
        try {
            for (Motor motor : Motor.values()) {
                DcMotorEx device = hardwareMap.tryGet(DcMotorEx.class, motor.hardwareName);
                if (device == null) continue;
                int index = motor.ordinal();
                motors[index] = device;
                originalDirections[index] = device.getDirection();
                device.setPower(0);
                device.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                device.setZeroPowerBehavior(motor == Motor.SHOOTER || motor == Motor.BACKSPIN
                        ? DcMotor.ZeroPowerBehavior.FLOAT : DcMotor.ZeroPowerBehavior.BRAKE);
            }
        } catch (RuntimeException error) {
            stop();
            throw error;
        }
        showMenu(false);
    }

    @Override public void init_loop() {
        readMenu();
        menu.disarm();
        showMenu(false);
    }

    @Override public void start() {
        menu.disarm();
    }

    @Override public void loop() {
        try {
            running = readMenu() && groupAvailable();
            for (Motor motor : Motor.values()) {
                DcMotorEx device = motors[motor.ordinal()];
                if (device == null) continue;
                DcMotorSimple.Direction direction = menu.reversed[motor.ordinal()]
                        ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD;
                if (device.getDirection() != direction) {
                    device.setPower(0);
                    device.setDirection(direction);
                }
                device.setPower(running && menu.group().contains(motor) ? menu.power() : 0);
            }
            showMenu(true);
        } catch (RuntimeException error) {
            stop();
            throw error;
        }
    }

    private boolean readMenu() {
        return menu.update(gamepad1.dpad_up, gamepad1.dpad_down,
                gamepad1.dpad_left, gamepad1.dpad_right, gamepad1.a, gamepad1.b);
    }

    private boolean groupAvailable() {
        for (Motor motor : menu.group().motors) {
            if (motors[motor.ordinal()] == null) return false;
        }
        return true;
    }

    private void showMenu(boolean active) {
        telemetry.addLine("SUS/JOS: rand | STANGA/DREAPTA: modifica");
        telemetry.addLine("Tine X (PS) / A (Xbox): ruleaza | O / B: stop");
        telemetry.addLine("Dupa modificari: elibereaza X/A, apoi apasa din nou");
        telemetry.addData(mark(0) + "Grup", "%d/%d: %s",
                menu.groupIndex + 1, Group.values().length, menu.group().label);
        if (menu.group().motors.length > 0) {
            telemetry.addData(mark(1) + "Putere", "%.0f%% (pas 5%%)", menu.power() * 100);
        }
        for (int i = 0; i < menu.group().motors.length; i++) {
            Motor motor = menu.group().motors[i];
            telemetry.addData(mark(i + menu.group().firstMotorRow()) + motor.hardwareName,
                    menu.reversed[motor.ordinal()] ? "REVERSE" : "FORWARD");
        }
        telemetry.addData("Stare", status(active));
        telemetry.addLine("Test cu putere directa, fara PID de viteza");
        for (Motor motor : menu.group().motors) {
            DcMotorEx device = motors[motor.ordinal()];
            if (device == null) {
                telemetry.addData(motor.hardwareName + " feedback", "LIPSESTE din configuratia FTC");
            } else {
                telemetry.addData(motor.hardwareName + " feedback", "P %.2f | %.0f ticks/s | %d ticks",
                        device.getPower(), device.getVelocity(), device.getCurrentPosition());
            }
        }
        telemetry.update();
    }

    private String mark(int row) { return menu.row == row ? "> " : "  "; }

    private String status(boolean active) {
        if (!groupAvailable()) {
            return "BLOCAT: motor lipsa in grup";
        }
        if (!active) return "INIT: motoare oprite";
        return running && menu.powerStep > 0 ? "RULEAZA" : "OPRIT";
    }

    @Override public void stop() {
        running = false;
        if (menu != null) menu.disarm();
        RuntimeException failure = null;
        for (int i = 0; i < motors.length; i++) {
            if (motors[i] == null) continue;
            try {
                motors[i].setPower(0);
                if (originalDirections[i] != null) motors[i].setDirection(originalDirections[i]);
            } catch (RuntimeException error) {
                // Still attempt to stop every other motor if one hub command fails.
                if (failure == null) failure = error;
                else failure.addSuppressed(error);
            }
        }
        if (failure != null) throw failure;
    }
}
