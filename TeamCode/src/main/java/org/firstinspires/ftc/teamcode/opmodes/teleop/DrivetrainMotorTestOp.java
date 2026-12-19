package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.utils.Constants;

/** Hold one D-pad button to identify a single drivetrain motor. */
@TeleOp(name = "Debug - Drivetrain Motor Test", group = Constants.MAIN_GROUP)
public final class DrivetrainMotorTestOp extends OpMode {
    private static final double TEST_POWER = 0.15;
    private static final String[] NAMES = {"leftFront", "rightFront", "leftRear", "rightRear"};
    private final DcMotor[] motors = new DcMotor[NAMES.length];

    @Override public void init() {
        try {
            for (int i = 0; i < motors.length; i++) {
                motors[i] = hardwareMap.tryGet(DcMotor.class, NAMES[i]);
                if (motors[i] == null) continue;
                motors[i].setPower(0);
                motors[i].setDirection(i == 0 || i == 2
                        ? DcMotorSimple.Direction.REVERSE : DcMotorSimple.Direction.FORWARD);
                motors[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                motors[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            }
            showStatus(-1);
        } catch (RuntimeException error) {
            stop();
            throw error;
        }
    }

    @Override public void init_loop() {
        showStatus(-1);
    }

    @Override public void loop() {
        boolean[] pressed = {gamepad1.dpad_up, gamepad1.dpad_right,
                gamepad1.dpad_left, gamepad1.dpad_down};
        int selected = -1;
        int count = 0;
        for (int i = 0; i < pressed.length; i++) {
            if (pressed[i]) {
                selected = i;
                count++;
            }
        }
        // Multiple buttons or B/circle stop every motor.
        if (count != 1 || gamepad1.b) selected = -1;
        try {
            // Stop the previous motor before starting the next one.
            for (int i = 0; i < motors.length; i++) {
                if (motors[i] != null && i != selected) motors[i].setPower(0);
            }
            if (selected >= 0 && motors[selected] != null) {
                motors[selected].setPower(TEST_POWER);
            }
            showStatus(selected);
        } catch (RuntimeException error) {
            stop();
            throw error;
        }
    }

    private void showStatus(int selected) {
        telemetry.addLine("SUS: leftFront (stanga fata) | DREAPTA: rightFront (dreapta fata)");
        telemetry.addLine("STANGA: leftRear (stanga spate) | JOS: rightRear (dreapta spate)");
        telemetry.addLine("Tine un singur buton pentru test. Elibereaza pentru STOP. O/B: STOP.");
        telemetry.addData("Putere", "%.0f%%", TEST_POWER * 100);
        telemetry.addData("Motor activ", selected < 0 ? "OPRIT"
                : (motors[selected] == null ? NAMES[selected] + " LIPSESTE" : NAMES[selected]));
        for (int i = 0; i < motors.length; i++) {
            if (motors[i] == null) telemetry.addData(NAMES[i], "LIPSESTE din configuratia FTC");
        }
        telemetry.update();
    }

    @Override public void stop() {
        RuntimeException failure = null;
        for (DcMotor motor : motors) {
            if (motor == null) continue;
            try {
                motor.setPower(0);
            } catch (RuntimeException error) {
                if (failure == null) failure = error;
                else failure.addSuppressed(error);
            }
        }
        if (failure != null) throw failure;
    }
}
