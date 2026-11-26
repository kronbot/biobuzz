package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.utils.Constants;

import dev.nextftc.robot.Mechanism;

/** The hub closes the velocity PIDF loop independently of the OpMode loop. */
public class ShooterController implements Mechanism {
    private DcMotorEx shooterMotor;
    private DcMotorEx backspinMotor;
    private double targetVelocity;
    private double backspinTargetVelocity;
    private boolean replayVelocities;
    private double distanceCm = Double.NaN;
    private String status = "OFF";

    public void initialize(HardwareMap hardwareMap) {
        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooter");
        turnOff();
        backspinMotor = hardwareMap.get(DcMotorEx.class, "backspin");
        turnOff();
        backspinMotor.setDirection(Constants.BACKSPIN_REVERSED
                ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        backspinMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        backspinMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        if (Constants.SHOOTER_CUSTOM_PIDF_ENABLED) {
            double[] gains = {Constants.SHOOTER_KP, Constants.SHOOTER_KI,
                    Constants.SHOOTER_KD, Constants.SHOOTER_KF};
            for (double gain : gains) {
                if (!Double.isFinite(gain) || gain < 0) {
                    throw new IllegalArgumentException("Shooter PIDF gains must be finite and nonnegative");
                }
            }
            shooterMotor.setVelocityPIDFCoefficients(gains[0], gains[1], gains[2], gains[3]);
        }
        if (Constants.BACKSPIN_CUSTOM_PIDF_ENABLED) {
            double[] gains = {Constants.BACKSPIN_KP, Constants.BACKSPIN_KI,
                    Constants.BACKSPIN_KD, Constants.BACKSPIN_KF};
            for (double gain : gains) {
                if (!Double.isFinite(gain) || gain < 0) {
                    throw new IllegalArgumentException("Backspin PIDF gains must be finite and nonnegative");
                }
            }
            backspinMotor.setVelocityPIDFCoefficients(gains[0], gains[1], gains[2], gains[3]);
        }
    }

    public static boolean isCalibrationValid() {
        return Double.isFinite(Constants.SHOOTER_DISTANCE_1_CM)
                && Double.isFinite(Constants.SHOOTER_DISTANCE_2_CM)
                && Double.isFinite(Constants.SHOOTER_DISTANCE_3_CM)
                && Constants.SHOOTER_DISTANCE_1_CM >= 0
                && Constants.SHOOTER_DISTANCE_1_CM < Constants.SHOOTER_DISTANCE_2_CM
                && Constants.SHOOTER_DISTANCE_2_CM < Constants.SHOOTER_DISTANCE_3_CM
                && validVelocity(Constants.SHOOTER_VELOCITY_1)
                && validVelocity(Constants.SHOOTER_VELOCITY_2)
                && validVelocity(Constants.SHOOTER_VELOCITY_3);
    }

    private static boolean validVelocity(double velocity) {
        return Double.isFinite(velocity) && velocity > 0;
    }

    public static double velocityForDistance(double distanceCm) {
        if (!isCalibrationValid() || !Double.isFinite(distanceCm) || distanceCm < 0) {
            return 0;
        }
        if (distanceCm <= Constants.SHOOTER_DISTANCE_1_CM) return Constants.SHOOTER_VELOCITY_1;
        if (distanceCm >= Constants.SHOOTER_DISTANCE_3_CM) return Constants.SHOOTER_VELOCITY_3;
        boolean near = distanceCm <= Constants.SHOOTER_DISTANCE_2_CM;
        double start = near ? Constants.SHOOTER_DISTANCE_1_CM : Constants.SHOOTER_DISTANCE_2_CM;
        double end = near ? Constants.SHOOTER_DISTANCE_2_CM : Constants.SHOOTER_DISTANCE_3_CM;
        double startVelocity = near ? Constants.SHOOTER_VELOCITY_1 : Constants.SHOOTER_VELOCITY_2;
        double endVelocity = near ? Constants.SHOOTER_VELOCITY_2 : Constants.SHOOTER_VELOCITY_3;
        return startVelocity + (endVelocity - startVelocity) * ((distanceCm - start) / (end - start));
    }

    public void turnOn(double distanceCm) {
        this.distanceCm = distanceCm;
        if (!Double.isFinite(distanceCm) || distanceCm < 0) {
            turnOff();
            status = "Invalid robot position or aim target; press X after fixing";
        } else if (!isCalibrationValid()) {
            turnOff();
            status = "Calibration required: set all three distance/velocity points, then press X";
        } else {
            setTargetVelocity(velocityForDistance(distanceCm));
        }
    }

    /** Set a shooter velocity and derive the backspin from the current transmission. */
    public void setTargetVelocity(double velocity) {
        replayVelocities = false;
        if (!validVelocity(velocity)) {
            turnOff();
            if (velocity != 0) status = "Invalid shooter velocity";
            return;
        }
        targetVelocity = velocity;
        status = "ON";
        update();
    }

    /** Preserve both recorded setpoints across update(), independent of calibration. */
    public void setReplayVelocities(double shooterVelocity, double backspinVelocity) {
        if (shooterVelocity == 0 && backspinVelocity == 0) {
            turnOff();
        } else if (!validVelocity(shooterVelocity) || !validVelocity(backspinVelocity)) {
            turnOff();
            status = "Invalid replay shooter/backspin velocities";
        } else {
            replayVelocities = true;
            targetVelocity = shooterVelocity;
            backspinTargetVelocity = backspinVelocity;
            status = "ON (REPLAY)";
            update();
        }
    }

    public void handleButtons(boolean startPressed, boolean stopPressed, double distanceCm) {
        this.distanceCm = distanceCm;
        if (stopPressed) turnOff();
        else if (startPressed || isOn()) turnOn(distanceCm);
    }

    public void update() {
        if (!isOn()) return;
        double velocity = replayVelocities ? backspinTargetVelocity : backspinVelocityFor(targetVelocity);
        if (!validVelocity(velocity)) {
            turnOff();
            status = "Invalid shooter/backspin diameters, gear ratios or velocity; press X after fixing";
            return;
        }
        backspinTargetVelocity = velocity;
        if (shooterMotor != null) shooterMotor.setVelocity(targetVelocity);
        if (backspinMotor != null) backspinMotor.setVelocity(backspinTargetVelocity);
    }

    /** Same motor/encoder type: match wheel surface speeds using motor ticks/s. */
    public static double backspinVelocityFor(double shooterVelocity) {
        if (!validVelocity(shooterVelocity)
                || !validVelocity(Constants.SHOOTER_WHEEL_DIAMETER_CM)
                || !validVelocity(Constants.BACKSPIN_WHEEL_DIAMETER_CM)
                || !validVelocity(Constants.SHOOTER_GEAR_RATIO)
                || !validVelocity(Constants.BACKSPIN_GEAR_RATIO)) return 0;
        double velocity = shooterVelocity
                * (Constants.SHOOTER_WHEEL_DIAMETER_CM / Constants.BACKSPIN_WHEEL_DIAMETER_CM)
                * (Constants.BACKSPIN_GEAR_RATIO / Constants.SHOOTER_GEAR_RATIO);
        return validVelocity(velocity) ? velocity : 0;
    }

    public void turnOff() {
        replayVelocities = false;
        targetVelocity = 0;
        backspinTargetVelocity = 0;
        status = "OFF";
        if (shooterMotor != null) shooterMotor.setPower(0);
        if (backspinMotor != null) backspinMotor.setPower(0);
    }

    public boolean isOn() { return targetVelocity > 0; }
    public double getTargetVelocity() { return targetVelocity; }
    public double getMeasuredVelocity() { return shooterMotor == null ? 0 : shooterMotor.getVelocity(); }
    public double getPower() { return shooterMotor == null ? 0 : shooterMotor.getPower(); }
    public double getBackspinTargetVelocity() { return backspinTargetVelocity; }
    public double getBackspinMeasuredVelocity() { return backspinMotor == null ? 0 : backspinMotor.getVelocity(); }
    public double getBackspinPower() { return backspinMotor == null ? 0 : backspinMotor.getPower(); }
    // Observing distance must never change the recorded replay setpoint.
    public void observeDistance(double distanceCm) { this.distanceCm = distanceCm; }
    public double getDistanceCm() { return distanceCm; }
    public String getStatus() { return status; }

    public void telemetry(Telemetry telemetry) {
        telemetry.addLine("--- SHOOTER ---");
        telemetry.addData("Shooter status", status);
        if (!isCalibrationValid()) telemetry.addLine("Shooter distance calibration required");
        telemetry.addData("Shooter distance", "%.1f cm", distanceCm);
        telemetry.addData("Shooter target / measured", "%.1f / %.1f ticks/s",
                targetVelocity, getMeasuredVelocity());
        telemetry.addData("Shooter velocity error", "%.1f ticks/s", targetVelocity - getMeasuredVelocity());
        telemetry.addData("Shooter power", "%.3f", getPower());
        telemetry.addData("Backspin target / measured", "%.1f / %.1f ticks/s",
                backspinTargetVelocity, getBackspinMeasuredVelocity());
        telemetry.addData("Backspin velocity error", "%.1f ticks/s",
                backspinTargetVelocity - getBackspinMeasuredVelocity());
        telemetry.addData("Backspin power", "%.3f", getBackspinPower());
    }
}
