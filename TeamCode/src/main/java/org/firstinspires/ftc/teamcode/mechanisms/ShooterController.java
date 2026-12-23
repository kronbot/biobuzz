package org.firstinspires.ftc.teamcode.mechanisms;

import com.bylazar.telemetry.PanelsTelemetry;
import com.bylazar.telemetry.TelemetryManager;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.utils.Constants;

import dev.nextftc.robot.Mechanism;

/** The hub closes the velocity PIDF loop independently of the OpMode loop. */
public class ShooterController implements Mechanism {
    private static final double FIXED_VELOCITY = 1750;
    private DcMotorEx shooterMotor;
    private double targetVelocity;
    private boolean replayEnabled;
    private boolean fixedVelocityMode;
    private double distanceCm = Double.NaN;
    private String status = "OFF";

    public void initialize(HardwareMap hardwareMap) {
        fixedVelocityMode = false;
        distanceCm = Double.NaN;
        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooter");
        turnOff();
        shooterMotor.setDirection(DcMotor.Direction.REVERSE);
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
    }

    public static boolean isCalibrationValid() {
        return isDistanceCalibrationValid()
                && validVelocity(Constants.SHOOTER_VELOCITY_1)
                && validVelocity(Constants.SHOOTER_VELOCITY_2)
                && validVelocity(Constants.SHOOTER_VELOCITY_3);
    }

    private static boolean isDistanceCalibrationValid() {
        return Double.isFinite(Constants.SHOOTER_DISTANCE_1_CM)
                && Double.isFinite(Constants.SHOOTER_DISTANCE_2_CM)
                && Double.isFinite(Constants.SHOOTER_DISTANCE_3_CM)
                && Constants.SHOOTER_DISTANCE_1_CM >= 0
                && Constants.SHOOTER_DISTANCE_1_CM < Constants.SHOOTER_DISTANCE_2_CM
                && Constants.SHOOTER_DISTANCE_2_CM < Constants.SHOOTER_DISTANCE_3_CM;
    }

    private static boolean validVelocity(double velocity) {
        return Double.isFinite(velocity) && velocity > 0;
    }

    public static double velocityForDistance(double distanceCm) {
        if (!isCalibrationValid() || !Double.isFinite(distanceCm) || distanceCm < 0) {
            return 0;
        }
        return interpolateForDistance(distanceCm, Constants.SHOOTER_VELOCITY_1,
                Constants.SHOOTER_VELOCITY_2, Constants.SHOOTER_VELOCITY_3);
    }

    private static double interpolateForDistance(double distanceCm, double first, double second,
                                                 double third) {
        if (distanceCm <= Constants.SHOOTER_DISTANCE_1_CM) return first;
        if (distanceCm >= Constants.SHOOTER_DISTANCE_3_CM) return third;
        boolean near = distanceCm <= Constants.SHOOTER_DISTANCE_2_CM;
        double start = near ? Constants.SHOOTER_DISTANCE_1_CM : Constants.SHOOTER_DISTANCE_2_CM;
        double end = near ? Constants.SHOOTER_DISTANCE_2_CM : Constants.SHOOTER_DISTANCE_3_CM;
        double startValue = near ? first : second;
        double endValue = near ? second : third;
        return startValue + (endValue - startValue) * ((distanceCm - start) / (end - start));
    }

    public void turnOn(double distanceCm) {
        this.distanceCm = distanceCm;
        if (!Double.isFinite(distanceCm) || distanceCm < 0) {
            turnOff();
            status = "Invalid robot position or aim target; press X after fixing";
        } else if (!isCalibrationValid()) {
            turnOff();
            status = "Calibration required: set distance/velocity points, then press X";
        } else {
            setTargetVelocity(velocityForDistance(distanceCm));
        }
    }

    /** Set the shooter motor velocity in encoder ticks per second. */
    public void setTargetVelocity(double velocity) {
        replayEnabled = false;
        if (!validVelocity(velocity)) {
            turnOff();
            if (velocity != 0) status = "Invalid shooter velocity";
            return;
        }
        targetVelocity = velocity;
        status = "ON";
        update();
    }

    /** Replay supplies only the on/off state; all targets follow the live distance. */
    public void setReplayEnabled(boolean enabled) {
        if (!enabled) {
            turnOff();
            return;
        }
        replayEnabled = true;
        update();
    }

    public void handleButtons(boolean startPressed, boolean stopPressed, double distanceCm) {
        handleButtons(startPressed, stopPressed, false, distanceCm);
    }

    public void handleButtons(boolean startPressed, boolean stopPressed,
                              boolean toggleVelocityPressed, double distanceCm) {
        this.distanceCm = distanceCm;
        if (stopPressed) turnOff();
        else {
            if (toggleVelocityPressed && isOn()) fixedVelocityMode = !fixedVelocityMode;
            if (startPressed || isOn()) {
                if (fixedVelocityMode) setTargetVelocity(FIXED_VELOCITY);
                else turnOn(distanceCm);
            }
        }
    }

    public void update() {
        if (replayEnabled) {
            if (!Double.isFinite(distanceCm) || distanceCm < 0) {
                stopMotor();
                status = "Invalid replay robot position or aim target";
                return;
            }
            if (!isCalibrationValid()) {
                stopMotor();
                status = "Invalid replay distance/velocity calibration";
                return;
            }
            targetVelocity = velocityForDistance(distanceCm);
            status = "ON (REPLAY LIVE)";
        }
        if (!isOn()) return;
        if (shooterMotor != null) shooterMotor.setVelocity(targetVelocity);
    }

    public void turnOff() {
        replayEnabled = false;
        stopMotor();
        status = "OFF";
    }

    private void stopMotor() {
        // Keep the replay request so valid live inputs can resume within the recorded ON interval.
        targetVelocity = 0;
        if (shooterMotor != null) shooterMotor.setPower(0);
    }

    public boolean isOn() { return targetVelocity > 0; }
    public double getTargetVelocity() { return targetVelocity; }
    public double getMeasuredVelocity() { return shooterMotor == null ? 0 : shooterMotor.getVelocity(); }
    public double getPower() { return shooterMotor == null ? 0 : shooterMotor.getPower(); }
    // The next update uses this distance for the replay velocity.
    public void observeDistance(double distanceCm) { this.distanceCm = distanceCm; }
    public double getDistanceCm() { return distanceCm; }
    public String getStatus() { return status; }

    public void telemetry(Telemetry telemetry) {
        double actualVelocity = getMeasuredVelocity();
        double velocityError = targetVelocity - actualVelocity;
        TelemetryManager panelsTelemetry = PanelsTelemetry.INSTANCE.getTelemetry();
        panelsTelemetry.addData("Shooter Distance", distanceCm);
        panelsTelemetry.addData("Shooter Velocity Mode", fixedVelocityMode ? "FIXED 1750" : "AUTO DISTANCE");
        panelsTelemetry.addData("Shooter Desired Velocity", targetVelocity);
        panelsTelemetry.addData("Shooter Actual Velocity", actualVelocity);
        panelsTelemetry.addData("Shooter Velocity Error", velocityError);
        panelsTelemetry.update();

        telemetry.addLine("--- SHOOTER ---");
        telemetry.addData("Shooter status", status);
        telemetry.addData("Shooter velocity mode", fixedVelocityMode ? "FIXED 1750" : "AUTO DISTANCE");
        if (!isCalibrationValid()) telemetry.addLine("Shooter distance/velocity calibration required");
        telemetry.addData("Shooter distance", "%.1f cm", distanceCm);
        telemetry.addData("Shooter target / measured", "%.1f / %.1f ticks/s",
                targetVelocity, actualVelocity);
        telemetry.addData("Shooter velocity error", "%.1f ticks/s", velocityError);
        telemetry.addData("Shooter power", "%.3f", getPower());
    }
}
