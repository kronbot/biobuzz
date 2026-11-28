package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.utils.Constants;

import dev.nextftc.robot.Mechanism;

/** Two independently calibrated fixed-angle flywheels using hub velocity control. */
public class ShooterController implements Mechanism {
    private DcMotorEx shooterMotor;
    private DcMotorEx backspinMotor;
    private double targetVelocity;
    private double backspinTargetVelocity;
    private double manualShooterVelocity;
    private double manualBackspinVelocity;
    private double distanceCm = Double.NaN;
    private boolean enabled;
    private boolean automatic;
    private boolean replay;
    private String status = "OFF";

    public void initialize(HardwareMap hardwareMap) {
        distanceCm = Double.NaN;
        enabled = false;
        automatic = false;
        replay = false;
        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooter");
        backspinMotor = hardwareMap.get(DcMotorEx.class, "backspin");
        stopMotors();

        backspinMotor.setDirection(Constants.BACKSPIN_REVERSED
                ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        backspinMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        backspinMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        configurePidf(shooterMotor, Constants.SHOOTER_CUSTOM_PIDF_ENABLED,
                Constants.SHOOTER_KP, Constants.SHOOTER_KI,
                Constants.SHOOTER_KD, Constants.SHOOTER_KF, "Shooter");
        configurePidf(backspinMotor, Constants.BACKSPIN_CUSTOM_PIDF_ENABLED,
                Constants.BACKSPIN_KP, Constants.BACKSPIN_KI,
                Constants.BACKSPIN_KD, Constants.BACKSPIN_KF, "Backspin");

        manualShooterVelocity = clampManual(Constants.MANUAL_SHOOTER_VELOCITY,
                Constants.SHOOTER_MAX_VELOCITY);
        manualBackspinVelocity = clampManual(Constants.MANUAL_BACKSPIN_VELOCITY,
                Constants.BACKSPIN_MAX_VELOCITY);
        status = "OFF";
    }

    private static void configurePidf(DcMotorEx motor, boolean enabled,
                                      double p, double i, double d, double f, String name) {
        if (!enabled) return;
        double[] gains = {p, i, d, f};
        for (double gain : gains) {
            if (!Double.isFinite(gain) || gain < 0) {
                throw new IllegalArgumentException(name + " PIDF gains must be finite and nonnegative");
            }
        }
        motor.setVelocityPIDFCoefficients(p, i, d, f);
    }

    public static boolean isCalibrationValid() {
        return isDistanceCalibrationValid()
                && validTarget(Constants.SHOOTER_VELOCITY_1, Constants.SHOOTER_MAX_VELOCITY)
                && validTarget(Constants.SHOOTER_VELOCITY_2, Constants.SHOOTER_MAX_VELOCITY)
                && validTarget(Constants.SHOOTER_VELOCITY_3, Constants.SHOOTER_MAX_VELOCITY)
                && validTarget(Constants.BACKSPIN_VELOCITY_1, Constants.BACKSPIN_MAX_VELOCITY)
                && validTarget(Constants.BACKSPIN_VELOCITY_2, Constants.BACKSPIN_MAX_VELOCITY)
                && validTarget(Constants.BACKSPIN_VELOCITY_3, Constants.BACKSPIN_MAX_VELOCITY);
    }

    private static boolean isDistanceCalibrationValid() {
        return Double.isFinite(Constants.SHOOTER_DISTANCE_1_CM)
                && Double.isFinite(Constants.SHOOTER_DISTANCE_2_CM)
                && Double.isFinite(Constants.SHOOTER_DISTANCE_3_CM)
                && Constants.SHOOTER_DISTANCE_1_CM >= 0
                && Constants.SHOOTER_DISTANCE_1_CM < Constants.SHOOTER_DISTANCE_2_CM
                && Constants.SHOOTER_DISTANCE_2_CM < Constants.SHOOTER_DISTANCE_3_CM;
    }

    private static boolean validTarget(double velocity, double maximum) {
        return Double.isFinite(velocity) && velocity > 0
                && Double.isFinite(maximum) && maximum > 0 && velocity <= maximum;
    }

    public static double shooterVelocityForDistance(double distanceCm) {
        if (!isCalibrationValid() || !validDistance(distanceCm)) return 0;
        return interpolateForDistance(distanceCm, Constants.SHOOTER_VELOCITY_1,
                Constants.SHOOTER_VELOCITY_2, Constants.SHOOTER_VELOCITY_3);
    }

    public static double backspinVelocityForDistance(double distanceCm) {
        if (!isCalibrationValid() || !validDistance(distanceCm)) return 0;
        return interpolateForDistance(distanceCm, Constants.BACKSPIN_VELOCITY_1,
                Constants.BACKSPIN_VELOCITY_2, Constants.BACKSPIN_VELOCITY_3);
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

    private static boolean validDistance(double distanceCm) {
        return Double.isFinite(distanceCm) && distanceCm >= 0;
    }

    public void handleButtons(boolean startPressed, boolean stopPressed, double distanceCm,
                              boolean useAutoAim, boolean increasePressed, boolean decreasePressed) {
        this.distanceCm = distanceCm;
        if (increasePressed != decreasePressed) {
            adjustManualVelocities(increasePressed ? 1 : -1);
        }
        if (stopPressed) {
            turnOff();
            return;
        }
        if (startPressed) enabled = true;
        if (enabled) {
            automatic = useAutoAim;
            replay = false;
            update();
        }
    }

    public void adjustManualVelocities(int direction) {
        if (direction == 0) return;
        manualShooterVelocity = clampManual(manualShooterVelocity
                + Math.copySign(Constants.MANUAL_SHOOTER_STEP, direction),
                Constants.SHOOTER_MAX_VELOCITY);
        manualBackspinVelocity = clampManual(manualBackspinVelocity
                + Math.copySign(Constants.MANUAL_BACKSPIN_STEP, direction),
                Constants.BACKSPIN_MAX_VELOCITY);
        if (enabled && !automatic) update();
    }

    private static double clampManual(double value, double maximum) {
        if (!Double.isFinite(value) || !Double.isFinite(maximum)
                || !Double.isFinite(Constants.MANUAL_MIN_VELOCITY)
                || maximum < Constants.MANUAL_MIN_VELOCITY) return 0;
        return Math.max(Constants.MANUAL_MIN_VELOCITY, Math.min(maximum, value));
    }

    /** Replay uses live distance targets while auto-aiming and recorded targets otherwise. */
    public void setReplayState(boolean enabled, boolean useAutoAim,
                               double recordedShooterVelocity, double recordedBackspinVelocity) {
        if (!enabled) {
            turnOff();
            return;
        }
        this.enabled = true;
        automatic = useAutoAim;
        replay = true;
        if (!automatic) {
            manualShooterVelocity = clampManual(recordedShooterVelocity,
                    Constants.SHOOTER_MAX_VELOCITY);
            manualBackspinVelocity = clampManual(recordedBackspinVelocity,
                    Constants.BACKSPIN_MAX_VELOCITY);
        }
        update();
    }

    public void update() {
        if (!enabled) {
            stopMotors();
            return;
        }

        if (automatic) {
            if (Constants.AUTOAIM_SPEED_INTERPOLATION_ENABLED) {
                if (!validDistance(distanceCm)) {
                    stopMotors();
                    status = "Invalid robot position or aim target";
                    return;
                }
                if (!isCalibrationValid()) {
                    stopMotors();
                    status = "Invalid distance/shooter/backspin calibration";
                    return;
                }
                targetVelocity = shooterVelocityForDistance(distanceCm);
                backspinTargetVelocity = backspinVelocityForDistance(distanceCm);
            } else {
                if (!validTarget(Constants.AUTOAIM_FIXED_SHOOTER_VELOCITY,
                        Constants.SHOOTER_MAX_VELOCITY)
                        || !validTarget(Constants.AUTOAIM_FIXED_BACKSPIN_VELOCITY,
                        Constants.BACKSPIN_MAX_VELOCITY)) {
                    stopMotors();
                    status = "Invalid fixed autoaim shooter/backspin targets";
                    return;
                }
                targetVelocity = Constants.AUTOAIM_FIXED_SHOOTER_VELOCITY;
                backspinTargetVelocity = Constants.AUTOAIM_FIXED_BACKSPIN_VELOCITY;
            }
            status = replay ? "ON (REPLAY AUTO)" : "ON (AUTOAIM)";
        } else {
            if (!validTarget(manualShooterVelocity, Constants.SHOOTER_MAX_VELOCITY)
                    || !validTarget(manualBackspinVelocity, Constants.BACKSPIN_MAX_VELOCITY)) {
                stopMotors();
                status = "Invalid manual shooter/backspin targets";
                return;
            }
            targetVelocity = manualShooterVelocity;
            backspinTargetVelocity = manualBackspinVelocity;
            status = replay ? "ON (REPLAY MANUAL)" : "ON (MANUAL)";
        }

        if (shooterMotor != null) shooterMotor.setVelocity(targetVelocity);
        if (backspinMotor != null) backspinMotor.setVelocity(backspinTargetVelocity);
    }

    public void turnOff() {
        enabled = false;
        replay = false;
        stopMotors();
        status = "OFF";
    }

    private void stopMotors() {
        targetVelocity = 0;
        backspinTargetVelocity = 0;
        if (shooterMotor != null) shooterMotor.setPower(0);
        if (backspinMotor != null) backspinMotor.setPower(0);
    }

    public boolean isOn() { return enabled; }
    public boolean isAutomatic() { return automatic; }
    public double getTargetVelocity() { return targetVelocity; }
    public double getMeasuredVelocity() { return shooterMotor == null ? 0 : shooterMotor.getVelocity(); }
    public double getPower() { return shooterMotor == null ? 0 : shooterMotor.getPower(); }
    public double getBackspinTargetVelocity() { return backspinTargetVelocity; }
    public double getBackspinMeasuredVelocity() { return backspinMotor == null ? 0 : backspinMotor.getVelocity(); }
    public double getBackspinPower() { return backspinMotor == null ? 0 : backspinMotor.getPower(); }
    public double getManualShooterVelocity() { return manualShooterVelocity; }
    public double getManualBackspinVelocity() { return manualBackspinVelocity; }
    public void observeDistance(double distanceCm) { this.distanceCm = distanceCm; }
    public double getDistanceCm() { return distanceCm; }
    public String getStatus() { return status; }

    public void telemetry(Telemetry telemetry) {
        telemetry.addLine("--- SHOOTER ---");
        telemetry.addData("Shooter status", status);
        telemetry.addData("Mode", automatic
                ? (Constants.AUTOAIM_SPEED_INTERPOLATION_ENABLED
                ? "AUTOAIM (DISTANCE SPEED)" : "AUTOAIM (FIXED SPEED)")
                : "MANUAL");
        if (Constants.AUTOAIM_SPEED_INTERPOLATION_ENABLED && !isCalibrationValid()) {
            telemetry.addLine("Autoaim speed calibration invalid");
        }
        telemetry.addData("Aim distance", "%.1f cm", distanceCm);
        telemetry.addData("Manual shooter / backspin", "%.0f / %.0f ticks/s",
                manualShooterVelocity, manualBackspinVelocity);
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
