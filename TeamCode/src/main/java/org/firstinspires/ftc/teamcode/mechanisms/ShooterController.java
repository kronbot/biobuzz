package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.utils.Constants;

import dev.nextftc.robot.Mechanism;

/** The hub closes the velocity PIDF loop independently of the OpMode loop. */
public class ShooterController implements Mechanism {
    private DcMotorEx shooterMotor;
    private DcMotorEx backspinMotor;
    private Servo hoodServo;
    private double hoodTargetAngleDeg = Double.NaN;
    private double targetVelocity;
    private double backspinTargetVelocity;
    private boolean replayEnabled;
    private double distanceCm = Double.NaN;
    private String status = "OFF";

    public void initialize(HardwareMap hardwareMap) {
        distanceCm = Double.NaN;
        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooter");
        turnOff();
        backspinMotor = hardwareMap.get(DcMotorEx.class, "backspin");
        turnOff();
        hoodServo = hardwareMap.get(Servo.class, "hood");
        hoodServo.setDirection(Constants.SHOOTER_HOOD_REVERSED
                ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        if (!isHoodAngleValid(Constants.SHOOTER_HOOD_NEUTRAL_ANGLE_DEG)) {
            throw new IllegalArgumentException("Hood angle range and neutral angle must be finite and valid");
        }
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
        return isDistanceCalibrationValid()
                && validVelocity(Constants.SHOOTER_VELOCITY_1)
                && validVelocity(Constants.SHOOTER_VELOCITY_2)
                && validVelocity(Constants.SHOOTER_VELOCITY_3)
                && isHoodCalibrationValid();
    }

    private static boolean isDistanceCalibrationValid() {
        return Double.isFinite(Constants.SHOOTER_DISTANCE_1_CM)
                && Double.isFinite(Constants.SHOOTER_DISTANCE_2_CM)
                && Double.isFinite(Constants.SHOOTER_DISTANCE_3_CM)
                && Constants.SHOOTER_DISTANCE_1_CM >= 0
                && Constants.SHOOTER_DISTANCE_1_CM < Constants.SHOOTER_DISTANCE_2_CM
                && Constants.SHOOTER_DISTANCE_2_CM < Constants.SHOOTER_DISTANCE_3_CM;
    }

    public static boolean isHoodAngleValid(double angleDeg) {
        double min = Constants.SHOOTER_HOOD_MIN_ANGLE_DEG;
        double max = Constants.SHOOTER_HOOD_MAX_ANGLE_DEG;
        return Double.isFinite(min) && Double.isFinite(max) && max > min
                && Double.isFinite(max - min)
                && Double.isFinite(angleDeg) && angleDeg >= min && angleDeg <= max;
    }

    public static boolean isHoodCalibrationValid() {
        return isHoodAngleValid(Constants.SHOOTER_HOOD_NEUTRAL_ANGLE_DEG)
                && isHoodAngleValid(Constants.SHOOTER_HOOD_ANGLE_1_DEG)
                && isHoodAngleValid(Constants.SHOOTER_HOOD_ANGLE_2_DEG)
                && isHoodAngleValid(Constants.SHOOTER_HOOD_ANGLE_3_DEG);
    }

    /** Shared conversion for normal operation and the manual servo debug menu. */
    public static double hoodPositionForAngle(double angleDeg) {
        if (!isHoodAngleValid(angleDeg)) {
            throw new IllegalArgumentException("Hood angle must be within a valid configured range");
        }
        return (angleDeg - Constants.SHOOTER_HOOD_MIN_ANGLE_DEG)
                / (Constants.SHOOTER_HOOD_MAX_ANGLE_DEG - Constants.SHOOTER_HOOD_MIN_ANGLE_DEG);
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

    /** Pivot angle, interpolated independently of motor velocities (also used in replay). */
    public static double hoodAngleForDistance(double distanceCm) {
        if (!isDistanceCalibrationValid() || !isHoodCalibrationValid()
                || !Double.isFinite(distanceCm) || distanceCm < 0) {
            return Constants.SHOOTER_HOOD_NEUTRAL_ANGLE_DEG;
        }
        return interpolateForDistance(distanceCm, Constants.SHOOTER_HOOD_ANGLE_1_DEG,
                Constants.SHOOTER_HOOD_ANGLE_2_DEG, Constants.SHOOTER_HOOD_ANGLE_3_DEG);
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
            status = "Calibration required: set distance/velocity/hood points and hood range, then press X";
        } else {
            setTargetVelocity(velocityForDistance(distanceCm));
        }
    }

    /** Set a shooter velocity and derive the backspin from the current transmission. */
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
        this.distanceCm = distanceCm;
        if (stopPressed) turnOff();
        else if (startPressed || isOn()) turnOn(distanceCm);
    }

    public void update() {
        if (replayEnabled) {
            if (!Double.isFinite(distanceCm) || distanceCm < 0) {
                stopMotorsAndResetHood();
                status = "Invalid replay robot position or aim target";
                return;
            }
            if (!isCalibrationValid()) {
                stopMotorsAndResetHood();
                status = "Invalid replay distance/velocity/hood calibration";
                return;
            }
            targetVelocity = velocityForDistance(distanceCm);
            status = "ON (REPLAY LIVE)";
        }
        if (!isOn()) {
            setHoodAngle(Constants.SHOOTER_HOOD_NEUTRAL_ANGLE_DEG);
            return;
        }
        if (!isHoodCalibrationValid()) {
            stopMotorsAndResetHood();
            status = "Invalid hood angles or range; press X after fixing";
            return;
        }
        double velocity = backspinVelocityFor(targetVelocity);
        if (!validVelocity(velocity)) {
            stopMotorsAndResetHood();
            status = "Invalid shooter/backspin diameters, gear ratios or velocity"
                    + (replayEnabled ? "" : "; press X after fixing");
            return;
        }
        backspinTargetVelocity = velocity;
        setHoodAngle(hoodAngleForDistance(distanceCm));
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
        replayEnabled = false;
        stopMotorsAndResetHood();
        status = "OFF";
    }

    private void stopMotorsAndResetHood() {
        // Keep the replay request so valid live inputs can resume within the recorded ON interval.
        targetVelocity = 0;
        backspinTargetVelocity = 0;
        if (shooterMotor != null) shooterMotor.setPower(0);
        if (backspinMotor != null) backspinMotor.setPower(0);
        setHoodAngle(Constants.SHOOTER_HOOD_NEUTRAL_ANGLE_DEG);
    }

    private void setHoodAngle(double angleDeg) {
        // Never send an invalid command; retain the last valid position if neutral/range is invalid.
        if (!isHoodAngleValid(angleDeg)) return;
        hoodTargetAngleDeg = angleDeg;
        if (hoodServo != null) {
            hoodServo.setPosition(hoodPositionForAngle(angleDeg));
        }
    }

    public boolean isOn() { return targetVelocity > 0; }
    public double getTargetVelocity() { return targetVelocity; }
    public double getMeasuredVelocity() { return shooterMotor == null ? 0 : shooterMotor.getVelocity(); }
    public double getPower() { return shooterMotor == null ? 0 : shooterMotor.getPower(); }
    public double getBackspinTargetVelocity() { return backspinTargetVelocity; }
    public double getBackspinMeasuredVelocity() { return backspinMotor == null ? 0 : backspinMotor.getVelocity(); }
    public double getBackspinPower() { return backspinMotor == null ? 0 : backspinMotor.getPower(); }
    public double getHoodTargetAngleDeg() { return hoodTargetAngleDeg; }
    // The next update uses this distance for replay velocities and the hood angle.
    public void observeDistance(double distanceCm) { this.distanceCm = distanceCm; }
    public double getDistanceCm() { return distanceCm; }
    public String getStatus() { return status; }

    public void telemetry(Telemetry telemetry) {
        telemetry.addLine("--- SHOOTER ---");
        telemetry.addData("Shooter status", status);
        if (!isCalibrationValid()) telemetry.addLine("Shooter distance/velocity/hood calibration required");
        telemetry.addData("Hood target angle", "%.1f deg", hoodTargetAngleDeg);
        telemetry.addData("Hood calibration", isHoodCalibrationValid() ? "VALID" : "INVALID");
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
