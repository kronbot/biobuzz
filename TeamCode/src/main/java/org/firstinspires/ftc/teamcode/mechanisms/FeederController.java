package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.utils.Constants;

import dev.nextftc.robot.Mechanism;

/** Moves balls between the transfer and the shooter wheel. */
public final class FeederController implements Mechanism {
    private DcMotorEx feederMotor;

    public void initialize(HardwareMap hardwareMap) {
        feederMotor = hardwareMap.get(DcMotorEx.class, "feeder");
        feederMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        feederMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turnOff();
    }

    public void handleControls(boolean bumperHeld, boolean feedRequested, boolean shooterOn) {
        if (feedRequested && shooterOn) {
            setPower(Constants.FEEDER_FORWARD_POWER);
        } else if (bumperHeld) {
            setPower(-Constants.FEEDER_REVERSE_POWER);
        } else {
            turnOff();
        }
    }

    public void setReplayPower(double recordedPower, boolean shooterOn) {
        setPower(recordedPower > 0 && !shooterOn ? 0 : recordedPower);
    }

    public void setPower(double power) {
        if (feederMotor != null) feederMotor.setPower(power);
    }

    public void turnOff() {
        if (feederMotor != null) feederMotor.setPower(0);
    }

    public boolean isOn() {
        return Math.abs(getPower()) > 0;
    }

    public double getPower() {
        return feederMotor == null ? 0 : feederMotor.getPower();
    }

    public void telemetry(Telemetry telemetry) {
        telemetry.addLine("--- FEEDER ---");
        telemetry.addData("Power", "%.2f", getPower());
    }
}
