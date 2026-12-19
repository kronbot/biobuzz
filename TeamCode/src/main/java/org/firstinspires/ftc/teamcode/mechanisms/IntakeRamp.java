package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.utils.Constants;

import dev.nextftc.robot.Mechanism;

/** Servo ramp that guides balls from the flower into the intake. */
public final class IntakeRamp implements Mechanism {
    private Servo servo;
    private boolean deployed;

    public void initialize(HardwareMap hardwareMap) {
        servo = hardwareMap.get(Servo.class, "intakeRamp");
        servo.setDirection(Servo.Direction.FORWARD);
        retract();
    }

    public void deploy() { setDeployed(true); }
    public void retract() { setDeployed(false); }
    public void toggle() { setDeployed(!deployed); }

    public void setDeployed(boolean deployed) {
        if (servo != null) {
            servo.setPosition(deployed ? Constants.INTAKE_RAMP_DEPLOYED_POSITION
                    : Constants.INTAKE_RAMP_RETRACTED_POSITION);
        }
        this.deployed = deployed;
    }

    public boolean isDeployed() { return deployed; }

    public void telemetry(Telemetry telemetry) {
        telemetry.addData("Intake ramp", deployed ? "DEPLOYED" : "RETRACTED");
        telemetry.addData("Ramp commanded position", "%.3f", deployed
                ? Constants.INTAKE_RAMP_DEPLOYED_POSITION : Constants.INTAKE_RAMP_RETRACTED_POSITION);
    }
}
