package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.geometry.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.mechanisms.DriveController;
import org.firstinspires.ftc.teamcode.mechanisms.FeederController;
import org.firstinspires.ftc.teamcode.mechanisms.IntakeController;
import org.firstinspires.ftc.teamcode.mechanisms.IntakeRamp;
import org.firstinspires.ftc.teamcode.mechanisms.ShooterController;
import org.firstinspires.ftc.teamcode.mechanisms.LimelightController;
import org.firstinspires.ftc.teamcode.mechanisms.TransferController;

import java.util.Collections;
import java.util.LinkedHashSet;
import java.util.Set;

import dev.nextftc.robot.Mechanism;
import dev.nextftc.robot.NextRobot;

public final class KronBot implements NextRobot {
    public final DriveController drive = new DriveController(this);
    public final IntakeController intake = new IntakeController();
    public final IntakeRamp intakeRamp = new IntakeRamp();

    public final ShooterController shooter = new ShooterController();
    public final TransferController transfer = new TransferController();
    public final FeederController feeder = new FeederController();
    public final LimelightController vision = new LimelightController();
    public Follower follower;
    private final Set<Mechanism> mechanisms;

    public KronBot() {
        Set<Mechanism> mechanisms = new LinkedHashSet<>();
        mechanisms.add(drive);
        mechanisms.add(vision);
        mechanisms.add(intake);
        mechanisms.add(intakeRamp);
        mechanisms.add(transfer);
        mechanisms.add(feeder);
        mechanisms.add(shooter);
        this.mechanisms = Collections.unmodifiableSet(mechanisms);
    }

    @Override
    public Set<Mechanism> getMechanisms() {
        return mechanisms;
    }

    public void initialize(HardwareMap hardwareMap, Pose startingPose) {
        follower = org.firstinspires.ftc.teamcode.pedroPathing.Constants.createFollower(hardwareMap);
        follower.setStartingPose(startingPose);
        follower.update();
        drive.initialize();
        intake.initialize(hardwareMap);
        intakeRamp.initialize(hardwareMap);
        transfer.initialize(hardwareMap);
        feeder.initialize(hardwareMap);
        shooter.initialize(hardwareMap);
    }

    public void update() {
        if (follower != null) {
            follower.update();
            shooter.observeDistance(drive.getSelectedAimDistanceCm());
        }
        shooter.update();
    }

    public void setPose(Pose pose) {
        follower.setPose(pose);
    }

    public void stop() {
        try {
            drive.stop();
        } finally {
            try {
                intake.turnOff();
            } finally {
                try {
                    transfer.turnOff();
                } finally {
                    try {
                        feeder.turnOff();
                    } finally {
                        try {
                            shooter.turnOff();
                        } finally {
                            intakeRamp.retract();
                        }
                    }
                }
            }
        }
    }

    public void release() {
        try {
            stop();
        } finally {
            follower = null;
            vision.stop();
        }
    }
}
