package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;
import org.firstinspires.ftc.teamcode.utils.Constants;

import dev.nextftc.robot.Mechanism;

public final class LimelightController implements Mechanism {
    private static final long APRIL_TAG_MAX_AGE_MS = 100;
    private static final long PIPELINE_RETRY_NANOS = 100_000_000L;
    private static Limelight3A limelight;
    private static double lastAimTxDeg = Double.NaN;
    private static long lastTargetSeenNanos;
    private static long lastPipelineCommandNanos;
    private static int pipelineNumber = -1;

    public void initialize(HardwareMap hardwareMap, int initialPipeline) {
        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        pipelineNumber = -1;
        lastPipelineCommandNanos = 0;
        selectPipeline(initialPipeline);
    }

    public void start() {
        limelight.start();
    }

    public int getSelectedPipeline() {
        return pipelineNumber;
    }

    public void selectPipeline(int pipeline) {
        boolean changed = pipeline != pipelineNumber;
        if (changed) {
            pipelineNumber = pipeline;
            lastAimTxDeg = Double.NaN;
        }

        if (limelight == null) return;
        LLResult result = limelight.getLatestResult();
        boolean confirmed = result != null && result.getPipelineIndex() == pipelineNumber;
        long now = System.nanoTime();
        if (changed || (!confirmed && now - lastPipelineCommandNanos >= PIPELINE_RETRY_NANOS)) {
            limelight.pipelineSwitch(pipelineNumber);
            lastPipelineCommandNanos = now;
        }
    }

    public void stop() {
        lastAimTxDeg = Double.NaN;
        if (limelight != null) {
            limelight.stop();
            limelight = null;
        }
    }

    public static double getTx(){
        LLResult result = limelight.getLatestResult();
        boolean valid = result != null && result.isValid();
        if (!valid){
            return 0;
        }
        return result.getTx();
    }

    public static boolean seesArpilTag(){
        LLResult result = limelight.getLatestResult();
        boolean valid = result != null && result.isValid();
        return valid;
    }

    public enum AprilTagStatus {
        PRESENT,
        ABSENT,
        UNAVAILABLE
    }

    public static final class AprilTagObservation {
        public final AprilTagStatus status;
        public final long frameTimestampMillis;

        private AprilTagObservation(AprilTagStatus status, long frameTimestampMillis) {
            this.status = status;
            this.frameTimestampMillis = frameTimestampMillis;
        }
    }

    /** One fresh camera sample. ABSENT means the camera answered but saw no fiducial. */
    public AprilTagObservation observeAprilTag(int expectedPipeline) {
        if (limelight == null || pipelineNumber != expectedPipeline) {
            return new AprilTagObservation(AprilTagStatus.UNAVAILABLE, -1);
        }
        return classifyAprilTagResult(limelight.getLatestResult(), expectedPipeline);
    }

    static AprilTagObservation classifyAprilTagResult(LLResult result, int expectedPipeline) {
        if (result == null || result.getPipelineIndex() != expectedPipeline) {
            return new AprilTagObservation(AprilTagStatus.UNAVAILABLE, -1);
        }
        long ageMillis = result.getStaleness();
        if (ageMillis < 0 || ageMillis > APRIL_TAG_MAX_AGE_MS) {
            return new AprilTagObservation(
                    AprilTagStatus.UNAVAILABLE, result.getControlHubTimeStamp());
        }
        boolean hasFiducial = result.isValid()
                && result.getFiducialResults() != null
                && !result.getFiducialResults().isEmpty();
        return new AprilTagObservation(
                hasFiducial ? AprilTagStatus.PRESENT : AprilTagStatus.ABSENT,
                result.getControlHubTimeStamp());
    }

    /** A live fiducial result, independent of the autoaim dropout cache. */
    public boolean hasFreshAprilTag(int expectedPipeline) {
        return observeAprilTag(expectedPipeline).status == AprilTagStatus.PRESENT;
    }

    static boolean isFreshAprilTagResult(LLResult result, int expectedPipeline) {
        return classifyAprilTagResult(result, expectedPipeline).status == AprilTagStatus.PRESENT;
    }

    /** Returns the last valid tx for a short dropout, or NaN when it expires. */
    public static double getAimTx() {
        if (limelight == null) {
            lastAimTxDeg = Double.NaN;
            return Double.NaN;
        }

        LLResult result = limelight.getLatestResult();
        long now = System.nanoTime();
        if (result != null && result.isValid()
                && result.getPipelineIndex() == pipelineNumber
                && Double.isFinite(result.getTx())) {
            long ageMillis = Math.max(0L, result.getStaleness());
            if (ageMillis / 1000.0 < Constants.LIMELIGHT_AIM_HOLD_SECONDS) {
                lastAimTxDeg = result.getTx();
                // Re-reading an old frame must not restart the hold interval.
                lastTargetSeenNanos = now - ageMillis * 1_000_000L;
            }
        }

        double secondsSinceLastTarget = (now - lastTargetSeenNanos) / 1e9;
        if (Double.isFinite(lastAimTxDeg)
                && secondsSinceLastTarget < Constants.LIMELIGHT_AIM_HOLD_SECONDS) {
            return lastAimTxDeg;
        }
        return Double.NaN;
    }

    public void telemetry(Telemetry telemetry) {
        telemetry.addData("Limelight requested pipeline", pipelineNumber);
        LLResult result = limelight.getLatestResult();
        telemetry.addData("Limelight reported pipeline",
                result == null ? "NO RESULT" : result.getPipelineIndex());
        boolean valid = result != null && result.isValid();
        telemetry.addData("Vision target valid", valid);
        if (!valid) {
            return;
        }
        telemetry.addData("tx", "%.2f", result.getTx());
        telemetry.addData("ty", "%.2f", result.getTy());
        Pose3D botpose = result.getBotpose();
        if (botpose != null) {
            telemetry.addData("Limelight botpose", botpose);
        }
    }
}
