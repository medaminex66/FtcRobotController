package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose3D;

import java.util.List;

public class VisionSubsystem {
    public enum Alliance { RED, BLUE }

    public enum Target {
        RED_AUTO("RED auto (upward CELL)", Alliance.RED, -1),
        BLUE_AUTO("BLUE auto (upward CELL)", Alliance.BLUE, -1),
        RED_SCORING("RED SCORING 30-33", Alliance.RED, 0),
        RED_AUDIENCE("RED AUDIENCE 34-37", Alliance.RED, 1),
        BLUE_SCORING("BLUE SCORING 42-45", Alliance.BLUE, 3),
        BLUE_AUDIENCE("BLUE AUDIENCE 38-41", Alliance.BLUE, 2);

        public final String label;
        final Alliance alliance;
        final int cell;

        Target(String label, Alliance alliance, int cell) {
            this.label = label;
            this.alliance = alliance;
            this.cell = cell;
        }
    }

    private final Limelight3A limelight;
    private Alliance alliance = Alliance.RED;
    private Target target = Target.RED_AUTO;
    private int fixedCell = -1;

    private boolean hasTarget = false;
    private int cell = -1;
    private int tagCount = 0;
    private double txDeg = 0, tyDeg = 0, aimOffsetDeg = 0;
    private String debug = "";
    private String rawStatus = "";

    public VisionSubsystem(HardwareMap hardwareMap) {
        limelight = hardwareMap.get(Limelight3A.class, RobotConfig.LIMELIGHT);
        limelight.setPollRateHz(100);
        limelight.pipelineSwitch(RobotConfig.LIMELIGHT_PIPELINE);
        limelight.start();
    }

    public void setAlliance(Alliance alliance) {
        this.alliance = alliance;
    }

    public Alliance getAlliance() {
        return alliance;
    }

    public void changeTarget(int step) {
        int n = Target.values().length;
        target = Target.values()[(target.ordinal() + step + n) % n];
        alliance = target.alliance;
        fixedCell = target.cell;
    }

    public Target getTarget() {
        return target;
    }

    public void update() {
        hasTarget = false;
        cell = -1;
        tagCount = 0;
        debug = "";

        int first, groups;
        if (fixedCell >= 0) {
            first = RobotConfig.RED_FIRST_TAG + 4 * fixedCell;
            groups = 1;
        } else {
            first = alliance == Alliance.RED ? RobotConfig.RED_FIRST_TAG : RobotConfig.BLUE_FIRST_TAG;
            groups = 2;
        }
        String accept = first + "-" + (first + 4 * groups - 1);

        if (!limelight.isConnected()) { rawStatus = "NOT CONNECTED - check USB / config name \"" + RobotConfig.LIMELIGHT + "\""; return; }
        LLResult result = limelight.getLatestResult();
        if (result == null) { rawStatus = "no result yet (Limelight still booting?)"; return; }
        if (!result.isValid()) {
            rawStatus = String.format("no valid target  (pipeline %d, want %d, stale %d ms)",
                    result.getPipelineIndex(), RobotConfig.LIMELIGHT_PIPELINE, result.getStaleness());
            return;
        }
        List<FiducialResult> fiducials = result.getFiducialResults();
        if (fiducials == null || fiducials.isEmpty()) {
            rawStatus = String.format("valid result but 0 AprilTags (pipeline %d is not an AprilTag pipeline?)",
                    result.getPipelineIndex());
            return;
        }
        StringBuilder ids = new StringBuilder();
        for (FiducialResult fid : fiducials) ids.append(ids.length() == 0 ? "" : ", ").append(fid.getFiducialId());
        rawStatus = "sees tags " + ids + "   (target accepts " + accept + ")";

        int[] count = new int[2];
        double[] sumTx = new double[2], sumTy = new double[2], sumOffset = new double[2];

        for (FiducialResult fid : fiducials) {
            int id = fid.getFiducialId();
            if (id < first || id >= first + 4 * groups) continue;
            int c = (id - first) / 4;

            double roll = tagRollDeg(fid);
            debug += String.format("id %d: tx %.1f  ty %.1f  roll %.0f%n",
                    id, fid.getTargetXDegrees(), fid.getTargetYDegrees(), roll);
            if (RobotConfig.VISION_USE_ROLL_CHECK && Math.abs(roll) > 90) continue;

            count[c]++;
            sumTx[c] += fid.getTargetXDegrees();
            sumTy[c] += fid.getTargetYDegrees();
            sumOffset[c] += aimOffsetFor(id);
        }

        int best = -1;
        for (int c = 0; c < groups; c++) {
            if (count[c] == 0) continue;
            if (best < 0 || sumTy[c] / count[c] > sumTy[best] / count[best]) best = c;
        }
        if (best < 0) return;

        hasTarget = true;
        cell = (first - RobotConfig.RED_FIRST_TAG) / 4 + best;
        tagCount = count[best];
        txDeg = sumTx[best] / count[best];
        tyDeg = sumTy[best] / count[best];
        aimOffsetDeg = sumOffset[best] / count[best];
    }

    private static double aimOffsetFor(int id) {
        for (int side : RobotConfig.AIM_SIDE_TAGS) if (side == id) return RobotConfig.AIM_SIDE_OFFSET_DEG;
        return RobotConfig.AIM_OFFSET_DEG;
    }

    public double getAimOffsetDeg() {
        return aimOffsetDeg;
    }

    public boolean hasTarget() {
        return hasTarget;
    }

    public String cellName() {
        switch (cell) {
            case 0: return "RED scoring (30-33)";
            case 1: return "RED audience (34-37)";
            case 2: return "BLUE audience (38-41)";
            case 3: return "BLUE scoring (42-45)";
            default: return "none";
        }
    }

    public int getTagCount() {
        return tagCount;
    }

    public double getTxDeg() {
        return txDeg;
    }

    public double getTyDeg() {
        return tyDeg;
    }

    public String getRawStatus() {
        return rawStatus;
    }

    public String getDebug() {
        return debug;
    }

    public double getDistanceIn() {
        double angle = Math.toRadians(Range.clip(RobotConfig.CAMERA_PITCH_DEG + tyDeg, 1, 89));
        return (RobotConfig.TAG_HEIGHT_IN - RobotConfig.CAMERA_HEIGHT_IN) / Math.tan(angle);
    }

    public double pitchForKnownDistance(double knownDistanceIn) {
        double angle = Math.toDegrees(Math.atan2(
                RobotConfig.TAG_HEIGHT_IN - RobotConfig.CAMERA_HEIGHT_IN, knownDistanceIn));
        return angle - tyDeg;
    }

    private static double tagRollDeg(FiducialResult fid) {
        Pose3D pose = fid.getTargetPoseCameraSpace();
        if (pose == null) return 0;
        return pose.getOrientation().getRoll(AngleUnit.DEGREES);
    }
}
