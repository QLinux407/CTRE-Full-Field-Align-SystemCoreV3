package frc.robot.util;

import org.wpilib.math.geometry.Pose2d;

public class LimelightObject {
    private final String limelightName;
    private double trust = 0.1;
    private LimelightHelpers.PoseEstimate limelightInfoBlue = null;
    private LimelightHelpers.PoseEstimate limelightInfoRed = null;

    public LimelightObject(String llname) {
        this.limelightName = llname;
    }

    public void update(double[] gyro) {
        LimelightHelpers.SetRobotOrientation(limelightName, gyro[0], gyro[1], gyro[2], gyro[3], gyro[4], gyro[5]);

        limelightInfoBlue = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(limelightName);
        limelightInfoRed = LimelightHelpers.getBotPoseEstimate_wpiRed_MegaTag2(limelightName);
    }

    public double distance(boolean alliance) {
        if (alliance) {
            return limelightInfoBlue.avgTagDist;
        } else {
            return limelightInfoRed.avgTagDist;
        }
    }

    public Pose2d pose(boolean alliance) {
        if (alliance) {
            return limelightInfoBlue.pose;
        } else {
            return limelightInfoRed.pose;
        }
    }

    public double trust() {
        return trust;
    }

    public boolean isNotNull(boolean alliance, double[] gyro) {
        if (Math.abs(gyro[1]) > 720.0) {
            return false;
        }
        LimelightHelpers.PoseEstimate est = alliance ? limelightInfoBlue : limelightInfoRed;
        return est != null && est.tagCount > 0;
    }

    public void setIMU(int number) {
        LimelightHelpers.SetIMUMode(limelightName, number);
    }

    public double getTimeStamps() {
        return limelightInfoBlue.timestampSeconds;
    }

    public double getTimeStamps(boolean alliance) {
        return alliance ? limelightInfoBlue.timestampSeconds : limelightInfoRed.timestampSeconds;
    }
}