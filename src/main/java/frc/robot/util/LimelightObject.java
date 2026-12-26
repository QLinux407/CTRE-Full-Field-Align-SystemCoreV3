package frc.robot.util;

import org.wpilib.math.geometry.Pose2d;

import frc.robot.Constants;

public class LimelightObject {
    String limelightName="limelight";//name of the Limelight in the object
    double trust = 0.1;//how much the trust should be for odometry update
    LimelightHelpers.PoseEstimate limelightInfoBlue = null;
    LimelightHelpers.PoseEstimate limelightInfoRed = null;
    
    
    
    public LimelightObject(String llname){
        limelightName=llname;
        
    }
    public void update(double[] gyro){

        LimelightHelpers.SetRobotOrientation(limelightName, gyro[0], gyro[1], gyro[2], gyro[3], gyro[4], gyro[5]);

        limelightInfoBlue = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(limelightName);
        limelightInfoRed = LimelightHelpers.getBotPoseEstimate_wpiRed_MegaTag2(limelightName);
    }
    public double distance(boolean alliance){
        if(alliance){
            return limelightInfoBlue.avgTagDist;
        }
        if(!alliance){
            return limelightInfoRed.avgTagDist;
        }else{
            return 0;
        }
    }
    public Pose2d redPose(){
        return limelightInfoRed.pose;
    }
    public Pose2d bluePose(){
        return limelightInfoBlue.pose;
    }
    public double trust(){
        return trust;
    }
    public boolean isNotNull(boolean alliance,double[] gyro){
        if(alliance&&(limelightInfoBlue==null||limelightInfoBlue.tagCount==0||Math.abs(gyro[1]) > 720.0)){
            return false;
        }
        if(!alliance&&(limelightInfoRed==null||limelightInfoRed.tagCount==0)){
            return false;
        }else{
            return true;
        }
    }
    public void setIMU(int number){
        LimelightHelpers.SetIMUMode(limelightName, number);
    }
    public double getTimeStamps(){
        return limelightInfoBlue.timestampSeconds;
    }
}
