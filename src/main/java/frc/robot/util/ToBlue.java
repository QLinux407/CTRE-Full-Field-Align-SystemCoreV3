package frc.robot.util;

import org.wpilib.math.geometry.Pose2d;
import frc.robot.Constants;

public class ToBlue {
    public ToBlue() {
    }
    public Pose2d convert(Pose2d pose) {
        double x = pose.getX();//retrieves x
        double y = pose.getY();//retrieves y
        double rotation = pose.getRotation().getDegrees();//retrieves rotation

        
        double blueX = Constants.LimelightConstants.fieldX - x; //switches x cordinates around
        double blueY = Constants.LimelightConstants.fieldY - y;  //switches y cordinates around
        double blueRotation = (rotation + 180) % 360; // Rotate by 180 degrees

        return new Pose2d(blueX, blueY, pose.getRotation().fromDegrees(blueRotation));//returns the updated postion
    }
}
