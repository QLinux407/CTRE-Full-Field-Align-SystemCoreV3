package frc.robot;



public final class Constants {

  //generic constants relating to the robot
  public static class OperatorConstants {
    public static final int kDriverControllerPort = 0;
    public static final int AutoAlign = 3;
    public static final int AutoAlign2 = 2;
    public static final int alignCommand = 1;
    public static final int runMotor = 5;
    public static final int stopMotor = 6;
  }
  public static class LimelightConstants {
    public static final String llName = "limelight-orange";
    public static final String llName2 = "limelight-yellow";
    public static final String llName3 = "limelight-green";
    public static final String llName4 = "limelight-blue"; 
    public static final double fieldX = 16.54;
    public static final double fieldY = 8.02;
  }
  public static class AutoAlignConstants {
    //x PID Constants
    public static final double kPX = 6;
    public static final double kIX = 0.0;
    public static final double kDX = 0.0;
    //y PID Constants
    public static final double kPY = 6;
    public static final double kIY = 0.0;
    public static final double kDY = 0.0;
    //rotation PID Constants
    public static final double kPRotation = 0.1;
    public static final double kIRotation = 0.0;
    public static final double kDRotation = 0.0;

    public static final double MaxSpeed =6;
    

    public static final double MaxAngularSpeed = Math.PI*1.5;
    public static final double[] targetX = {0.0, 3.54, 0.0};
    public static final double[] targetY = {0.0, 3.88, 0.0};
    public static final double[] targetRotation = {90, 0.0, 0.0};
  }
  public static class CID {
    public static final int motor=14;
  }
  public static class AlignLocationConstants {
    public static final double PosOneX = 0;
    public static final double PosOneY = 0;
    public static final double PosOneRot = 0;
  
    
  }
  
}