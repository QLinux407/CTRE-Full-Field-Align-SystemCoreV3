// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.HootAutoReplay;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.framework.OpModeRobot;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;

import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.AutoAlign;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.MotorSystem;
import frc.robot.util.LimelightHelpers;
import frc.robot.util.ToBlue;

public class Robot extends OpModeRobot {
    // Shared drivetrain, requests, and helpers accessible by all OpModes
    public final double maxSpeed = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
    public final double maxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond);

    public final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(maxSpeed * 0.1).withRotationalDeadband(maxAngularRate * 0.1)
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);

    public final SwerveRequest.Idle idle = new SwerveRequest.Idle();

    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();
    public final AutoAlign align = new AutoAlign();
    private final frc.robot.Telemetry logger = new frc.robot.Telemetry(maxSpeed);

    private final Field2d m_fieldAllianceSide = new Field2d();
    private final Field2d m_fieldTrue = new Field2d();
    private final ToBlue m_toBlue = new ToBlue();
    private final TunableDouble X = Tunables.addDouble("X Pose", 0);
    private final TunableDouble Y = Tunables.addDouble("Y Pose", 0);
    private final TunableDouble rotation = Tunables.addDouble("Rotation Pose", 0);
    private final TunableBoolean Aligning = Tunables.addBoolean("Aligning", false);
    public final MotorSystem m_motorSystem = new MotorSystem();
    

    /* log and replay timestamp and joystick data */
    private final HootAutoReplay m_timeAndJoystickReplay = new HootAutoReplay()
            .withTimestampReplay()
            .withJoystickReplay();

    public Robot() {
        drivetrain.registerTelemetry(logger::telemeterize);
        Telemetry.log("Align Selection", m_fieldAllianceSide);
        Telemetry.log("Field True", m_fieldTrue);
        Telemetry.log("Selection", 0);
    }

    /** Call this from every OpMode's periodic() and disabledPeriodic() */
    public void updateVisionAndTelemetry() {
        var alliance = MatchState.getAlliance();
        double[] gyro = drivetrain.GyroGet();

        // Passes Gyro Data for AprilTag usage
        LimelightHelpers.SetRobotOrientation(Constants.LimelightConstants.llName, gyro[0], gyro[1], 0, 0, 0, 0);
        LimelightHelpers.SetRobotOrientation(Constants.LimelightConstants.llName2, gyro[0], gyro[1], 0, 0, 0, 0);
        LimelightHelpers.SetRobotOrientation(Constants.LimelightConstants.llName3, gyro[0], gyro[1], 0, 0, 0, 0);
        LimelightHelpers.SetRobotOrientation(Constants.LimelightConstants.llName4, gyro[0], gyro[1], 0, 0, 0, 0);

        // Gets field-centric position from the blue and red origins
        LimelightHelpers.PoseEstimate blueLL1 = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(Constants.LimelightConstants.llName);
        LimelightHelpers.PoseEstimate redLL1  = LimelightHelpers.getBotPoseEstimate_wpiRed_MegaTag2(Constants.LimelightConstants.llName);
        LimelightHelpers.PoseEstimate blueLL2 = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(Constants.LimelightConstants.llName2);
        LimelightHelpers.PoseEstimate redLL2  = LimelightHelpers.getBotPoseEstimate_wpiRed_MegaTag2(Constants.LimelightConstants.llName2);
        LimelightHelpers.PoseEstimate blueLL3 = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(Constants.LimelightConstants.llName3);
        LimelightHelpers.PoseEstimate redLL3  = LimelightHelpers.getBotPoseEstimate_wpiRed_MegaTag2(Constants.LimelightConstants.llName3);
        LimelightHelpers.PoseEstimate blueLL4 = LimelightHelpers.getBotPoseEstimate_wpiBlue_MegaTag2(Constants.LimelightConstants.llName4);
        LimelightHelpers.PoseEstimate redLL4  = LimelightHelpers.getBotPoseEstimate_wpiRed_MegaTag2(Constants.LimelightConstants.llName4);

        if (blueLL1 == null || blueLL1.tagCount == 0) {
            blueLL1 = null; 
            redLL1 = null;
        }
        if (blueLL2 == null || blueLL2.tagCount == 0) {
            blueLL2 = null;
            redLL2 = null;
        }
        if (blueLL3 == null || blueLL3.tagCount == 0) {
            blueLL3 = null;
            redLL3 = null;
        }
        if (blueLL4 == null || blueLL4.tagCount == 0) {
            blueLL4 = null;
            redLL4 = null; 
        }

        boolean isSpinningTooFast = Math.abs(gyro[1]) > 720.0;

        if (alliance.isPresent()&&!isSpinningTooFast) {
            if (alliance.get() == Alliance.RED) {
                if (redLL1 != null){
                    drivetrain.addVisionMeasurement(redLL1.pose, redLL1.timestampSeconds, VecBuilder.fill(0.7, 0.7, 9999999));
                } 
                if (redLL2 != null){
                    drivetrain.addVisionMeasurement(redLL2.pose, redLL2.timestampSeconds, VecBuilder.fill(0.7, 0.7, 9999999));
                } 
                if (redLL3 != null){
                    drivetrain.addVisionMeasurement(redLL3.pose, redLL3.timestampSeconds, VecBuilder.fill(0.7, 0.7, 9999999));
                } 
                if (redLL4 != null){
                    drivetrain.addVisionMeasurement(redLL4.pose, redLL4.timestampSeconds, VecBuilder.fill(0.7, 0.7, 9999999));
                } 
            }
            if (alliance.get() == Alliance.BLUE) {
                if (blueLL1 != null){
                    drivetrain.addVisionMeasurement(blueLL1.pose, blueLL1.timestampSeconds, VecBuilder.fill(0.7, 0.7, 9999999));
                } 
                if (blueLL2 != null){
                    drivetrain.addVisionMeasurement(blueLL2.pose, blueLL2.timestampSeconds, VecBuilder.fill(0.7, 0.7, 9999999));
                } 
                if (blueLL3 != null){
                    drivetrain.addVisionMeasurement(blueLL3.pose, blueLL3.timestampSeconds, VecBuilder.fill(0.7, 0.7, 9999999));
                } 
                if (blueLL4 != null){
                    drivetrain.addVisionMeasurement(blueLL4.pose, blueLL4.timestampSeconds, VecBuilder.fill(0.7, 0.7, 9999999));
                }
            }
        }

        var currentPose = drivetrain.getState().Pose;
        m_fieldAllianceSide.setRobotPose(currentPose);
        if (alliance.isPresent() && alliance.get() == Alliance.RED) {
            m_fieldTrue.setRobotPose(m_toBlue.convert(currentPose));
        } else {
            m_fieldTrue.setRobotPose(currentPose);
        }
        
        Telemetry.log("Field Alliance", m_fieldAllianceSide);
        Telemetry.log("Field True", m_fieldTrue);
        

        m_timeAndJoystickReplay.update();
        Scheduler.getDefault().run();
    }

    public void setLimelightDisabledMode() {
        LimelightHelpers.SetIMUMode(Constants.LimelightConstants.llName, 1);
        LimelightHelpers.SetIMUMode(Constants.LimelightConstants.llName2, 1);
        LimelightHelpers.SetIMUMode(Constants.LimelightConstants.llName3, 1);
        LimelightHelpers.SetIMUMode(Constants.LimelightConstants.llName4, 1);
    }

    public void setLimelightEnabledMode() {
        LimelightHelpers.SetIMUMode(Constants.LimelightConstants.llName, 4);
        LimelightHelpers.SetIMUMode(Constants.LimelightConstants.llName2, 4);
        LimelightHelpers.SetIMUMode(Constants.LimelightConstants.llName3, 4);
        LimelightHelpers.SetIMUMode(Constants.LimelightConstants.llName4, 4);
    }
}