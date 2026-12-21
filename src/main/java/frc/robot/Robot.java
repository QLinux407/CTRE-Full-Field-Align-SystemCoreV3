// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import com.ctre.phoenix6.HootAutoReplay;

import org.wpilib.command3.Command;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.framework.TimedRobot;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;

import frc.robot.util.LimelightHelpers;
import frc.robot.util.ToBlue;

public class Robot extends TimedRobot {
    private Command m_autonomousCommand;

    private final RobotContainer m_robotContainer;
    private final Field2d m_fieldAllianceSide = new Field2d();
    private final Field2d m_fieldTrue = new Field2d();
    private final ToBlue m_toBlue = new ToBlue();
    private final TunableDouble X = Tunables.addDouble("X Pose", 0);
    private final TunableDouble Y = Tunables.addDouble("Y Pose", 0);
    private final TunableDouble rotation = Tunables.addDouble("Rotation Pose", 0);

    /* log and replay timestamp and joystick data */
    private final HootAutoReplay m_timeAndJoystickReplay = new HootAutoReplay()
        .withTimestampReplay()
        .withJoystickReplay();

    public Robot() {
        m_robotContainer = new RobotContainer();
        Telemetry.log("Field Alliance", m_fieldAllianceSide);
        Telemetry.log("Field True", m_fieldTrue);
        Telemetry.log("Selection", 0);
    }

    @Override
    public void robotPeriodic() {
        var alliance = MatchState.getAlliance();
        double[] gyro = m_robotContainer.drivetrain.GyroGet();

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

        if (alliance.isPresent()) {
            if (alliance.get() == Alliance.RED) {
                if (redLL1 != null) {
                    m_robotContainer.drivetrain.addVisionMeasurement(redLL1.pose, redLL1.timestampSeconds, VecBuilder.fill(0.7, 0.7, 9999999));
                }
                if (redLL2 != null) {
                    m_robotContainer.drivetrain.addVisionMeasurement(redLL2.pose, redLL2.timestampSeconds, VecBuilder.fill(0.7, 0.7, 9999999));
                }
                if (redLL3 != null) {
                    m_robotContainer.drivetrain.addVisionMeasurement(redLL3.pose, redLL3.timestampSeconds, VecBuilder.fill(0.7, 0.7, 9999999));
                }
                if (redLL4 != null) {
                    m_robotContainer.drivetrain.addVisionMeasurement(redLL4.pose, redLL4.timestampSeconds, VecBuilder.fill(0.7, 0.7, 9999999));
                }
            }
            if (alliance.get() == Alliance.BLUE) {
                if (blueLL1 != null) {
                    m_robotContainer.drivetrain.addVisionMeasurement(blueLL1.pose, blueLL1.timestampSeconds, VecBuilder.fill(0.7, 0.7, 9999999));
                }
                if (blueLL2 != null) {
                    m_robotContainer.drivetrain.addVisionMeasurement(blueLL2.pose, blueLL2.timestampSeconds, VecBuilder.fill(0.7, 0.7, 9999999));
                }
                if (blueLL3 != null) {
                    m_robotContainer.drivetrain.addVisionMeasurement(blueLL3.pose, blueLL3.timestampSeconds, VecBuilder.fill(0.7, 0.7, 9999999));
                }
                if (blueLL4 != null) {
                    m_robotContainer.drivetrain.addVisionMeasurement(blueLL4.pose, blueLL4.timestampSeconds, VecBuilder.fill(0.7, 0.7, 9999999));
                }
            }
        }

        var currentPose = m_robotContainer.drivetrain.getState().Pose;
        m_fieldAllianceSide.setRobotPose(currentPose);
        if (alliance.isPresent() && alliance.get() == Alliance.RED) {
            m_fieldTrue.setRobotPose(m_toBlue.convert(currentPose));
        } else {
            m_fieldTrue.setRobotPose(currentPose);
        }
        Telemetry.log("Field Alliance", m_fieldAllianceSide);
        Telemetry.log("Field True", m_fieldTrue);
        X.set(currentPose.getX());
        Y.set(currentPose.getY());
        rotation.set(currentPose.getRotation().getDegrees());
        

        m_timeAndJoystickReplay.update();
        Scheduler.getDefault().run();
    }

    @Override
    public void disabledInit() {
        LimelightHelpers.SetIMUMode(Constants.LimelightConstants.llName, 1);
        LimelightHelpers.SetIMUMode(Constants.LimelightConstants.llName2, 1);
    }

    @Override
    public void disabledPeriodic() {}

    @Override
    public void disabledExit() {
        LimelightHelpers.SetIMUMode(Constants.LimelightConstants.llName, 4);
        LimelightHelpers.SetIMUMode(Constants.LimelightConstants.llName2, 4);
        LimelightHelpers.SetIMUMode(Constants.LimelightConstants.llName3, 4);
        LimelightHelpers.SetIMUMode(Constants.LimelightConstants.llName4, 4);
    }

    @Override
    public void autonomousInit() {
        m_autonomousCommand = m_robotContainer.getAutonomousCommand();

        if (m_autonomousCommand != null) {
            Scheduler.getDefault().schedule(m_autonomousCommand);
        }
    }

    @Override
    public void autonomousPeriodic() {

    }

    @Override
    public void autonomousExit() {}

    @Override
    public void teleopInit() {
        
    }

    @Override
    public void teleopPeriodic() {}

    @Override
    public void teleopExit() {}

    @Override
    public void utilityInit() {
        Scheduler.getDefault().cancelAll();
    }

    @Override
    public void utilityPeriodic() {}

    @Override
    public void utilityExit() {}

    @Override
    public void simulationPeriodic() {}
}
