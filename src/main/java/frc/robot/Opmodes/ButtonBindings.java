package frc.robot.Opmodes;

import org.wpilib.command3.Command;
import org.wpilib.command3.Trigger;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.command3.button.RobotModeTriggers;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.smartdashboard.Field2d;


import frc.robot.Constants;
import frc.robot.Robot;
import org.wpilib.telemetry.Telemetry;
import frc.robot.util.ToBlue;
import org.wpilib.command3.button.CommandJoystick;

public final class ButtonBindings {
    private static final ToBlue m_toBlue = new ToBlue();
    static boolean alliance=true;

    
    

    private ButtonBindings() {}

    private static void updateTargetField(Field2d targetField, int index) {
        var allianceOpt = MatchState.getAlliance();
        Pose2d target = new Pose2d(Constants.AutoAlignConstants.targetX[index],Constants.AutoAlignConstants.targetY[index],Rotation2d.fromDegrees(Constants.AutoAlignConstants.targetRotation[index]));
        targetField.setRobotPose(target);
        alliance = !(allianceOpt.isPresent() && allianceOpt.get() == Alliance.RED);
        if(!alliance){
            targetField.setRobotPose(m_toBlue.convert(target));
        }
        Telemetry.log("Target Field",targetField);
    }

    public static void TeleopFlightstickButtons(Robot robot, Field2d targetField, CommandJoystick driver) {
        // Tracks the active index in Constants.AutoAlignConstants
        int[] targetIndex = { 0 };

        // Display the starting target (index 0) on the field immediately
        updateTargetField(targetField, targetIndex[0]);

        // Default teleop drive
        robot.drivetrain.setDefaultCommand(
            robot.drivetrain.applyRequest("Teleop Drive", () ->
                
                robot.drive
                    .withVelocityX(-driver.getY() * robot.maxSpeed * Math.clamp(((driver.getThrottle()+1)/2),0,0.9))
                    .withVelocityY(-driver.getX() * robot.maxSpeed * Math.clamp(((driver.getThrottle()+1)/2),0,0.9))
                    .withRotationalRate(-driver.getTwist() * robot.maxAngularRate * Math.clamp(((driver.getThrottle()+1)/2),0,0.9))
            )
        );
        

        // Hold idle while disabled
        RobotModeTriggers.disabled().whileTrue(
            robot.drivetrain.applyRequest("Disabled Idle", () -> robot.idle)
        );

        // Button 1: cycle index by 1 and update the target pose on the field
        new Trigger(() -> driver.getJoystick().getRawButton(Constants.OperatorConstants.alignCommand))
            .onTrue(
                Command.noRequirements(coroutine -> {
                    targetIndex[0] = (targetIndex[0] + 1) % Constants.AutoAlignConstants.targetX.length;
                    updateTargetField(targetField, targetIndex[0]);
            }).named("Cycle Target Pose")
        );
        // Button 2: while held, auto-align to the currently selected target on targetField
        new Trigger(() -> driver.getJoystick().getRawButton(Constants.OperatorConstants.AutoAlign2))
            .whileTrue(
                robot.drivetrain.runRepeatedly(() -> {
                    int index = targetIndex[0];
                    double targetX = Constants.AutoAlignConstants.targetX[index];
                    double targetY = Constants.AutoAlignConstants.targetY[index];
                    double targetRot = Constants.AutoAlignConstants.targetRotation[index];

                    updateTargetField(targetField, index);

                    robot.align.goTo(robot.drivetrain, robot.drive, targetX, targetY, targetRot);
            }).named("Auto Align")
        );
        new Trigger(() -> driver.getJoystick().getRawButton(Constants.OperatorConstants.runMotor))
            .onTrue(robot.m_motorSystem.setSpeedCommand(1));
         new Trigger(() -> driver.getJoystick().getRawButton(Constants.OperatorConstants.stopMotor))
            .onTrue(robot.m_motorSystem.setSpeedCommand(0));
        
        
    }
    public static void TeleopControllerButtons(CommandGamepad driver, Robot robot, Field2d targetField, CommandJoystick m_driverStick) {
        // Tracks the active index in Constants.AutoAlignConstants
        int[] targetIndex = { 0 };

        // Display the starting target (index 0) on the field immediately
        updateTargetField(targetField, targetIndex[0]);

        // Default teleop drive
        robot.drivetrain.setDefaultCommand(
            robot.drivetrain.applyRequest("Teleop Drive", () ->
                robot.drive
                    .withVelocityX(-driver.getLeftY() * robot.maxSpeed)
                    .withVelocityY(-driver.getLeftX() * robot.maxSpeed)
                    .withRotationalRate(-driver.getRightX() * robot.maxAngularRate)
            )
        );
        

        // Hold idle while disabled
        RobotModeTriggers.disabled().whileTrue(
            robot.drivetrain.applyRequest("Disabled Idle", () -> robot.idle)
        );

        // Button 1: cycle index by 1 and update the target pose on the field
        driver.button(Constants.OperatorConstants.alignCommand)
            .onTrue(
                Command.noRequirements(coroutine -> {
                    
                    targetIndex[0] = (targetIndex[0] + 1) % Constants.AutoAlignConstants.targetX.length;
                    updateTargetField(targetField, targetIndex[0]);
                }).named("Cycle Target Pose")
            );

        // Button 2: while held, auto-align to the currently selected target on targetField
        driver.button(Constants.OperatorConstants.AutoAlign2)
            .whileTrue(
                robot.drivetrain.runRepeatedly(() -> {
                    int index = targetIndex[0];
                    double targetX = Constants.AutoAlignConstants.targetX[index];
                    double targetY = Constants.AutoAlignConstants.targetY[index];
                    double targetRot = Constants.AutoAlignConstants.targetRotation[index];

                    updateTargetField(targetField, index);

                    robot.align.goTo(robot.drivetrain, robot.drive, targetX, targetY, targetRot);
                }).named("Auto Align")
            );

        driver.button(Constants.OperatorConstants.runMotor)
            .onTrue(robot.m_motorSystem.setSpeedCommand(1));
        driver.button(Constants.OperatorConstants.stopMotor)
            .onTrue(robot.m_motorSystem.setSpeedCommand(0));
    }
}
