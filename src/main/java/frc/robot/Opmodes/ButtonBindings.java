package frc.robot.Opmodes;

import org.wpilib.command3.Command;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.command3.button.RobotModeTriggers;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.smartdashboard.Field2d;

import frc.robot.Constants;
import frc.robot.Robot;
import org.wpilib.telemetry.Telemetry;





public final class ButtonBindings {
    private ButtonBindings() {}

    public static void mainTeleopButtons(CommandGamepad driver, Robot robot, Field2d targetField) {
        // Tracks the active index in Constants.AutoAlignConstants
        int[] targetIndex = { 0 };

        // Display the starting target (index 0) on the field immediately
        targetField.setRobotPose(new Pose2d(
            Constants.AutoAlignConstants.targetX[targetIndex[0]],
            Constants.AutoAlignConstants.targetY[targetIndex[0]],
            Rotation2d.fromDegrees(Constants.AutoAlignConstants.targetRotation[targetIndex[0]])
        ));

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
                    System.out.println("robot");
                    targetIndex[0] = (targetIndex[0] + 1) % Constants.AutoAlignConstants.targetX.length;
                    
                    targetField.setRobotPose(new Pose2d(
                        Constants.AutoAlignConstants.targetX[targetIndex[0]],
                        Constants.AutoAlignConstants.targetY[targetIndex[0]],
                        Rotation2d.fromDegrees(Constants.AutoAlignConstants.targetRotation[targetIndex[0]])
                    ));
                    Telemetry.log("Target Field",targetField);
                }).named("Cycle Target Pose")
            );

        // Button 2: while held, auto-align to the currently selected target on targetField
        driver.button(Constants.OperatorConstants.AutoAlign2)
            .whileTrue(
                robot.drivetrain.runRepeatedly(() -> {
                    int idx = targetIndex[0];
                    double targetX = Constants.AutoAlignConstants.targetX[idx];
                    double targetY = Constants.AutoAlignConstants.targetY[idx];
                    double targetRot = Constants.AutoAlignConstants.targetRotation[idx];

                    targetField.setRobotPose(
                        new Pose2d(targetX, targetY, Rotation2d.fromDegrees(targetRot))
                    );

                    robot.align.goTo(robot.drivetrain, robot.drive, targetX, targetY, targetRot);
                }).named("Auto Align")
            );

        driver.button(Constants.OperatorConstants.runMotor)
            .onTrue(robot.m_motorSystem.setSpeedCommand(1));
        driver.button(Constants.OperatorConstants.stopMotor)
            .onTrue(robot.m_motorSystem.setSpeedCommand(0));
    }
}