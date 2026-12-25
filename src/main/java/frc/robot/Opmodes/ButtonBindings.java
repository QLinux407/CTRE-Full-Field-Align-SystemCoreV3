package frc.robot.Opmodes;

import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.command3.button.RobotModeTriggers;

import frc.robot.Constants;
import frc.robot.Robot;


public final class ButtonBindings {
    private ButtonBindings() {}

    
    public static void mainTeleopButtons(CommandGamepad driver, Robot robot) {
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

        // Auto-align while held
        driver.button(Constants.OperatorConstants.AutoAlign)
            .whileTrue(
                robot.drivetrain.runRepeatedly(() -> robot.align.Align(robot.drivetrain, robot.drive, 0))
                    .named("Auto Align")
            );
        driver.button(Constants.OperatorConstants.AutoAlign2)
            .whileTrue(
                robot.drivetrain.runRepeatedly(() -> robot.align.Align(robot.drivetrain, robot.drive, 1))
                    .named("Auto Align")
            );
        // Auto-align command on press
        driver.button(Constants.OperatorConstants.alignCommand)
            .onTrue(robot.align.alignCommand(robot.drivetrain, robot.drive));
        driver.button(Constants.OperatorConstants.runMotor)
            .onTrue(robot.m_motorSystem.setSpeedCommand(1));
        driver.button(Constants.OperatorConstants.stopMotor)
            .onTrue(robot.m_motorSystem.setSpeedCommand(0));
        
    }

    
    
}