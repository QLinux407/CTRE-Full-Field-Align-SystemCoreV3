package frc.robot.Opmodes.Teleop;

import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.command3.button.RobotModeTriggers;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;
import org.wpilib.opmode.Autonomous;
import frc.robot.Constants;
import frc.robot.Robot;

@Teleop(name = "Main Teleop")
public class TeleopDrive extends PeriodicOpMode {
    private final Robot robot;
    private final CommandGamepad m_driverController =
            new CommandGamepad(Constants.OperatorConstants.kDriverControllerPort);

    public TeleopDrive(Robot robot) {
        this.robot = robot;

        // Default teleop drive
        robot.drivetrain.setDefaultCommand(
            robot.drivetrain.applyRequest("Teleop Drive", () ->
                robot.drive
                    .withVelocityX(-m_driverController.getLeftY() * robot.maxSpeed)
                    .withVelocityY(-m_driverController.getLeftX() * robot.maxSpeed)
                    .withRotationalRate(-m_driverController.getRightX() * robot.maxAngularRate)
            )
        );

        // Hold idle while disabled
        RobotModeTriggers.disabled().whileTrue(
            robot.drivetrain.applyRequest("Disabled Idle", () -> robot.idle)
        );

        // Auto-align bindings
        m_driverController.button(Constants.OperatorConstants.AutoAlign)
            .whileTrue(
                robot.drivetrain.runRepeatedly(() -> robot.align.Align(robot.drivetrain, robot.drive, 0))
                    .named("Auto Align")
            );
        m_driverController.button(Constants.OperatorConstants.AutoAlign2)
            .whileTrue(
                robot.drivetrain.runRepeatedly(() -> robot.align.Align(robot.drivetrain, robot.drive, 1))
                    .named("Auto Align")
            );
        m_driverController.button(Constants.OperatorConstants.alignCommand)
            .onTrue(robot.align.alignCommand(robot.drivetrain, robot.drive));
    }

    @Override
    public void disabledPeriodic() {
        robot.setLimelightDisabledMode();
        robot.updateVisionAndTelemetry();
    }

    @Override
    public void start() {
        robot.setLimelightEnabledMode();
    }

    @Override
    public void periodic() {
        robot.updateVisionAndTelemetry();
    }

    @Override
    public void end() {
        Scheduler.getDefault().cancelAll();
        robot.setLimelightDisabledMode();
    }
}