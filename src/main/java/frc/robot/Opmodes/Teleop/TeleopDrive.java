package frc.robot.Opmodes.Teleop;

import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.command3.button.RobotModeTriggers;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;
import org.wpilib.opmode.Autonomous;
import frc.robot.Constants;
import frc.robot.Robot;
import frc.robot.Opmodes.ButtonBindings;

@Teleop(name = "Main Teleop")
public class TeleopDrive extends PeriodicOpMode {
    private final Robot robot;
    private final CommandGamepad m_driverController =
            new CommandGamepad(Constants.OperatorConstants.kDriverControllerPort);

    public TeleopDrive(Robot robot) {
        ButtonBindings.configureMainTeleop(m_driverController, robot);
        this.robot = robot;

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