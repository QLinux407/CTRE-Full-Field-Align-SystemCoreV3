package frc.robot.Opmodes.Teleop;

import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandGamepad;

import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;

import frc.robot.Constants;
import frc.robot.Robot;
import frc.robot.Opmodes.ButtonBindings;
import frc.robot.util.LimelightObject;

@Teleop(name = "Main Teleop")
public class TeleopDrive extends PeriodicOpMode {
    private final Robot robot;
    LimelightObject FL = new LimelightObject(Constants.LimelightConstants.llName);
    LimelightObject FR = new LimelightObject(Constants.LimelightConstants.llName2);
    LimelightObject BL = new LimelightObject(Constants.LimelightConstants.llName3);
    LimelightObject BR = new LimelightObject(Constants.LimelightConstants.llName4);
    private final CommandGamepad m_driverController =
            new CommandGamepad(Constants.OperatorConstants.kDriverControllerPort);

    public TeleopDrive(Robot robot) {
        ButtonBindings.mainTeleopButtons(m_driverController, robot);
        this.robot = robot;
        
    }

    @Override
    public void disabledPeriodic() {
        FL.setIMU(1);
        FR.setIMU(1);
        BL.setIMU(1);
        BR.setIMU(1);
    }

    @Override
    public void start() {
       
    }

    @Override
    public void periodic() {
        FL.setIMU(4);
        FR.setIMU(4);
        BL.setIMU(4);
        BR.setIMU(4);
        FL.update(robot.drivetrain.GyroGet());
        FR.update(robot.drivetrain.GyroGet());
        BL.update(robot.drivetrain.GyroGet());
        BR.update(robot.drivetrain.GyroGet());
        
    }

    @Override
    public void end() {
        Scheduler.getDefault().cancelAll();
        
    }
}