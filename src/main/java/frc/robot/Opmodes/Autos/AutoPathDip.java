package frc.robot.Opmodes.Autos;

import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;

import frc.robot.Robot;
import frc.robot.Telemetry;

@Autonomous(name = "Dip Path")
public class AutoPathDip extends PeriodicOpMode {
    private final Robot robot;
    private final TunableBoolean align = Tunables.addBoolean("test", false);
    

    public AutoPathDip(Robot robot) {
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
        Scheduler.getDefault().schedule(
            AutoCommands.alignCommand(robot.drivetrain, robot.drive,robot,align)
        );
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