package frc.robot.Opmodes.Autos;

import org.wpilib.command3.Scheduler;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.PeriodicOpMode;

import frc.robot.Robot;

@Autonomous(name = "No Auto")
public class NoAuto extends PeriodicOpMode {
    private final Robot robot;

    public NoAuto(Robot robot) {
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