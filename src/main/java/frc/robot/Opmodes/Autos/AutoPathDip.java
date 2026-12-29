package frc.robot.Opmodes.Autos;

import org.wpilib.command3.Coroutine;
import org.wpilib.command3.Scheduler;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.opmode.Autonomous;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;

import frc.robot.Constants;
import frc.robot.Robot;
import frc.robot.util.ToBlue;

import org.wpilib.telemetry.Telemetry;

@Autonomous(name = "Dip Path")
public class AutoPathDip extends PeriodicOpMode {
    private final Robot robot;
    private final Field2d m_fieldTrue = new Field2d();
    private final TunableBoolean align = Tunables.addBoolean("test", false);
    boolean alliance = true;
    private final ToBlue m_toBlue = new ToBlue();
    

    public AutoPathDip(Robot robot) {
        this.robot = robot;
        
    }

    @Override
    public void disabledPeriodic() {
        
    }

    @Override
    public void start() {
        
        
        
        Scheduler.getDefault().schedule(
            AutoCommands.AutoCommand(robot.drivetrain, robot.drive,robot,align)
        );
    }

    @Override
    public void periodic() {
        var allianceOpt = MatchState.getAlliance();
        alliance = !(allianceOpt.isPresent() && allianceOpt.get() == Alliance.RED);
        
        m_fieldTrue.setRobotPose(robot.drivetrain.getPose());
        if(!(alliance)){
            m_fieldTrue.setRobotPose(m_toBlue.convert(robot.drivetrain.getPose()));
        }
        Telemetry.log("Field True", m_fieldTrue);
        Telemetry.log("X Pose", robot.drivetrain.getPose().getX());
        Telemetry.log("Y Pose", robot.drivetrain.getPose().getY());
        Telemetry.log("Rotation Pose", robot.drivetrain.getPose().getRotation());
        Scheduler.getDefault().run();
    }

    @Override
    public void end() {
        Scheduler.getDefault().cancelAll();
        
    }
}