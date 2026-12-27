package frc.robot.Opmodes.Teleop;

import org.wpilib.command3.Scheduler;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.command3.button.CommandJoystick;
import org.wpilib.driverstation.Alliance;
import org.wpilib.driverstation.MatchState;
import org.wpilib.math.linalg.VecBuilder;
import org.wpilib.opmode.PeriodicOpMode;
import org.wpilib.opmode.Teleop;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.telemetry.Telemetry;

import frc.robot.Constants;
import frc.robot.Robot;
import frc.robot.Opmodes.ButtonBindings;
import frc.robot.util.LimelightObject;
import frc.robot.util.ToBlue;

@Teleop(name = "Teleop Controller")
public class TeleopDriveFlightstick extends PeriodicOpMode {
    private final Robot robot;
    private final LimelightObject FL = new LimelightObject(Constants.LimelightConstants.llName);
    private final LimelightObject FR = new LimelightObject(Constants.LimelightConstants.llName2);
    private final LimelightObject BL = new LimelightObject(Constants.LimelightConstants.llName3);
    private final LimelightObject BR = new LimelightObject(Constants.LimelightConstants.llName4);

    private boolean alliance = true;
    private boolean disabledIMUModeSet = false;
    private final Field2d m_fieldTarget = new Field2d();
    private final Field2d m_fieldTrue = new Field2d();
    private final ToBlue m_toBlue = new ToBlue();

    private final CommandGamepad m_driverController =
            new CommandGamepad(Constants.OperatorConstants.kDriverControllerPort);
    private final CommandJoystick m_driverStick =
        new CommandJoystick(Constants.OperatorConstants.kDriverControllerPort);

    public TeleopDriveFlightstick(Robot robot) {
        this.robot = robot;
        
        ButtonBindings.TeleopFlightstickButtons(m_driverController, robot, m_fieldTarget,m_driverStick);
    }

    @Override
    public void disabledPeriodic() {
        if (!disabledIMUModeSet) {
            FL.setIMU(1);
            FR.setIMU(1);
            BL.setIMU(1);
            BR.setIMU(1);
            disabledIMUModeSet = true;
        }
    }

    @Override
    public void start() {
        disabledIMUModeSet = false;
        FL.setIMU(4);
        FR.setIMU(4);
        BL.setIMU(4);
        BR.setIMU(4);
    }

    @Override
    public void periodic() {
        var allianceOpt = MatchState.getAlliance();
        alliance = !(allianceOpt.isPresent() && allianceOpt.get() == Alliance.RED);
        
        double[] gyro = robot.drivetrain.GyroGet();

        FL.update(gyro);
        FR.update(gyro);
        BL.update(gyro);
        BR.update(gyro);

        if (FL.isNotNull(alliance, gyro) && FL.pose(alliance) != null) {
            robot.drivetrain.addVisionMeasurement(FL.pose(alliance), FL.getTimeStamps(alliance), VecBuilder.fill(0.7, 0.7, 9999999));
        }
        if (FR.isNotNull(alliance, gyro) && FR.pose(alliance) != null) {
            robot.drivetrain.addVisionMeasurement(FR.pose(alliance), FR.getTimeStamps(alliance), VecBuilder.fill(0.7, 0.7, 9999999));
        }
        if (BR.isNotNull(alliance, gyro) && BR.pose(alliance) != null) {
            robot.drivetrain.addVisionMeasurement(BR.pose(alliance), BR.getTimeStamps(alliance), VecBuilder.fill(0.7, 0.7, 9999999));
        }
        if (BL.isNotNull(alliance, gyro) && BL.pose(alliance) != null) {
            robot.drivetrain.addVisionMeasurement(BL.pose(alliance), BL.getTimeStamps(alliance), VecBuilder.fill(0.7, 0.7, 9999999));
        }
        m_fieldTrue.setRobotPose(robot.drivetrain.getPose());
        if(!(alliance)){
            m_fieldTrue.setRobotPose(m_toBlue.convert(robot.drivetrain.getPose()));
        }
        
        Telemetry.log("Field True", m_fieldTrue);
        // Temporarily in TeleopDrive.java to verify the pose snaps to (5.0, 5.0):
if (FL.isNotNull(alliance, gyro) && FL.pose(alliance) != null) {
    robot.drivetrain.addVisionMeasurement(
        FL.pose(alliance),
        com.ctre.phoenix6.Utils.getCurrentTimeSeconds(),
        VecBuilder.fill(0.1, 0.1, 9999999)
    );
}
        System.out.println(
    "llTs=" + FL.getTimeStamps(alliance) +
    " dtTs=" + robot.drivetrain.getState().Timestamp +
    " pose=" + robot.drivetrain.getPose()
);
        Scheduler.getDefault().run();
    }

    @Override
    public void end() {
        Scheduler.getDefault().cancelAll();
    }
}