package frc.robot;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import org.wpilib.command3.Command;
import org.wpilib.command3.button.CommandGamepad;
import org.wpilib.command3.button.RobotModeTriggers;

import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.AutoAlign;
import frc.robot.subsystems.CommandSwerveDrivetrain;

public class RobotContainer {
    private double MaxSpeed = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
    private double MaxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond);

    private final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(MaxSpeed * 0.1).withRotationalDeadband(MaxAngularRate * 0.1)
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);

    private final SwerveRequest.Idle idle = new SwerveRequest.Idle();

    private final Telemetry logger = new Telemetry(MaxSpeed);
    private final CommandGamepad m_driverController =
            new CommandGamepad(Constants.OperatorConstants.kDriverControllerPort);
    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();
    private final AutoAlign align = new AutoAlign();

    public RobotContainer() {
        configureBindings();
    }

    private void configureBindings() {
        // Default teleop drive
        drivetrain.setDefaultCommand(
            drivetrain.applyRequest("Teleop Drive", () ->
                drive.withVelocityX(-m_driverController.getLeftY() * MaxSpeed)
                    .withVelocityY(-m_driverController.getLeftX() * MaxSpeed)
                    .withRotationalRate(-m_driverController.getRightX() * MaxAngularRate)
            )
        );

        // Hold idle while disabled
        RobotModeTriggers.disabled().whileTrue(
            drivetrain.applyRequest("Disabled Idle", () -> idle)
        );

        // Auto-align while held 
        m_driverController.button(Constants.OperatorConstants.AutoAlign)
            .whileTrue(
                drivetrain.runRepeatedly(() -> align.Align(drivetrain, drive,0)).named("Auto Align")
            );
        m_driverController.button(Constants.OperatorConstants.AutoAlign2)
            .whileTrue(
                drivetrain.runRepeatedly(() -> align.Align(drivetrain, drive,1)).named("Auto Align")
            );
        m_driverController.button(Constants.OperatorConstants.alignCommand)
            .onTrue(align.alignCommand(drivetrain, drive));



        drivetrain.registerTelemetry(logger::telemeterize);
    }

    public Command getAutonomousCommand() {
        return Command.noRequirements(_ -> {}).named("No Auto");
    }
}
