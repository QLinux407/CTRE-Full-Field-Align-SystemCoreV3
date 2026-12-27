package frc.robot.subsystems;

import static org.wpilib.units.Units.*;

import java.util.Optional;
import java.util.function.Supplier;

import com.ctre.phoenix6.SignalLogger;
import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.swerve.SwerveDrivetrainConstants;
import com.ctre.phoenix6.swerve.SwerveModuleConstants;
import com.ctre.phoenix6.swerve.SwerveRequest;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.command3.Scheduler;
import org.wpilib.command3.sysid.SysIdRoutine;
import org.wpilib.math.geometry.Pose2d;
import org.wpilib.math.geometry.Rotation2d;
import org.wpilib.math.linalg.Matrix;
import org.wpilib.math.numbers.N1;
import org.wpilib.math.numbers.N3;
import org.wpilib.system.Notifier;
import org.wpilib.system.RobotController;

import frc.robot.generated.TunerConstants.TunerSwerveDrivetrain;

/**
 * Class that extends the Phoenix 6 SwerveDrivetrain class and implements
 * Mechanism so it can easily be used in Commands v3 projects.
 */
public class CommandSwerveDrivetrain extends TunerSwerveDrivetrain implements Mechanism {
    private static final double kSimLoopPeriod = 0.004; // 4 ms
    private Notifier m_simNotifier = null;
    private double m_lastSimTime;

    /* Swerve requests to apply during SysId characterization */
    private final SwerveRequest.SysIdSwerveTranslation m_translationCharacterization = new SwerveRequest.SysIdSwerveTranslation();
    private final SwerveRequest.SysIdSwerveSteerGains m_steerCharacterization = new SwerveRequest.SysIdSwerveSteerGains();
    private final SwerveRequest.SysIdSwerveRotation m_rotationCharacterization = new SwerveRequest.SysIdSwerveRotation();

    /* SysId routine for characterizing translation. */
        /* SysId routine for characterizing translation. */
    private final SysIdRoutine m_sysIdRoutineTranslation = new SysIdRoutine(
        new SysIdRoutine.Config(
            Volts.of(1).per(Second), // Default ramp rate (1 V/s)
            Volts.of(4),             // Reduce dynamic step voltage to 4 V to prevent brownout
            Seconds.of(10),          // Default timeout (10 s)
            state -> SignalLogger.writeString("SysIdTranslation_State", state.toString())
        ),
        new SysIdRoutine.SysIdMechanism(
            output -> setControl(m_translationCharacterization.withVoltage(output.in(Volts))),
            null,
            this
        )
    );

    /* SysId routine for characterizing steer. */
    private final SysIdRoutine m_sysIdRoutineSteer = new SysIdRoutine(
        new SysIdRoutine.Config(
            Volts.of(1).per(Second), // Default ramp rate (1 V/s)
            Volts.of(7),             // Use dynamic voltage of 7 V
            Seconds.of(10),          // Default timeout (10 s)
            state -> SignalLogger.writeString("SysIdSteer_State", state.toString())
        ),
        new SysIdRoutine.SysIdMechanism(
            volts -> setControl(m_steerCharacterization.withVoltage(volts.in(Volts))),
            null,
            this
        )
    );

    /* SysId routine for characterizing rotation. */
    private final SysIdRoutine m_sysIdRoutineRotation = new SysIdRoutine(
        new SysIdRoutine.Config(
            Volts.of(Math.PI / 6).per(Second),
            Volts.of(Math.PI),
            Seconds.of(10),          // Default timeout (10 s)
            state -> SignalLogger.writeString("SysIdRotation_State", state.toString())
        ),
        new SysIdRoutine.SysIdMechanism(
            output -> {
                setControl(m_rotationCharacterization.withRotationalRate(output.in(Volts)));
                SignalLogger.writeDouble("Rotational_Rate", output.in(Volts));
            },
            null,
            this
        )
    );

    /* The SysId routine to test */
    private SysIdRoutine m_sysIdRoutineToApply = m_sysIdRoutineTranslation;

    public CommandSwerveDrivetrain(
        SwerveDrivetrainConstants drivetrainConstants,
        SwerveModuleConstants<?, ?, ?>... modules
    ) {
        super(drivetrainConstants, modules);
        init();
    }

    public CommandSwerveDrivetrain(
        SwerveDrivetrainConstants drivetrainConstants,
        double odometryUpdateFrequency,
        SwerveModuleConstants<?, ?, ?>... modules
    ) {
        super(drivetrainConstants, odometryUpdateFrequency, modules);
        init();
    }

    public CommandSwerveDrivetrain(
        SwerveDrivetrainConstants drivetrainConstants,
        double odometryUpdateFrequency,
        Matrix<N3, N1> odometryStandardDeviation,
        Matrix<N3, N1> visionStandardDeviation,
        SwerveModuleConstants<?, ?, ?>... modules
    ) {
        super(drivetrainConstants, odometryUpdateFrequency, odometryStandardDeviation, visionStandardDeviation, modules);
        init();
    }

    private void init() {
        // Commands v3 Mechanism does not auto-invoke periodic(), so register it explicitly
        Scheduler.getDefault().addPeriodic(this::periodic);

        if (Utils.isSimulation()) {
            startSimThread();
        }
    }

    /**
     * Returns a command that applies the specified control request to this swerve drivetrain.
     * Commands v3 requires an explicit name for telemetry.
     */
    public Command applyRequest(String name, Supplier<SwerveRequest> request) {
        return runRepeatedly(() -> this.setControl(request.get())).named(name);
    }

    /** Overload with a default name so existing callers compile without changes. */
    public Command applyRequest(Supplier<SwerveRequest> request) {
        return applyRequest("Swerve Apply Request", request);
    }

    public Command sysIdQuasistatic(SysIdRoutine.Direction direction) {
        return m_sysIdRoutineToApply.quasistatic(direction);
    }

    public Command sysIdDynamic(SysIdRoutine.Direction direction) {
        return m_sysIdRoutineToApply.dynamic(direction);
    }

    public void periodic() {
        // Removed automatic operator perspective flipping so 0° facing away from your alliance wall stays consistent
    }

    private void startSimThread() {
        m_lastSimTime = Utils.getCurrentTimeSeconds();

        m_simNotifier = new Notifier(() -> {
            final double currentTime = Utils.getCurrentTimeSeconds();
            double deltaTime = currentTime - m_lastSimTime;
            m_lastSimTime = currentTime;

            updateSimState(deltaTime, RobotController.getBatteryVoltage());
        });
        m_simNotifier.startPeriodic(kSimLoopPeriod);
    }

    @Override
    public void addVisionMeasurement(Pose2d visionRobotPoseMeters, double timestampSeconds) {
        super.addVisionMeasurement(visionRobotPoseMeters, timestampSeconds);
    }

    @Override
    public void addVisionMeasurement(
            Pose2d visionRobotPoseMeters,
            double timestampSeconds,
            Matrix<N3, N1> visionMeasurementStdDevs) {
        double fpgaNowSeconds = RobotController.getTime() / 1_000_000.0;
        double ctNowSeconds = Utils.getCurrentTimeSeconds();
        double convertedTime = timestampSeconds + (ctNowSeconds - fpgaNowSeconds);

        super.addVisionMeasurement(
            visionRobotPoseMeters,
            convertedTime,
            visionMeasurementStdDevs
        );
    }

    @Override
    public Optional<Pose2d> samplePoseAt(double timestampSeconds) {
        return super.samplePoseAt(timestampSeconds);
    }

    public void GyroReset() {
        this.getPigeon().setYaw(0);
        this.resetRotation(Rotation2d.ZERO);
    }

    public double[] GyroGet() {
        double[] returnVar = {0, 0, 0, 0, 0, 0};
        returnVar[0] = this.getState().Pose.getRotation().getDegrees();
        returnVar[1] = this.getPigeon().getAngularVelocityZWorld().getValueAsDouble();
        returnVar[2] = this.getPigeon().getPitch().getValueAsDouble();
        returnVar[3] = this.getPigeon().getAngularVelocityYWorld().getValueAsDouble();
        returnVar[4] = this.getPigeon().getRoll().getValueAsDouble();
        returnVar[5] = this.getPigeon().getAngularVelocityXWorld().getValueAsDouble();
        return returnVar;
    }
    public Pose2d getPose(){
        return this.getState().Pose;
    }
}
