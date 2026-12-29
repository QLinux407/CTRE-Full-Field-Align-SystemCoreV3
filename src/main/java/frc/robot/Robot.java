// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import static org.wpilib.units.Units.*;

import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;

import org.wpilib.framework.OpModeRobot;
import org.wpilib.smartdashboard.Field2d;
import org.wpilib.telemetry.Telemetry;

import frc.robot.generated.TunerConstants;
import frc.robot.subsystems.AutoAlign;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.subsystems.MotorSystem;
import frc.robot.util.ToBlue;

public class Robot extends OpModeRobot {
    // Shared drivetrain, requests, and helpers accessible by all OpModes
    public final double maxSpeed = TunerConstants.kSpeedAt12Volts.in(MetersPerSecond);
    public final double maxAngularRate = RotationsPerSecond.of(0.75).in(RadiansPerSecond);

    public final SwerveRequest.FieldCentric drive = new SwerveRequest.FieldCentric()
            .withDeadband(maxSpeed * 0.1).withRotationalDeadband(maxAngularRate * 0.1)
            .withDriveRequestType(DriveRequestType.OpenLoopVoltage);

    public final SwerveRequest.Idle idle = new SwerveRequest.Idle();

    public final CommandSwerveDrivetrain drivetrain = TunerConstants.createDrivetrain();
    public final AutoAlign align = new AutoAlign();
    public final MotorSystem m_motorSystem = new MotorSystem();

    private final frc.robot.Telemetry logger = new frc.robot.Telemetry(maxSpeed);
    private final Field2d m_fieldAllianceSide = new Field2d();
    private final Field2d m_fieldTrue = new Field2d();
    

    public Robot() {
        drivetrain.registerTelemetry(logger::telemeterize);
        Telemetry.log("Field Alliance", m_fieldAllianceSide);
        Telemetry.log("Field True", m_fieldTrue);
        Telemetry.log("Selection", 0);
    }
}