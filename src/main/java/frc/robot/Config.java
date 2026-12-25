package frc.robot;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.GravityTypeValue;
import com.ctre.phoenix6.signals.NeutralModeValue;

public final class Config {
    public static final class MotorConfigs {
        public static final TalonFXConfiguration MOTOR_CONFIG = new TalonFXConfiguration();

            static {
                // PID & Feedforward gains (Slot 0)
                MOTOR_CONFIG.Slot0.kP = 0.1; // how much "push" you have, more push = quicker
                MOTOR_CONFIG.Slot0.kI = 0.0; // Corrects accumulated error (9.5 goes to 10 with extra push)
                MOTOR_CONFIG.Slot0.kD = 0; // Softens P curve, stops oscillations
                MOTOR_CONFIG.Slot0.kS = 0.40; // overcomes gearbox static friction
                MOTOR_CONFIG.Slot0.kV = 0.000; // Helps maintain velocity point
                MOTOR_CONFIG.Slot0.kA = 0; // Helps reach desired acceleration
                MOTOR_CONFIG.Slot0.kG = 0.5; // helps overcome force of gravity on arm/elevator/etc
                MOTOR_CONFIG.Slot0.GravityType = GravityTypeValue.Arm_Cosine; // knows you are doing arm, could be elevator

                

                MOTOR_CONFIG.ClosedLoopRamps.DutyCycleClosedLoopRampPeriod = 0.05;
                MOTOR_CONFIG.MotorOutput.PeakForwardDutyCycle = 0.95;
                MOTOR_CONFIG.MotorOutput.PeakReverseDutyCycle = -0.95;
                MOTOR_CONFIG.MotorOutput.NeutralMode = NeutralModeValue.Brake;
                MOTOR_CONFIG.CurrentLimits.SupplyCurrentLimit = 50;
        }
    }
}