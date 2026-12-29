package frc.robot.subsystems;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.units.Units;
import org.wpilib.units.measure.Angle;

import com.ctre.phoenix6.CANBus;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.hardware.TalonFX;

import frc.robot.Constants;
import frc.robot.Config.MotorConfigs;

public class MotorSystem implements Mechanism {
    private CANBus can = new CANBus("Mechanisms");
    private final TalonFX motor=new TalonFX(Constants.CID.motor,can);
    private final PositionVoltage positionRequest = new PositionVoltage(0);
    private final NeutralOut neutralRequest = new NeutralOut();

    public MotorSystem() {
        
        
        motor.getConfigurator().apply(MotorConfigs.MOTOR_CONFIG, 0.05);
    }

    public void setPosition(double angle) {
        motor.setControl(positionRequest.withPosition(angle));
    }

    public void setNeutral() {
        motor.setControl(neutralRequest);
    }

    public void resetSensorPosition(double angle) {
        motor.setPosition(angle);
    }

    public double getCurrentPosition() {
        return motor.getPosition().getValueAsDouble(); // rotations
    }

    public double getCurrentVelocity() {
        return motor.getVelocity().getValueAsDouble(); // rotations per second (RPS)
    }

    public void logTelemetry() {
        Telemetry.log("Motor/PosRotations", getCurrentPosition());
    }
    public Command setSpeedCommand(double speed) {
        return run(coroutine -> {
            System.out.print("RUNNING MOTOR");
             motor.setThrottle(speed);
        }).named("Run Motor at " + speed);
    }
    
}