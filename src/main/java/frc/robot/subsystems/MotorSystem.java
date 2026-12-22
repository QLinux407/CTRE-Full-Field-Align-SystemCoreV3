package frc.robot.subsystems;

import org.wpilib.command3.Mechanism;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.units.Units;
import org.wpilib.units.measure.Angle;

import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.hardware.TalonFX;

import frc.robot.Constants;
import frc.robot.Config.MotorConfigs;

public class MotorSystem implements Mechanism {
    private final TalonFX motor=new TalonFX(Constants.CID.motor, null);
    private final PositionVoltage positionRequest = new PositionVoltage(0);
    private final NeutralOut neutralRequest = new NeutralOut();

    public MotorSystem(int canId) {
        
        
        motor.getConfigurator().apply(MotorConfigs.MOTOR_CONFIG, 0.05);
    }

    public void setPosition(Angle angle) {
        motor.setControl(positionRequest.withPosition(angle.in(Units.Rotations)));
    }

    public void setNeutral() {
        motor.setControl(neutralRequest);
    }

    public void resetSensorPosition(Angle setpoint) {
        motor.setPosition(setpoint.in(Units.Rotations));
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

    // Manual overrides for testing
    public void setSpeed(double speed) {
        motor.setThrottle(speed);
    }

    public void stop() {
        motor.setThrottle(0);
    }
}