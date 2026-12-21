package frc.robot.subsystems;

import java.util.function.IntSupplier;

import com.ctre.phoenix6.swerve.SwerveRequest;

import org.wpilib.command3.Command;
import org.wpilib.command3.Mechanism;
import org.wpilib.math.controller.PIDController;
import org.wpilib.telemetry.Telemetry;
import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.TunableDouble;
import org.wpilib.tunable.Tunables;

import frc.robot.Constants;

public class AutoAlign implements Mechanism {
    PIDController xPidController = new PIDController(Constants.AutoAlignConstants.kPX, Constants.AutoAlignConstants.kIX, Constants.AutoAlignConstants.kDX);
    PIDController yPidController = new PIDController(Constants.AutoAlignConstants.kPY, Constants.AutoAlignConstants.kIY, Constants.AutoAlignConstants.kDY);
    PIDController rotationPidController = new PIDController(Constants.AutoAlignConstants.kPRotation, Constants.AutoAlignConstants.kIRotation, Constants.AutoAlignConstants.kDRotation);
    
    double x = 0;
    double y = 0;
    double rotation = 0;
    private final TunableDouble X = Tunables.addDouble("X", 0.05);
    private final TunableDouble Y = Tunables.addDouble("Y", 0.05);
    private final TunableBoolean Aligning = Tunables.addBoolean("Aligning", false);
    private final TunableBoolean TestAligning = Tunables.addBoolean("test", false);
    

    public AutoAlign() {
        rotationPidController.enableContinuousInput(-180, 180);
        xPidController.setTolerance(0.005);
        yPidController.setTolerance(0.005);
        
    }

    public void Align(CommandSwerveDrivetrain drivetrain, SwerveRequest.FieldCentric drive, int selection) {
        x = drivetrain.getState().Pose.getX();
        y = drivetrain.getState().Pose.getY();
        rotation = drivetrain.getState().Pose.getRotation().getDegrees();

        

        Telemetry.log("X Pose", x);
        Telemetry.log("Y Pose", y);
        Telemetry.log("Rotation Pose", rotation);

        x = xPidController.calculate(x, Constants.AutoAlignConstants.targetX[selection]);
        y = yPidController.calculate(y, Constants.AutoAlignConstants.targetY[selection]);
        rotation = rotationPidController.calculate(rotation, Constants.AutoAlignConstants.targetRotation[selection]);

        Telemetry.log("X Speed Raw", x);
        Telemetry.log("Y Speed Raw", y);
        Telemetry.log("Rotation Speed Raw", rotation);

        double speed = Math.hypot(x, y);
        if (speed > Constants.AutoAlignConstants.MaxSpeed) {
            double scale = Constants.AutoAlignConstants.MaxSpeed / speed;
            x *= scale;
            y *= scale;
        }
        // if (speed < Constants.AutoAlignConstants.MinSpeed) {
        //     double scale = speed/Constants.AutoAlignConstants.MinSpeed ;
        //     x *= scale;
        //     y *= scale;
        // }

        double maxAngular = Constants.AutoAlignConstants.MaxAngularSpeed;
        rotation = Math.clamp(rotation, -maxAngular, maxAngular);

        drivetrain.setControl(drive.withVelocityX(x).withVelocityY(y).withRotationalRate(rotation));

        Telemetry.log("X Speed", x);
        Telemetry.log("Y Speed", y);
        Telemetry.log("Rotation Speed", rotation);
    }
    public void goTo(CommandSwerveDrivetrain drivetrain, SwerveRequest.FieldCentric drive, double X,double Y, double Heading) {
        x = drivetrain.getState().Pose.getX();
        y = drivetrain.getState().Pose.getY();
        rotation = drivetrain.getState().Pose.getRotation().getDegrees();
        

        Telemetry.log("X Pose", x);
        Telemetry.log("Y Pose", y);
        Telemetry.log("Rotation Pose", rotation);

        x = xPidController.calculate(x, X);
        y = yPidController.calculate(y, Y);
        rotation = rotationPidController.calculate(rotation, Heading);

        Telemetry.log("X Speed Raw", x);
        Telemetry.log("Y Speed Raw", y);
        Telemetry.log("Rotation Speed Raw", rotation);

        double speed = Math.hypot(x, y);
        if (speed > Constants.AutoAlignConstants.MaxSpeed) {
            double scale = Constants.AutoAlignConstants.MaxSpeed / speed;
            x *= scale;
            y *= scale;
        }
        // if (speed < Constants.AutoAlignConstants.MinSpeed) {
        //     double scale = speed/Constants.AutoAlignConstants.MinSpeed ;
        //     x *= scale;
        //     y *= scale;
        // }

        double maxAngular = Constants.AutoAlignConstants.MaxAngularSpeed;
        rotation = Math.clamp(rotation, -maxAngular, maxAngular);

        drivetrain.setControl(drive.withVelocityX(x).withVelocityY(y).withRotationalRate(rotation));

        Telemetry.log("X Speed", x);
        Telemetry.log("Y Speed", y);
        Telemetry.log("Rotation Speed", rotation);
    }

    public Command alignCommand(CommandSwerveDrivetrain drivetrain, SwerveRequest.FieldCentric drive) {
        return Command.requiring(drivetrain, this).executing(coroutine -> {
            x = drivetrain.getState().Pose.getX();
            y = drivetrain.getState().Pose.getY();
            rotation = drivetrain.getState().Pose.getRotation().getDegrees();

            
            while(Aligning.get()){
                
                coroutine.yield();
                
                while(Math.hypot(drivetrain.getState().Pose.getX() - 1.64, drivetrain.getState().Pose.getY() - 4.07) > 0.05){
                    goTo(drivetrain, drive, 1.64, 4.07, 0);
                    
                    coroutine.yield();
                }
                while(Math.hypot(drivetrain.getState().Pose.getX() - 3.45, drivetrain.getState().Pose.getY() - 5.52) > 0.05){
                    goTo(drivetrain, drive, 3.45, 5.52, 0);
                    
                    coroutine.yield();
                }
                while(Math.hypot(drivetrain.getState().Pose.getX() - 3.45, drivetrain.getState().Pose.getY() - 2.14) > 0.05){
                    goTo(drivetrain, drive, 3.45, 2.14, 0);
                    coroutine.yield();
                }
                coroutine.yield();
            }
            
        }).named("Auto Align");
    }
}
