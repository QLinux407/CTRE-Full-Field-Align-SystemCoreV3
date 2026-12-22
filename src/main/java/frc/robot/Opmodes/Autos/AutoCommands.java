package frc.robot.Opmodes.Autos;

import org.wpilib.command3.Command;
import org.wpilib.tunable.TunableBackend;
import org.wpilib.tunable.TunableBoolean;
import org.wpilib.tunable.Tunables;

import com.ctre.phoenix6.swerve.SwerveRequest;

import frc.robot.Robot;
import frc.robot.subsystems.AutoAlign;
import frc.robot.subsystems.CommandSwerveDrivetrain;

public class AutoCommands {
    
    public AutoCommands(){
        
    }

    public static Command alignCommand(CommandSwerveDrivetrain drivetrain, SwerveRequest.FieldCentric drive,Robot robot,TunableBoolean align) {
        return Command.requiring(drivetrain).executing(coroutine -> {
            
            double targetX=4.5;
            double targetY=7.3;
            double targetRot=-45;
            
            while(true){
                
                
                targetX=7.5;
                targetY=7.3;
                targetRot=-90;
                //to middle
                while((Math.hypot(drivetrain.getState().Pose.getX() - targetX, drivetrain.getState().Pose.getY() - targetY) > 0.05)||(Math.abs(drivetrain.getState().Pose.getRotation().getDegrees()-targetRot)>4)){
                    robot.align.goTo(drivetrain, drive, targetX, targetY, targetRot);
                    coroutine.yield();
                }
                targetX=7.5;
                targetY=4.6;
                targetRot=-90;
                //sweep across
                while((Math.hypot(drivetrain.getState().Pose.getX() - targetX, drivetrain.getState().Pose.getY() - targetY) > 0.05)||(Math.abs(drivetrain.getState().Pose.getRotation().getDegrees()-targetRot)>4)){
                    robot.align.goTo(drivetrain, drive, targetX, targetY, targetRot);
                    coroutine.yield();
                }
                targetX=6.2;
                targetY=5.6;
                targetRot=-45;
                //bump
                while((Math.hypot(drivetrain.getState().Pose.getX() - targetX, drivetrain.getState().Pose.getY() - targetY) > 0.05)||(Math.abs(drivetrain.getState().Pose.getRotation().getDegrees()-targetRot)>4)){
                    robot.align.goTo(drivetrain, drive, targetX, targetY, targetRot);
                    coroutine.yield();
                }
                //over bump and score
                targetX=2.8;
                targetY=5.6;
                targetRot=-45;
                while((Math.hypot(drivetrain.getState().Pose.getX() - targetX, drivetrain.getState().Pose.getY() - targetY) > 0.05)||(Math.abs(drivetrain.getState().Pose.getRotation().getDegrees()-targetRot)>4)){
                    robot.align.goTo(drivetrain, drive, targetX, targetY, targetRot);
                    coroutine.yield();
                }
                targetX=2.9;
                targetY=7.3;
                targetRot=-45;
                //reset postion for next dip 
                while((Math.hypot(drivetrain.getState().Pose.getX() - targetX, drivetrain.getState().Pose.getY() - targetY) > 0.05)||(Math.abs(drivetrain.getState().Pose.getRotation().getDegrees()-targetRot)>4)){
                    robot.align.goTo(drivetrain, drive, targetX, targetY, targetRot);
                    coroutine.yield();
                }
                coroutine.yield();
            }
        }).named("Auto Align");
    }    
}
