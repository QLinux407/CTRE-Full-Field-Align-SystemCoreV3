package frc.robot.Opmodes.Autos;

import org.wpilib.command3.Command;
import org.wpilib.tunable.TunableBoolean;

import com.ctre.phoenix6.swerve.SwerveRequest;

import frc.robot.Robot;
import frc.robot.subsystems.CommandSwerveDrivetrain;

public class AutoCommands {

    public AutoCommands() {

    }

    public static Command AutoCommand(CommandSwerveDrivetrain drivetrain, SwerveRequest.FieldCentric drive, Robot robot, TunableBoolean align) {
        return Command.requiring(drivetrain).executing(coroutine -> {

            // {targetX, targetY, targetRot}
            System.out.println("Auto finished!");
            double[][] waypoints = {
                {8.256801498777694, 0.6108217229177888, 90},                  // to center
                {8.229133044132475, 3.4621503781898433, 90},                  // across
                {7.741499412576428, 2.065012933532223, -106.160888671875},    // across again
                {5.777736696334704, 2.1576838732979122, -133.53057861328128}, // prepare bump crossing
                {3.215098981626683, 1.9325948690361634, 53.94287109375},      // bump cross
                {3.179709455711016, 0.5432686863694951, 0}                    // reset
            };

            // Runs the full waypoint sequence twice
            for (int i = 0; i < 2; i++) {
                for (double[] wp : waypoints) {
                    double targetX = wp[0];
                    double targetY = wp[1];
                    double targetRot = wp[2];

                    while ((Math.hypot(drivetrain.getState().Pose.getX() - targetX,
                                       drivetrain.getState().Pose.getY() - targetY) > 0.1) ||
                           (Math.abs(drivetrain.getState().Pose.getRotation().getDegrees() - targetRot) > 10)) {
                        robot.align.goTo(drivetrain, drive, targetX, targetY, targetRot);
                        coroutine.yield();
                    }
                }
                coroutine.yield();
            }
        }).named("Auto Align");
    }
}