package org.firstinspires.ftc.teamcode.CommandGroups.AutoCommandGroups;

import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.ParallelRaceGroup;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.geometry.Pose2d;
import com.arcrobotics.ftclib.geometry.Rotation2d;

import org.firstinspires.ftc.teamcode.CommandGroups.ShootAll;
import org.firstinspires.ftc.teamcode.CommandGroups.TeleOpSequences.ShotSequence;
import org.firstinspires.ftc.teamcode.Commands.Drive.MoveToPose;
import org.firstinspires.ftc.teamcode.Commands.Drive.TurnTo;
import org.firstinspires.ftc.teamcode.Commands.Intake.IntakeCommand;
import org.firstinspires.ftc.teamcode.Commands.IntakeRunEndless;
import org.firstinspires.ftc.teamcode.Commands.Utility.Pause;
import org.firstinspires.ftc.teamcode.RobotContainer;
import org.firstinspires.ftc.teamcode.Utility.AutoFunctions;

public class PartnerRightAuto extends SequentialCommandGroup {

    // Constructor
    public PartnerRightAuto() {

        addCommands (
                //Add commands
                new InstantCommand(()-> RobotContainer.odometry.setCurrentPos(AutoFunctions.redVsBlue(new Pose2d(-1.6, 0.3, new Rotation2d(Math.toRadians(0.0)))))),

                new MoveToPose(1.0, 1.0, new Pose2d(-1.56, 0.3, new Rotation2d(Math.toRadians(0.0)))),
                new ShootAll(),
                // Turn towards the garden and get into position
                new MoveToPose(
                        1.5,
                        1.0,
                        AutoFunctions.redVsBlue((new Pose2d(-1.5, 0.3, new Rotation2d(Math.toRadians(0)))))),

                new TurnTo(90.0, false, 1.0),

                // Turn on Intake and Move to Corner of Garden
                new ParallelRaceGroup(
                        new IntakeRunEndless(),
                        new MoveToPose(
                                0.6,
                                1.0,
                                AutoFunctions.redVsBlue((new Pose2d(-1.62, 1.68, new Rotation2d(Math.toRadians(90))))))),
                new MoveToPose(1.0, 1.0, new Pose2d(-1.2, 1.2, new Rotation2d(Math.toRadians(0.0)))),
                //delay as long as posible
                //new Pause(12.0),
                //shoot
                //new MoveToPose(1.0, 1.0, new Pose2d(-0.6, 1.1, new Rotation2d(Math.toRadians(0.0)))),
                new MoveToPose(1.0, 1.0, new Pose2d(0.8, 1.4, new Rotation2d(Math.toRadians(0.0))))
        );
    }
}

//Example MoveToPose
// new MoveToPose(
//           1.5,
//           1.0,
// AutoFunctions.redVsBlue(new Pose2d(-0.22, 1.2, new Rotation2d(Math.toRadians(-90))))
//        ),

//Example FollowPath
// new FollowPath(
//             2.0,
//             1.0,
//             0.0,
//             0.0,
// AutoFunctions.redVsBlue(new Rotation2d(Math.toRadians(-90.0))),
// new ArrayList<Translation2d>() {{ }},
// AutoFunctions.redVsBlue(new Pose2d(0.55, 0.25, new Rotation2d(Math.toRadians(-180)))),
// AutoFunctions.redVsBlue(new Rotation2d(Math.toRadians(-180)))),


// Example #2: Using conditional command
// conditionally run commands depending on condition
/*      new FourWayConditionalCommand(
            ()-> { return true; },
            new SequentialCommandGroup(
                commands to do this
            ),
            ()-> { return false; },
            new SequentialCommandGroup(
                commands to do that
            ),
            ()-> { return false; },
            new SequentialCommandGroup(
                commands to do those
            ),
            new SequentialCommandGroup(
                commands to do something else
            )

        ) // end FourWayCondition
*/