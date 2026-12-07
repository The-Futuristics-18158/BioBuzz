package org.firstinspires.ftc.teamcode.CommandGroups.AutoCommandGroups;

import com.arcrobotics.ftclib.command.ConditionalCommand;
import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.ParallelRaceGroup;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.geometry.Pose2d;
import com.arcrobotics.ftclib.geometry.Rotation2d;

import org.firstinspires.ftc.teamcode.CommandGroups.ShootAll;
import org.firstinspires.ftc.teamcode.CommandGroups.TeleOpSequences.ShootCommand;
import org.firstinspires.ftc.teamcode.CommandGroups.TeleOpSequences.ShotSequence;
import org.firstinspires.ftc.teamcode.Commands.Drive.MoveToPose;
import org.firstinspires.ftc.teamcode.Commands.Drive.TurnTo;
import org.firstinspires.ftc.teamcode.Commands.Intake.IntakeCommand;
import org.firstinspires.ftc.teamcode.Commands.IntakeRunEndless;
import org.firstinspires.ftc.teamcode.Commands.Utility.Pause;
import org.firstinspires.ftc.teamcode.Commands.Utility.WaitForTagCommand;
import org.firstinspires.ftc.teamcode.RobotContainer;
import org.firstinspires.ftc.teamcode.Utility.AutoFunctions;

public class PartnerRightAuto extends SequentialCommandGroup {

    // Constructor
    public PartnerRightAuto() {

        addCommands (
                //Set odometry
                new InstantCommand(()-> RobotContainer.odometry.setCurrentPos(AutoFunctions.redVsBlue(new Pose2d(-1.6, 0.3, new Rotation2d(Math.toRadians(0.0)))))),

                //Shoot
                new ShootAll(),

                //Push off wall
                new MoveToPose(0.5, 0.5, new Pose2d(-1.2, 0.3, new Rotation2d(Math.toRadians(0.0)))),

                //Get into garden intake position
                new TurnTo(90.0, false, 1.0),
                new MoveToPose(
                        1.5,
                        1.0,
                        AutoFunctions.redVsBlue((new Pose2d(-1.2, 1.6, new Rotation2d(Math.toRadians(90.0)))))),
                new TurnTo(180.0, false, 1.0),

                //Reset tag seen status
                new InstantCommand(() -> RobotContainer.limeLight.resetTagSeenOnce()),

                // Turn on intake and move to garden
                new ParallelRaceGroup(
                        new IntakeRunEndless(),
                        new MoveToPose(
                                0.5,
                                1.0,
                                AutoFunctions.redVsBlue((new Pose2d(-1.6, 1.6, new Rotation2d(Math.toRadians(180.0))))))),
                //Keep intake on for 1 second
                new ParallelRaceGroup(
                        new IntakeRunEndless(),
                        new Pause(0.5)
                ),

                //Go back to starting position
                new MoveToPose(
                        0.5,
                        1.0,
                        AutoFunctions.redVsBlue(new Pose2d(-1.6, 0.3, new Rotation2d(Math.toRadians(0.0))))),

                //Move back to original hive position and check if hive is tipped
                //If tags are seen, shoot
                //If tags are not seen, park
                new ParallelRaceGroup(
                        new WaitForTagCommand(),
                        new Pause(1.0)
                ),

                new ConditionalCommand(
                        new SequentialCommandGroup(
                                new ShootAll()
                        ),
                        new InstantCommand(),

                        () -> RobotContainer.limeLight.hasTagSeenOnce()
                ),

                //Park
                new MoveToPose(1.75, 2.0, new Pose2d(-1.3, 1.0, new Rotation2d(Math.toRadians(0.0)))),
                new MoveToPose(1.75, 2.0, new Pose2d(0.6, 1.4, new Rotation2d(Math.toRadians(0.0)))),
                new TurnTo(-90.0, false, 2.0)

             //   new MoveToPose(1.0, 1.0, new Pose2d(-1.2, 1.2, new Rotation2d(Math.toRadians(0.0)))),
                //delay as long as posible
                //new Pause(12.0),
                //shoot
                //new MoveToPose(1.0, 1.0, new Pose2d(-0.6, 1.1, new Rotation2d(Math.toRadians(0.0)))),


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