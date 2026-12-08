package org.firstinspires.ftc.teamcode.CommandGroups.AutoCommandGroups;

import com.arcrobotics.ftclib.command.InstantCommand;
import com.arcrobotics.ftclib.command.ParallelRaceGroup;
import com.arcrobotics.ftclib.command.SequentialCommandGroup;
import com.arcrobotics.ftclib.geometry.Pose2d;
import com.arcrobotics.ftclib.geometry.Rotation2d;

import org.firstinspires.ftc.teamcode.CommandGroups.ShootAll;
import org.firstinspires.ftc.teamcode.CommandGroups.TeleOpSequences.IntakeSequence;
import org.firstinspires.ftc.teamcode.CommandGroups.TeleOpSequences.ShotSequence;
import org.firstinspires.ftc.teamcode.Commands.Drive.MoveToPose;
import org.firstinspires.ftc.teamcode.Commands.Drive.TurnTo;
import org.firstinspires.ftc.teamcode.Commands.IntakeRunEndless;
import org.firstinspires.ftc.teamcode.Commands.Utility.Pause;
import org.firstinspires.ftc.teamcode.RobotContainer;
import org.firstinspires.ftc.teamcode.Utility.AutoFunctions;

public class SoloGarden extends SequentialCommandGroup {

    // Constructor
    public SoloGarden() {

        addCommands (
                // Was X = 1.59 Y Was -0.39
                new InstantCommand(()-> RobotContainer.odometry.setCurrentPos(AutoFunctions.redVsBlue(new Pose2d(-1.56, 0.34, new Rotation2d(Math.toRadians(0.0)))))),

                //shot sequence

                new ShootAll(),

                // Move off of wall
                new MoveToPose(
                        1.5,
                        1.0,
                        AutoFunctions.redVsBlue((new Pose2d(-1.5, 0.3, new Rotation2d(Math.toRadians(0)))))),

                // Quick turn to face the garden
                new TurnTo(90.0, false, 1.0),

                // Position in front of garden
                new MoveToPose(
                        1.5,
                        1.0,
                        AutoFunctions.redVsBlue((new Pose2d(-1.20, 1.6, new Rotation2d(Math.toRadians(90.0)))))),

                new TurnTo(180.0, false, 0.5),

                // Turn on intake and move to garden
                new ParallelRaceGroup(
                        new IntakeRunEndless(),
                        new MoveToPose(
                                0.5,
                                1.0,
                                AutoFunctions.redVsBlue((new Pose2d(-1.5, 0.3, new Rotation2d(Math.toRadians(180))))))),
                //Keep intake on for 1 extra second
                new ParallelRaceGroup(
                        new IntakeRunEndless(),
                        new Pause(1.0)
                ),

//               // Original - Turn on Intake and Move to Corner of Garden
//                 new ParallelRaceGroup(
//                        new IntakeRunEndless(),
//                        new MoveToPose(
//                                0.6,
//                                1.0,
//                                AutoFunctions.redVsBlue((new Pose2d(-1.62, 1.68, new Rotation2d(Math.toRadians(90))))))),


                //new MoveToPose(1.0, 1.0, new Pose2d(-1.2, 0.9, new Rotation2d(Math.toRadians(180.0)))),
                new MoveToPose(1.0, 1.0, new Pose2d(-1.2, 0.25, new Rotation2d(Math.toRadians(180.0)))),



                //Moves to other side of hive and shoots pollen into it
//                new MoveToPose(2.0, 2.0, new Pose2d(1.2, 0.9, new Rotation2d(Math.toRadians(180.0)))),//Big move
//                new MoveToPose(1.0, 1.0, new Pose2d(1.2, 0.2, new Rotation2d(Math.toRadians(180.0)))),

                //Move to other side of hive and shoot
                new MoveToPose(1.85, 2.0, new Pose2d(1.61, 0.25, new Rotation2d(Math.toRadians(180.0)))),//Bigger move
                new ShootAll(),

//                //Takes pollen from a hive?
//                new MoveToPose(1.0, 1.0, new Pose2d(1.5, 0.35, new Rotation2d(Math.toRadians(20.0)))),
//                new IntakeSequence(),
//
//                //Moves to other side of hive and shoots again
//                new MoveToPose(1.0, 1.0, new Pose2d(1.56, 0.3, new Rotation2d(Math.toRadians(180.0)))),
//                new ShootAll(),

                //Park
                new MoveToPose(1.0, 1.0, new Pose2d(1.2, 0.3, new Rotation2d(Math.toRadians(180.0)))),
                new MoveToPose(1.0, 1.0, new Pose2d(1.2, 1.4, new Rotation2d(Math.toRadians(180.0))))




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