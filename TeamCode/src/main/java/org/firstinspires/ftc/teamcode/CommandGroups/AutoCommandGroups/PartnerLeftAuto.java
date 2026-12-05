package org.firstinspires.ftc.teamcode.CommandGroups.AutoCommandGroups;

import com.arcrobotics.ftclib.command.ConditionalCommand;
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
import org.firstinspires.ftc.teamcode.Commands.Intake.IntakeCommand;
import org.firstinspires.ftc.teamcode.Commands.IntakeRunEndless;
import org.firstinspires.ftc.teamcode.Commands.Utility.Pause;
import org.firstinspires.ftc.teamcode.Commands.Utility.WaitForTagCommand;
import org.firstinspires.ftc.teamcode.RobotContainer;
import org.firstinspires.ftc.teamcode.Utility.AutoFunctions;

public class PartnerLeftAuto extends SequentialCommandGroup {
    // this is the amount of time we can wait for our partner to tip the hive
    // before we have to park
    public static final double MAX_PARTNER_DELAY = 25.0;
    boolean TagSeen;
    SequentialCommandGroup cmd;
    // Constructor
    public PartnerLeftAuto() {
        addCommands(
                new InstantCommand(() -> RobotContainer.odometry.setCurrentPos(
                        AutoFunctions.redVsBlue(new Pose2d(1.6, 0.3, new Rotation2d(Math.toRadians(180.0)))))),

                // 1. Wait for tag or timeout
                new ParallelRaceGroup(
                        new Pause(MAX_PARTNER_DELAY),
                        new WaitForTagCommand()
                ),

                // 2. Evaluated ONLY after the ParallelRaceGroup finishes
                new ConditionalCommand(
                        new SequentialCommandGroup(
                                new ShootAll(),
                                new Pause(0.1),
                                new MoveToPose(1.0, 2.0, new Pose2d(1.2, 0.3, new Rotation2d(Math.toRadians(15.0)))),
                                new MoveToPose(1.0, 2.0, new Pose2d(1.5, 0.38, new Rotation2d(Math.toRadians(15.0)))),
                                new ParallelRaceGroup(
                                        new IntakeRunEndless(),
                                        new Pause(5.0)
                                )
                        ),
                        new InstantCommand(), // no-op when no tag was seen
                        () -> RobotContainer.limeLight.hasTagSeenOnce()
                ),

                // 3. Always runs afterward (park)
                new MoveToPose(1.0, 1.0, new Pose2d(1.1, 0.3, new Rotation2d(Math.toRadians(180.0)))),
                new MoveToPose(1.0, 1.0, new Pose2d(1.1, 1.4, new Rotation2d(Math.toRadians(180.0))))
        );
    }


    @Override
    public void initialize () {

    }

    @Override
    public void execute(){

    }

    /**
     * Checks if the dynamically constructed command sequence has completed.
     *
     * @author gbuckholtz
     *
     * @return true when the sequence is finished, false otherwise
     */
    @Override
    public boolean isFinished() {
        return false;
    }

    /**
     * Ends the dynamic sequence when finished or interrupted.
     *
     * @author gbuckholtz
     *
     * @param interrupted true if interrupted by the scheduler
     */
    @Override
    public void end(boolean interrupted) {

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