package org.firstinspires.ftc.teamcode.CommandGroups;

import com.arcrobotics.ftclib.command.SequentialCommandGroup;

import org.firstinspires.ftc.teamcode.CommandGroups.TeleOpSequences.ShotSequence;
import org.firstinspires.ftc.teamcode.Commands.Utility.Pause;

/**
 * Template and reference class demonstrating how to assemble Sequential, Parallel,
 * and Race command groups using FTCLib.
 *
 * @author gbuckholtz
 */
public class ShootAll extends SequentialCommandGroup {

    /**
     * Constructs an ExampleCommandGroup.
     * Add commands using addCommands() in sequential execution order.
     *
     * @author gbuckholtz
     */
    public ShootAll() {
        addCommands(
                // Add individual commands or nested command groups here
                new ShotSequence(),
               // new Pause(1.25),
                new ShotSequence(),
                //new Pause(1.25),
                new ShotSequence(),
                //new Pause(1.25),
                new ShotSequence(),
                // new Pause(1.25),
                new ShotSequence(),
                //new Pause(1.25),
                new ShotSequence(),
                // new Pause(1.25),
                new ShotSequence(),
                //new Pause(1.25),
                new ShotSequence()
                //new Pause(1.25)
        );
    }
}