package org.firstinspires.ftc.teamcode.Commands.Utility;

import com.arcrobotics.ftclib.command.CommandBase;
import com.qualcomm.hardware.limelightvision.Limelight3A;

import org.firstinspires.ftc.teamcode.RobotContainer;
import org.firstinspires.ftc.teamcode.Subsystems.Cameras.LimeLight;

/**
 * Template class for creating new FTCLib commands.
 * Outlines the standard command lifecycle: initialize, execute, isFinished, and end.
 *
 * @author gbuckholtz
 */
public class WaitForTagCommand extends CommandBase {
LimeLight limeLight;
    /**
     * Constructs a new TemplateCommand.
     * Declare subsystem requirements here using addRequirements().
     *
     * @author gbuckholtz
     */
    public WaitForTagCommand() {
        // Add required subsystems (e.g., addRequirements(RobotContainer.drivesystem);)
        limeLight = RobotContainer.limeLight;
        addRequirements(limeLight);
    }

    /**
     * Called once when the command is initially scheduled and started.
     *
     * @author gbuckholtz
     */
    @Override
    public void initialize() {
        // Reset timers or initial states
    }

    /**
     * Called periodically while the command is actively scheduled.
     *
     * @author gbuckholtz
     */
    @Override
    public void execute() {
        // Periodic control logic

    }

    /**
     * Evaluates whether the command has completed its execution.
     *
     * @author gbuckholtz
     *
     * @return true once a tag has been seen, false to continue waiting
     */
    @Override
    public boolean isFinished() {

        if (limeLight.numberOfTags() >=1) {
        return true;
        }
        else
        {
            return false;
        }
    }

    /**
     * Called once when the command finishes or is interrupted by another command.
     *
     * @author gbuckholtz
     *
     * @param interrupted true if the command was interrupted by the scheduler, false if it completed normally
     */
    @Override
    public void end(boolean interrupted) {
        // Stop motors or reset subsystems
    }
}