package org.firstinspires.ftc.teamcode.CommandGroups.TeleOpSequences;

import com.arcrobotics.ftclib.command.CommandBase;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.RobotContainer;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter.InniOutti;
import org.firstinspires.ftc.teamcode.Subsystems.Shooter.SimplifiedFlywheel;

/**
 * Template class for creating new FTCLib commands.
 * Outlines the standard command lifecycle: initialize, execute, isFinished, and end.
 *
 * @author gbuckholtz
 */
public class ShootCommand extends CommandBase {

    private static final double HOOD_SETTLE_SECONDS = 0.3;
    private static final double FLYWHEEL_SPEED_TOLERANCE = 20.0;
    private static final double NO_BALL_TIMEOUT_SECONDS = 0.8;

    private final SimplifiedFlywheel shooter;
    private final InniOutti inniOutti;
    private final ElapsedTime inniOuttiSettleTimer = new ElapsedTime();
    private final ElapsedTime noBallTimer = new ElapsedTime();
    private double myFlywheelSpeed;
    private int shotColour = InniOutti.NO_BALL;
    private boolean atSpeed;
    private boolean hoodNeedsSettle;
    private boolean noBall = false;

    /**
     * Constructs a new TemplateCommand.
     * Declare subsystem requirements here using addRequirements().
     *
     * @author gbuckholtz
     */
    public ShootCommand() {
        // Add required subsystems (e.g., addRequirements(RobotContainer.drivesystem);)
        addRequirements(RobotContainer.shooter);
        addRequirements(RobotContainer.inniOutti);
        shooter = RobotContainer.shooter;
        inniOutti = RobotContainer.inniOutti;
    }

    /**
     * Called once when the command is initially scheduled and started.
     *
     * @author gbuckholtz
     */
    @Override
    public void initialize() {
        // Reset timers or initial states
        atSpeed = false;
        myFlywheelSpeed = 0.0;
        shotColour = InniOutti.NO_BALL;
        hoodNeedsSettle = false;
        noBall = false;
        noBallTimer.reset();
    }

    /**
     * Called periodically while the command is actively scheduled.
     *
     * @author gbuckholtz
     */
    @Override
    public void execute() {
        // Periodic control logic
        if (shotColour == InniOutti.NO_BALL && !noBall) {
            shotColour = inniOutti.getBallColour();
            if (shotColour != InniOutti.NO_BALL) {
                hoodNeedsSettle = inniOutti.setBallColour(shotColour);
                switch (shotColour) {
                    case InniOutti.BLUE:
                    case InniOutti.RED:
                        setSpeed(1475.0); // was 1475 - good
                        break;
                    case InniOutti.YELLOW:
                        setSpeed(1425.0); // was 1475 - good, ironically
                        break;
                    default:
                        throw new IllegalStateException("Unsupported detected ball colour: " + shotColour);
                }
                if (hoodNeedsSettle) {
                    inniOuttiSettleTimer.reset();
                }
            } else if (noBallTimer.seconds() >= NO_BALL_TIMEOUT_SECONDS) {
                noBall = true;
            }
        }

        if (shotColour != InniOutti.NO_BALL) {
            myFlywheelSpeed = shooter.GetFlyWheelTargetSpeed();
        }
        double currentFlywheelSpeed = shooter.GetFlywheelSpeed();
        double flywheelSpeedError = Math.abs(currentFlywheelSpeed - myFlywheelSpeed);
        RobotContainer.telemetrySubsystem.addData("Current Flywheel Speed", currentFlywheelSpeed);
        RobotContainer.telemetrySubsystem.addData("Shoot Detected Colour", shotColour);
        RobotContainer.telemetrySubsystem.addData("Shoot Target RPM", myFlywheelSpeed);
        RobotContainer.telemetrySubsystem.addData("Shoot Speed Error", flywheelSpeedError);

        atSpeed = shotColour != InniOutti.NO_BALL
                && flywheelSpeedError <= FLYWHEEL_SPEED_TOLERANCE;
        RobotContainer.telemetrySubsystem.addData("Shoot At Speed", atSpeed);
    }

    public void setSpeed(double targetSpeed) {
        shooter.SetFlywheelSpeed(targetSpeed);
        myFlywheelSpeed = shooter.GetFlyWheelTargetSpeed();
    }

    /**
     * Returns whether a ball was detected during this command run.
     *
     * @return true if a valid ball colour was detected and the command did not abort for no ball
     */
    public boolean hasBall() {
        return shotColour != InniOutti.NO_BALL && !noBall;
    }

    /**
     * Evaluates whether the command has completed its execution.
     *
     * @author gbuckholtz
     *
     * @return true when finished, false to continue executing
     */
    @Override
    public boolean isFinished() {
        boolean hoodSettled = !hoodNeedsSettle
                || inniOuttiSettleTimer.seconds() >= HOOD_SETTLE_SECONDS;
        boolean readyToShoot = atSpeed && hoodSettled;
        RobotContainer.telemetrySubsystem.addData("Shoot Hood Settled", hoodSettled);
        RobotContainer.telemetrySubsystem.addData("Shoot Ready", readyToShoot);
        RobotContainer.telemetrySubsystem.addData("Shoot No Ball", noBall);
        return readyToShoot || noBall;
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