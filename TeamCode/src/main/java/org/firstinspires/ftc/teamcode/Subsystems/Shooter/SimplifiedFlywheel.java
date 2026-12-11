package org.firstinspires.ftc.teamcode.Subsystems.Shooter;

import com.acmerobotics.dashboard.FtcDashboard;
import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RobotContainer;

/**
 * Subsystem controlling the dual-motor shooter flywheel mechanism.
 * Utilizes closed-loop PIF (Proportional-Integral-Feedforward) control to maintain target rotational speed in RPM.
 *
 * @author superzokabear
 */
public class SimplifiedFlywheel extends SubsystemBase {

    // Dual flywheel motor hardware references
    private final DcMotorEx flywheelMotorRight;
    private final DcMotorEx flywheelMotorLeft;

    // Conversion and physical limits constants
    private final double MAXRPM = 6000.0;
    private final double TICKSPStoRPM = (1.0 / 28.0) * 60.0;

    // Flywheel target, persistent offset, and actual velocity
    public static double targetSpeed;
    private double baseTargetSpeed;
    private double speedOffset;
    private double leftCurrentSpeed;
    private double rightCurrentSpeed;
    int ticksPerRev = 28; // as this motor’s spec has 28 pulses (ticks) per rotation

    /**
     * Initializes the flywheel subsystem, configures motor directions, sets zero-power behavior
     * to float (coast), and zeroes controller state variables.
     *
     * @author superzokabear
     */
    public SimplifiedFlywheel() {
        // Retrieve flywheel motors from the active OpMode's hardware map
        flywheelMotorRight = RobotContainer.ActiveOpMode.hardwareMap.get(DcMotorEx.class, "rightShooterMotor");
        flywheelMotorLeft = RobotContainer.ActiveOpMode.hardwareMap.get(DcMotorEx.class, "leftShooterMotor");

        // Both motors are reversed for proper shooter rotation
        flywheelMotorLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        flywheelMotorRight.setDirection(DcMotorSimple.Direction.REVERSE);

        // Set motors to coast when unpowered
        flywheelMotorRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheelMotorLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Set PIDF for Flywheel Motors
        flywheelMotorLeft.setVelocityPIDFCoefficients(70,1,0,13.1); // 30, 0, 0, 13.1 dialed in
        flywheelMotorRight.setVelocityPIDFCoefficients(70,1,0,14.6); // 30, 0, 0, 14.6 dialed in

        // Initially zero the motor power
        flywheelMotorRight.setPower(0.0);
        flywheelMotorLeft.setPower(0.0);

        // Target speed and persistent offset default to 0.0 RPM for this OpMode
        baseTargetSpeed = 0.0;
        speedOffset = 0.0;
        targetSpeed = 0.0;

    }

    /**
     * Method called periodically by the command scheduler to compute and apply the PIF velocity control loop.
     *
     * @author superzokabear
     */
    @Override
    public void periodic() {
        // If robot is not in Auto or TeleOp, force flywheel motors off
        if (RobotContainer.GetCurrentMode() != RobotContainer.Modes.Auto &&
                RobotContainer.GetCurrentMode() != RobotContainer.Modes.TeleOp) {
            flywheelMotorRight.setPower(0.0);
            flywheelMotorLeft.setPower(0.0);
        } else {
            // Calculate current velocity in RPM from encoder ticks per second
            leftCurrentSpeed = flywheelMotorLeft.getVelocity() * TICKSPStoRPM;
            flywheelMotorLeft.setVelocity((targetSpeed / 60) * ticksPerRev);
            rightCurrentSpeed = flywheelMotorRight.getVelocity() * TICKSPStoRPM;
            flywheelMotorRight.setVelocity((targetSpeed / 60) * ticksPerRev);
            //RobotContainer.telemetrySubsystem.addData("Target RPM", targetSpeed);
            //RobotContainer.telemetrySubsystem.addData("RPM Left", leftCurrentSpeed);
            //RobotContainer.telemetrySubsystem.addData("RPM Right", rightCurrentSpeed);
        }
        // Add Flywheel target and Actual to Ftc Dashboard
        FtcDashboard dashboard = FtcDashboard.getInstance();
        Telemetry dashboardTelemetry = dashboard.getTelemetry();
        dashboardTelemetry.addData("Desired Flywheel Speed (RPM)", targetSpeed);
        dashboardTelemetry.addData("Flywheel Speed Offset (RPM)", speedOffset);
        dashboardTelemetry.addData("Left Flywheel Speed (RPM)", leftCurrentSpeed);
        dashboardTelemetry.addData("Right Flywheel Speed (RPM)", rightCurrentSpeed);
        dashboardTelemetry.update();
    }

    /**
     * Sets the desired base target speed for the shooter flywheel in RPM,
     * preserving any persistent speed offset applied during the OpMode.
     *
     * @author superzokabear
     *
     * @param RPM the desired base flywheel speed in revolutions per minute
     */
    public void SetFlywheelSpeed(double RPM) {
        // Update commanded base flywheel speed and apply persistent offset
        baseTargetSpeed = RPM;
        updateTargetSpeed();
    }

    public double GetFlywheelSpeed() {
        return leftCurrentSpeed;
    }

    /**
     * Increments the persistent flywheel speed offset by the given RPM delta
     * and updates the active target speed if the flywheel is running.
     *
     * @author superzokabear
     *
     * @param deltaSpeed the amount in RPM to increase the flywheel speed offset
     */
    public void inkFlywheelSpeed(double deltaSpeed) {
        speedOffset += deltaSpeed;
        updateTargetSpeed();
    }

    /**
     * Decrements the persistent flywheel speed offset by the given RPM delta
     * and updates the active target speed if the flywheel is running.
     *
     * @author superzokabear
     *
     * @param deltaSpeed the amount in RPM to decrease the flywheel speed offset
     */
    public void decFlywheelSpeed(double deltaSpeed) {
        speedOffset -= deltaSpeed;
        updateTargetSpeed();
    }

    /**
     * Resets the persistent flywheel speed offset to 0.0 RPM
     * and updates the active target speed if the flywheel is running.
     *
     * @author gbuckholtz
     */
    public void resetSpeedOffset() {
        speedOffset = 0.0;
        updateTargetSpeed();
    }

    /**
     * Recomputes the effective target flywheel speed from the base speed and persistent offset.
     * Keeps the flywheel stopped when the base speed is 0 RPM or less.
     *
     * @author superzokabear
     */
    private void updateTargetSpeed() {
        if (baseTargetSpeed <= 0.0) {
            targetSpeed = 0.0;
        } else {
            targetSpeed = Math.max(0.0, Math.min(MAXRPM, baseTargetSpeed + speedOffset));
        }
    }

    /**
     * Retrieves the current measured flywheel speed in RPM.
     *
     * @author superzokabear
     *
     * @return current measured flywheel speed in RPM
     */
    public double GetFlyWheelSpeed() {
        // Return current measured speed
        return leftCurrentSpeed;
    }

    /**
     * Retrieves the target flywheel speed in RPM.
     *
     * @author superzokabear
     *
     * @return target flywheel speed in RPM
     */
    public double GetFlyWheelTargetSpeed() {
        // Return target speed
        return targetSpeed;
    }
}