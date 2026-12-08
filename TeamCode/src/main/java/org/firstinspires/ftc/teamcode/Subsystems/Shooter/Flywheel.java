package org.firstinspires.ftc.teamcode.Subsystems.Shooter;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.RobotContainer;

/**
 * Subsystem controlling the dual-motor shooter flywheel mechanism.
 * Utilizes closed-loop PIF (Proportional-Integral-Feedforward) control to maintain target rotational speed in RPM.
 *
 * @author superzokabear
 */
@Config
public class Flywheel extends SubsystemBase {

    // Dual flywheel motor hardware references
    private final DcMotorEx flywheelMotorRight;
    private final DcMotorEx flywheelMotorLeft;

    // Conversion and physical limits constants
    private final double MAXRPM = 6000.0;
    private final double TICKSPStoRPM = (1.0 / 28.0) * 60.0;

    // Flywheel target and actual velocity
    public static double TargetSpeed;
    private double CurrentSpeedLeft;
    private double CurrentSpeedRight;


    // PIF Controller Gains
    private final double FsGain = 0.0;
    private final double FvGain = 1.0 * 0.00016667; //1.24 // Feedforward velocity gain (power/rpm) based on 1.0 / 6000 RPM
    public final double PGain = 0.0 * 0.00016667;   // 8.0 // Proportional gain (power/rpm)
    public final double IGain = 0.0000;             // 0.0002 // Integral gain

    // Integrated error
    private ElapsedTime timer;

    // PID state variables
    private double IErrorLeft;
    private double IErrorRight;

    // accurate speed measurement - for test
    private double CurrentSpeedLeftAccurate;
    private double CurrentSpeedRightAccurate;
    private double prevNano;
    private double PrevLeftPos;
    private double PrevRightPos;

    /**
     * Initializes the flywheel subsystem, configures motor directions, sets zero-power behavior
     * to float (coast), and zeroes controller state variables.
     *
     * @author superzokabear
     */
    public Flywheel() {
        // Retrieve flywheel motors from the active OpMode's hardware map
        flywheelMotorRight = RobotContainer.ActiveOpMode.hardwareMap.get(DcMotorEx.class, "rightShooterMotor");
        flywheelMotorLeft = RobotContainer.ActiveOpMode.hardwareMap.get(DcMotorEx.class, "leftShooterMotor");

        // Both motors are reversed for proper shooter rotation
        flywheelMotorLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        flywheelMotorRight.setDirection(DcMotorSimple.Direction.REVERSE);

        // Set motors to coast when unpowered
        flywheelMotorRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheelMotorLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        // Initially zero the motor power
        flywheelMotorRight.setPower(0.0);
        flywheelMotorLeft.setPower(0.0);

        // Initialize error accumulator and timer
        timer = new ElapsedTime();
        timer.reset();
        IErrorLeft = 0.0;
        IErrorRight = 0.0;

        // Target speed defaults to 0.0 RPM
        TargetSpeed = 0.0;

        prevNano = System.nanoTime();
        PrevLeftPos = flywheelMotorLeft.getCurrentPosition();
        PrevRightPos = flywheelMotorRight.getCurrentPosition();
    }

    /**
     * Method called periodically by the command scheduler to compute and apply the PIF velocity control loop.
     *
     * @author superzokabear
     */
    @Override
    public void periodic() {

        // temp - test code
        long currentnano = System.nanoTime();
        double dtnano = 0.000000001*(double)(currentnano - prevNano);
        prevNano = currentnano;

        int CurrentLeftPos = flywheelMotorLeft.getCurrentPosition();
        int CurrentRightPos  = flywheelMotorRight.getCurrentPosition();
        if (dtnano!=0.0) {
            CurrentSpeedLeftAccurate = TICKSPStoRPM * (CurrentLeftPos - PrevLeftPos) / dtnano;
            CurrentSpeedRightAccurate = TICKSPStoRPM * (CurrentRightPos - PrevRightPos) / dtnano;
        }
        PrevLeftPos = CurrentLeftPos;
        PrevRightPos = CurrentRightPos;
        // end test code


        // If robot is not in Auto or TeleOp, force flywheel motors off
        if (RobotContainer.GetCurrentMode() != RobotContainer.Modes.Auto &&
                RobotContainer.GetCurrentMode() != RobotContainer.Modes.TeleOp) {
            flywheelMotorRight.setPower(0.0);
            flywheelMotorLeft.setPower(0.0);
        } else {
            // Calculate current velocity in RPM from encoder ticks per second
            CurrentSpeedLeft = flywheelMotorLeft.getVelocity() * TICKSPStoRPM;
            CurrentSpeedRight = flywheelMotorRight.getVelocity() * TICKSPStoRPM;

            // Determine time elapsed since last loop cycle
            double dt = timer.seconds();
            timer.reset();

            // Calculate speed errors in RPM
            double SpeedErrorLeft = TargetSpeed - CurrentSpeedLeft;
            double SpeedErrorRight = TargetSpeed - CurrentSpeedRight;

            // Integrate speed error
            IErrorLeft += IGain * SpeedErrorLeft * 0.02;
            IErrorRight += IGain * SpeedErrorRight * 0.02;

            // Anti-windup protection to prevent overshoot
            if (SpeedErrorLeft < -50.0 && IErrorLeft > 0.0)
                IErrorLeft *= 0.90;
            if (SpeedErrorLeft > 50.0 && IErrorLeft < 0.0)
                IErrorLeft *= 0.90;
            if (SpeedErrorRight < -50.0 && IErrorRight > 0.0)
                IErrorRight *= 0.90;
            if (SpeedErrorRight > 50.0 && IErrorRight < 0.0)
                IErrorRight *= 0.90;

            // Clamp integrated error bounds
            if (IErrorLeft > 0.15) IErrorLeft = 0.15;
            if (IErrorLeft < -0.1) IErrorLeft = -0.1;
            if (IErrorRight > 0.15) IErrorRight = 0.15;
            if (IErrorRight < -0.1) IErrorRight = -0.1;

            // Compute PIF controller output power
            double NewPowerLeft = FsGain +                 // Static friction feedforward
                    FvGain * TargetSpeed +                 // Velocity feedforward
                    PGain * SpeedErrorLeft +               // Proportional feedback
                    IErrorLeft;                            // Integral feedback
            double NewPowerRight = FsGain +                 // Static friction feedforward
                    FvGain * TargetSpeed +                 // Velocity feedforward
                    PGain * SpeedErrorRight +               // Proportional feedback
                    IErrorRight;                            // Integral feedback

            // Only drive motor in positive direction, otherwise coast
            if (SpeedErrorLeft < -50.0)
                NewPowerLeft = 0.0;
            if (SpeedErrorRight < -50.0)
                NewPowerRight = 0.0;
            
            // set motor powers
            flywheelMotorRight.setPower(NewPowerLeft);
            flywheelMotorLeft.setPower(NewPowerRight);

            FtcDashboard dashboard = FtcDashboard.getInstance();
            Telemetry dashboardTelemetry = dashboard.getTelemetry();
            dashboardTelemetry.addData("Desired Flywheel Speed (RPM)", TargetSpeed);
            dashboardTelemetry.addData("Left Flywheel Speed (RPM)", CurrentSpeedLeft);
            dashboardTelemetry.addData("Right Flywheel Speed (RPM)", CurrentSpeedRight);
            dashboardTelemetry.addData("Left Flywheel Accurate (RPM)", CurrentSpeedLeftAccurate);
            dashboardTelemetry.addData("Right Flywheel Accurate (RPM)", CurrentSpeedRightAccurate);
            dashboardTelemetry.update();
        }
    }

    /**
     * Sets the desired target speed for the shooter flywheel in RPM.
     *
     * @author superzokabear
     *
     * @param RPM the desired flywheel speed in revolutions per minute
     */
    public void SetFlywheelSpeed(double RPM) {
        // Update commanded flywheel speed
        TargetSpeed = RPM;
    }

    /**
     * Retrieves the current measured flywheel speed in RPM.
     *
     * @author superzokabear
     *
     * @return current measured flywheel speed in RPM
     */
    public double GetFlyWheelSpeedLeft() {
        // Return current measured speed
        return CurrentSpeedLeft;
    }

    public double GetFlywheelSpeed() {
        // Return current measured speed
        return CurrentSpeedLeft;
    }

    /**
     * Retrieves the current measured flywheel speed in RPM.
     *
     * @author superzokabear
     *
     * @return current measured flywheel speed in RPM
     */
    public double GetFlyWheelSpeedRight() {
        // Return current measured speed
        return CurrentSpeedRight;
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
        return TargetSpeed;
    }

    public void inkFlywheelSpeed(double newSpeed){
        TargetSpeed=TargetSpeed+newSpeed;
    }
    public void decFlywheelSpeed(double newSpeed){
        TargetSpeed=TargetSpeed-newSpeed;
    }

}