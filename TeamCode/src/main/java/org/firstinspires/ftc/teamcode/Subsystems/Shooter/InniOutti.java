package org.firstinspires.ftc.teamcode.Subsystems.Shooter;

import com.arcrobotics.ftclib.command.SubsystemBase;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.teamcode.RobotContainer;

/**
 * Subsystem to tilt the shooter hood to the desired angle to control shot trajectory.
 * The hood is positioned for the selected ball color.
 *
 * @author superzokabear
 */
public class InniOutti extends SubsystemBase {

    private static final double POLLEN_GAP = 0.76;
    private static final double NECTAR_GAP = 0.0;

    public static final int YELLOW=1;
    public static final int RED=2;
    public static final int BLUE=3;
    public static final int NO_BALL=0;

    private final Servo inniOuttiServo;
    private final ColorSensor uptakeSensor;

    private int finalColour = NO_BALL;
    private boolean hasCommandedPosition;
    private double commandedPosition;

    /**
     * Initializes the shooter hood tilt subsystem, configures servo direction,
     * and sets default position to minimum angle.
     *
     * @author superzokabear
     */
    public InniOutti() {
        // Initializer
        inniOuttiServo = RobotContainer.ActiveOpMode.hardwareMap.get(Servo.class, "inniOuttiServo");
        inniOuttiServo.setDirection(Servo.Direction.FORWARD);

        uptakeSensor = RobotContainer.ActiveOpMode.hardwareMap.get(ColorSensor.class, "uptakeSensor");
        ((NormalizedColorSensor) uptakeSensor).setGain(1);

    }

    public int getBallColour() {
        int ballRedness;
        int ballBlueness;
        int ballGreenness;

        boolean present = ballPresent();

        ballRedness=uptakeSensor.red();
        ballBlueness=uptakeSensor.blue();
        ballGreenness=uptakeSensor.green();

        //Nothing: alpha=49, red=29, green=55, blue=65
        //Blue: alpha=159, red=59, green=121, blue=299
        //Yellow: alpha=129, red=112, green=180, blue=97
        //Red(ESTIMATION): alpha=159, red=140, green=150, blue=120

        if(present) {
            // see notes for new config when uptake sensor was moved on 12/6
            // refactored to relative colors
            if(ballGreenness >= ballBlueness && ballGreenness >= ballRedness) {  // when blue; blue= 4100; red is 525; green is 1200
                finalColour=YELLOW;
            } else {
                if(ballBlueness >= ballRedness) {  // when yellow; blue is 1300; red is 2400; green is 4000
                    finalColour=BLUE;
                } else {
                    finalColour=RED;
                }
            }
        } else {
            finalColour = NO_BALL;
        }

        RobotContainer.telemetrySubsystem.addData("Ball Present: ", present);
        RobotContainer.telemetrySubsystem.addData("Colour (0=No ball, 1=Yellow, 2=Red, 3=Blue): ", finalColour);
        return finalColour;
    }

    private boolean ballPresent() {
        return uptakeSensor.alpha() >= 250;
    }

    public boolean setBallColour(int colour) {
        double targetPosition;
        switch (colour) {
            case BLUE:
                targetPosition = NECTAR_GAP;
                break;
            case YELLOW:
                targetPosition = POLLEN_GAP;
                break;
            case RED:
                targetPosition = NECTAR_GAP;
                break;
            default:
                throw new IllegalArgumentException("Unsupported ball colour: " + colour);
        }

        boolean positionChanged = !hasCommandedPosition
                || Double.compare(commandedPosition, targetPosition) != 0;
        if (positionChanged) {
            inniOuttiServo.setPosition(targetPosition);
            commandedPosition = targetPosition;
            hasCommandedPosition = true;
        }
        return positionChanged;
    }
}
