package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Intake and flower indexer with an explicit state machine.
 *
 * <p>Hardware from the CAD: two mirrored 6000 RPM motors and one Torque Servo
 * (the flower servo).
 *
 * <p>States:
 * <ul>
 *   <li>{@link State#DISABLED} - motors are off; the servo holds its last position.</li>
 *   <li>{@link State#IDLE} - motors are off; the flower is at the idle position.</li>
 *   <li>{@link State#INTAKING} - both motors pull balls in.</li>
 *   <li>{@link State#FEEDING} - both motors push balls toward the shooter.</li>
 *   <li>{@link State#REVERSING} - both motors push balls out to clear a jam.</li>
 * </ul>
 *
 * <p>This class uses only the FTC SDK (RobotCore and Hardware).
 */
public class intakeAndIndex {

    /** Hardware map names. They must match the Robot Controller configuration. */
    public static final String LEFT_MOTOR_NAME = "intake_left_motor";
    public static final String RIGHT_MOTOR_NAME = "intake_right_motor";
    public static final String FLOWER_SERVO_NAME = "flower_servo";

    /** Flip a direction constant if a motor or servo moves the wrong way. */
    public static final boolean LEFT_MOTOR_REVERSED = false;
    public static final boolean RIGHT_MOTOR_REVERSED = true;
    public static final boolean FLOWER_SERVO_REVERSED = false;

    public static final double INTAKE_POWER = 1.0;
    public static final double FEED_POWER = 1.0;
    public static final double REVERSE_POWER = 0.8;

    /*
     * Flower servo positions. 0.50 is the safe center position.
     * Tune these values on the robot before a match.
     */
    public static final double FLOWER_IDLE_POSITION = 0.50;
    public static final double FLOWER_INTAKE_POSITION = 0.50;
    public static final double FLOWER_FEED_POSITION = 0.60;
    public static final double FLOWER_REVERSE_POSITION = 0.50;

    public enum State {
        DISABLED,
        IDLE,
        INTAKING,
        FEEDING,
        REVERSING
    }

    /** Commands that the OpMode can send to the state machine. */
    public enum Command {
        IDLE,
        INTAKE,
        FEED,
        REVERSE,
        DISABLE
    }

    private final LinearOpMode myOpMode;

    private DcMotor leftMotor = null;
    private DcMotor rightMotor = null;
    private Servo flowerServo = null;

    private State state = State.DISABLED;
    private boolean initialized = false;

    public intakeAndIndex(LinearOpMode opMode) {
        myOpMode = opMode;
    }

    /** Get all intake hardware and put the state machine in IDLE. */
    public void init() {
        leftMotor = myOpMode.hardwareMap.get(DcMotor.class, LEFT_MOTOR_NAME);
        rightMotor = myOpMode.hardwareMap.get(DcMotor.class, RIGHT_MOTOR_NAME);
        flowerServo = myOpMode.hardwareMap.get(Servo.class, FLOWER_SERVO_NAME);

        leftMotor.setDirection(LEFT_MOTOR_REVERSED
                ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        rightMotor.setDirection(RIGHT_MOTOR_REVERSED
                ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);

        leftMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        rightMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        leftMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        flowerServo.setDirection(FLOWER_SERVO_REVERSED
                ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);

        initialized = true;
        enterState(State.IDLE);
        myOpMode.telemetry.addData(">", "Intake and indexer initialized");
        myOpMode.telemetry.update();
    }

    /** Hold the intake on. */
    public void requestIntake() {
        handleCommand(Command.INTAKE);
    }

    /** Feed balls from the indexer toward the shooter. */
    public void requestFeed() {
        handleCommand(Command.FEED);
    }

    /** Reverse the intake to clear a jam. */
    public void requestReverse() {
        handleCommand(Command.REVERSE);
    }

    /** Stop the motors and return the flower to its idle position. */
    public void requestIdle() {
        handleCommand(Command.IDLE);
    }

    /**
     * Pure state transition table. DISABLED never leaves DISABLED, so a stopped
     * OpMode cannot move a motor again.
     */
    static State nextState(State current, Command command) {
        if (current == State.DISABLED) {
            return State.DISABLED;
        }
        switch (command) {
            case INTAKE:
                return State.INTAKING;
            case FEED:
                return State.FEEDING;
            case REVERSE:
                return State.REVERSING;
            case DISABLE:
                return State.DISABLED;
            case IDLE:
            default:
                return State.IDLE;
        }
    }

    private void handleCommand(Command command) {
        if (!initialized) {
            return;
        }
        enterState(nextState(state, command));
    }

    private void enterState(State next) {
        if (state == next) {
            return;
        }
        state = next;
        applyState();
    }

    /** Re-send the outputs for the current state. Call this once each OpMode loop. */
    public void update() {
        applyState();
    }

    /** Turn the motors off and disable the state machine. */
    public void stop() {
        if (!initialized) {
            return;
        }
        state = State.DISABLED;
        leftMotor.setPower(0.0);
        rightMotor.setPower(0.0);
    }

    public State getState() {
        return state;
    }

    /** Add the intake state and outputs to the OpMode telemetry. */
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Intake", state);
        if (initialized) {
            telemetry.addData("Intake motors", "%.2f / %.2f",
                    leftMotor.getPower(), rightMotor.getPower());
            telemetry.addData("Flower servo", "%.2f", flowerServo.getPosition());
        }
    }

    private void applyState() {
        if (!initialized) {
            return;
        }
        switch (state) {
            case DISABLED:
                leftMotor.setPower(0.0);
                rightMotor.setPower(0.0);
                break;
            case IDLE:
                leftMotor.setPower(0.0);
                rightMotor.setPower(0.0);
                setFlowerPosition(FLOWER_IDLE_POSITION);
                break;
            case INTAKING:
                leftMotor.setPower(INTAKE_POWER);
                rightMotor.setPower(INTAKE_POWER);
                setFlowerPosition(FLOWER_INTAKE_POSITION);
                break;
            case FEEDING:
                leftMotor.setPower(FEED_POWER);
                rightMotor.setPower(FEED_POWER);
                setFlowerPosition(FLOWER_FEED_POSITION);
                break;
            case REVERSING:
                leftMotor.setPower(-REVERSE_POWER);
                rightMotor.setPower(-REVERSE_POWER);
                setFlowerPosition(FLOWER_REVERSE_POSITION);
                break;
            default:
                break;
        }
    }

    private void setFlowerPosition(double position) {
        flowerServo.setPosition(Range.clip(position, Servo.MIN_POSITION, Servo.MAX_POSITION));
    }
}
