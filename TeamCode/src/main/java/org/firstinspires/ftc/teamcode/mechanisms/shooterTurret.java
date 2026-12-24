package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Shooter and turret with an explicit flywheel state machine.
 *
 * <p>Hardware from the CAD: one 6000 RPM flywheel motor and three Torque Servos
 * (one turret servo and a mirrored pair of hood servos).
 *
 * <p>Flywheel states:
 * <ul>
 *   <li>{@link State#DISABLED} - motor is off; no input is accepted.</li>
 *   <li>{@link State#IDLE} - motor is off and ready to start.</li>
 *   <li>{@link State#SPINNING_UP} - the SDK velocity controller holds the target speed.</li>
 *   <li>{@link State#READY} - the flywheel has held the target speed long enough to fire.</li>
 *   <li>{@link State#FAULT} - spin-up timed out. Release spin-up, then try again.</li>
 * </ul>
 *
 * <p>The flywheel uses {@link DcMotorEx#setVelocity(double)}. That is the velocity
 * PID controller built into the FTC SDK, so no third-party library is needed.
 * This class uses only the FTC SDK (RobotCore and Hardware).
 */
public class shooterTurret {

    /** Hardware map names. They must match the Robot Controller configuration. */
    public static final String SHOOTER_MOTOR_NAME = "shooter_motor";
    public static final String TURRET_SERVO_NAME = "turret_servo";
    public static final String HOOD_LEFT_SERVO_NAME = "hood_left_servo";
    public static final String HOOD_RIGHT_SERVO_NAME = "hood_right_servo";

    /** Flip a direction constant if a motor or servo moves the wrong way. */
    public static final boolean SHOOTER_MOTOR_REVERSED = false;
    public static final boolean TURRET_SERVO_REVERSED = false;
    public static final boolean HOOD_LEFT_SERVO_REVERSED = false;
    public static final boolean HOOD_RIGHT_SERVO_REVERSED = true; // mirrored pair

    /** Encoder counts for one turn of the bare goBILDA 6000 RPM motor. */
    public static final double MOTOR_TICKS_PER_REV = 28.0;

    /*
     * Flywheel target. TARGET_RPM is measured at the motor shaft by the encoder.
     * Tune these values on the robot. The 6000 RPM motor has a tested free speed
     * of about 5400 RPM.
     */
    public static final double TARGET_RPM = 4000.0;
    public static final double RPM_TOLERANCE = 150.0;
    public static final double SPEED_SETTLE_SECONDS = 0.15;
    public static final double SPIN_UP_TIMEOUT_SECONDS = 3.0;

    /* Turret and hood servo limits. Tune these values on the robot. */
    public static final double TURRET_MIN = 0.10;
    public static final double TURRET_MAX = 0.90;
    public static final double TURRET_CENTER = 0.50;
    public static final double TURRET_STEP_PER_SEC = 0.40;

    public static final double HOOD_MIN = 0.20;
    public static final double HOOD_MAX = 0.80;
    public static final double HOOD_CENTER = 0.50;
    public static final double HOOD_STEP_PER_SEC = 0.40;

    /** Stick values with a smaller magnitude than this do not move the turret or hood. */
    public static final double AIM_DEADBAND = 0.10;

    public enum State {
        DISABLED,
        IDLE,
        SPINNING_UP,
        READY,
        FAULT
    }

    private final LinearOpMode myOpMode;

    private DcMotorEx shooterMotor = null;
    private Servo turretServo = null;
    private Servo hoodLeftServo = null;
    private Servo hoodRightServo = null;

    private State state = State.DISABLED;
    private boolean initialized = false;
    private boolean spinUpRequested = false;
    private boolean wasInSpeedBand = false;

    private double turretPosition = TURRET_CENTER;
    private double hoodPosition = HOOD_CENTER;

    private final ElapsedTime stateTimer = new ElapsedTime();
    private final ElapsedTime settleTimer = new ElapsedTime();
    private final ElapsedTime aimTimer = new ElapsedTime();

    public shooterTurret(LinearOpMode opMode) {
        myOpMode = opMode;
    }

    /** Get all shooter hardware and put the state machine in IDLE. */
    public void init() {
        shooterMotor = myOpMode.hardwareMap.get(DcMotorEx.class, SHOOTER_MOTOR_NAME);
        turretServo = myOpMode.hardwareMap.get(Servo.class, TURRET_SERVO_NAME);
        hoodLeftServo = myOpMode.hardwareMap.get(Servo.class, HOOD_LEFT_SERVO_NAME);
        hoodRightServo = myOpMode.hardwareMap.get(Servo.class, HOOD_RIGHT_SERVO_NAME);

        shooterMotor.setDirection(SHOOTER_MOTOR_REVERSED
                ? DcMotor.Direction.REVERSE : DcMotor.Direction.FORWARD);
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        turretServo.setDirection(TURRET_SERVO_REVERSED
                ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        hoodLeftServo.setDirection(HOOD_LEFT_SERVO_REVERSED
                ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);
        hoodRightServo.setDirection(HOOD_RIGHT_SERVO_REVERSED
                ? Servo.Direction.REVERSE : Servo.Direction.FORWARD);

        initialized = true;
        spinUpRequested = false;
        turretPosition = TURRET_CENTER;
        hoodPosition = HOOD_CENTER;
        stateTimer.reset();
        settleTimer.reset();
        aimTimer.reset();
        enterState(State.IDLE);
        applyServos();

        myOpMode.telemetry.addData(">", "Shooter and turret initialized");
        myOpMode.telemetry.update();
    }

    /** Ask the flywheel to spin up. The flywheel starts on the next update(). */
    public void requestSpinUp() {
        if (initialized && state != State.DISABLED) {
            spinUpRequested = true;
        }
    }

    /** Ask the flywheel to stop. It stops on the next update(). */
    public void requestStop() {
        spinUpRequested = false;
    }

    /**
     * Move the turret and hood from the operator stick inputs.
     *
     * @param turretInput -1 to +1; positive moves toward {@link #TURRET_MAX}
     * @param hoodInput   -1 to +1; positive moves toward {@link #HOOD_MAX}
     */
    public void aim(double turretInput, double hoodInput) {
        if (!initialized || state == State.DISABLED) {
            return;
        }

        // Limit dt so a slow loop cannot make the servos jump.
        double dt = Math.min(aimTimer.seconds(), 0.10);
        aimTimer.reset();

        if (Math.abs(turretInput) > AIM_DEADBAND) {
            turretPosition = Range.clip(
                    turretPosition + TURRET_STEP_PER_SEC * Range.clip(turretInput, -1.0, 1.0) * dt,
                    TURRET_MIN, TURRET_MAX);
        }
        if (Math.abs(hoodInput) > AIM_DEADBAND) {
            hoodPosition = Range.clip(
                    hoodPosition + HOOD_STEP_PER_SEC * Range.clip(hoodInput, -1.0, 1.0) * dt,
                    HOOD_MIN, HOOD_MAX);
        }
        applyServos();
    }

    /**
     * Run the flywheel state machine and apply all outputs.
     * Call this once each OpMode loop after {@link #init()}.
     */
    public void update() {
        if (!initialized || state == State.DISABLED) {
            return;
        }

        boolean atSpeed = false;
        if (state == State.SPINNING_UP) {
            if (isInSpeedBand()) {
                if (!wasInSpeedBand) {
                    settleTimer.reset();
                }
                wasInSpeedBand = true;
                atSpeed = settleTimer.seconds() >= SPEED_SETTLE_SECONDS;
            } else {
                wasInSpeedBand = false;
            }
        } else if (state == State.READY) {
            atSpeed = isInSpeedBand();
        }

        boolean timedOut = stateTimer.seconds() >= SPIN_UP_TIMEOUT_SECONDS;
        enterState(nextState(state, spinUpRequested, atSpeed, timedOut));
        applyMotor();
        applyServos();
    }

    /**
     * Pure flywheel state transition table.
     * FAULT needs the spin-up request to go away before a new try.
     */
    static State nextState(State current, boolean spinUpRequested, boolean atSpeed,
                           boolean timedOut) {
        if (current == State.DISABLED) {
            return State.DISABLED;
        }
        if (!spinUpRequested) {
            return State.IDLE;
        }
        switch (current) {
            case IDLE:
                return State.SPINNING_UP;
            case SPINNING_UP:
                if (atSpeed) {
                    return State.READY;
                }
                if (timedOut) {
                    return State.FAULT;
                }
                return State.SPINNING_UP;
            case READY:
                return atSpeed ? State.READY : State.SPINNING_UP;
            case FAULT:
                return State.FAULT;
            default:
                return State.IDLE;
        }
    }

    private void enterState(State next) {
        if (state == next) {
            return;
        }
        state = next;
        if (next == State.SPINNING_UP) {
            stateTimer.reset();
            settleTimer.reset();
            wasInSpeedBand = false;
        }
        applyMotor();
    }

    /** True when the flywheel is at the target speed and ready to feed. */
    public boolean isReady() {
        return state == State.READY;
    }

    public State getState() {
        return state;
    }

    /** Turn the flywheel off and disable the state machine. */
    public void stop() {
        spinUpRequested = false;
        state = State.DISABLED;
        if (initialized) {
            shooterMotor.setPower(0.0);
        }
    }

    /** Set the turret servo position, clipped to the safe limits. */
    public void setTurretPosition(double position) {
        turretPosition = Range.clip(position, TURRET_MIN, TURRET_MAX);
        applyServos();
    }

    /** Set both hood servo positions, clipped to the safe limits. */
    public void setHoodPosition(double position) {
        hoodPosition = Range.clip(position, HOOD_MIN, HOOD_MAX);
        applyServos();
    }

    public double getTurretPosition() {
        return turretPosition;
    }

    public double getHoodPosition() {
        return hoodPosition;
    }

    /** Target flywheel speed in encoder ticks per second. */
    public static double targetTicksPerSecond() {
        return TARGET_RPM * MOTOR_TICKS_PER_REV / 60.0;
    }

    /** Allowed speed error in encoder ticks per second. */
    public static double toleranceTicksPerSecond() {
        return RPM_TOLERANCE * MOTOR_TICKS_PER_REV / 60.0;
    }

    /** Flywheel speed in RPM, measured from the motor encoder. */
    public double getMeasuredRpm() {
        if (!initialized) {
            return 0.0;
        }
        return Math.abs(shooterMotor.getVelocity()) * 60.0 / MOTOR_TICKS_PER_REV;
    }

    /** Add the shooter state and servo positions to the OpMode telemetry. */
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Shooter", state);
        if (initialized) {
            telemetry.addData("Flywheel RPM", "%.0f / %.0f", getMeasuredRpm(), TARGET_RPM);
            telemetry.addData("Turret servo", "%.2f", turretPosition);
            telemetry.addData("Hood servos", "%.2f", hoodPosition);
        }
    }

    private boolean isInSpeedBand() {
        double error = Math.abs(Math.abs(shooterMotor.getVelocity()) - targetTicksPerSecond());
        return error <= toleranceTicksPerSecond();
    }

    private void applyMotor() {
        switch (state) {
            case SPINNING_UP:
            case READY:
                shooterMotor.setVelocity(targetTicksPerSecond());
                break;
            case DISABLED:
            case IDLE:
            case FAULT:
            default:
                shooterMotor.setPower(0.0);
                break;
        }
    }

    private void applyServos() {
        if (!initialized) {
            return;
        }
        turretServo.setPosition(turretPosition);
        hoodLeftServo.setPosition(hoodPosition);
        hoodRightServo.setPosition(hoodPosition);
    }
}
