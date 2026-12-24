package org.firstinspires.ftc.teamcode.mechanisms;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * Mecanum drivetrain with an IMU and an explicit state machine.
 *
 * <p>States:
 * <ul>
 *   <li>{@link State#DISABLED} - stopped; motors have zero power and ignore drive input.</li>
 *   <li>{@link State#IDLE} - enabled, but the sticks are in the deadband.</li>
 *   <li>{@link State#ROBOT_RELATIVE} - default drive mode, relative to the robot.</li>
 *   <li>{@link State#FIELD_RELATIVE} - drive relative to the field, using the IMU yaw.</li>
 * </ul>
 *
 * <p>The precision inputs only change the speed limit. They do not change the state.
 * This class uses only the FTC SDK (RobotCore, Hardware and the IMU classes).
 */
public class drivetrain {

    /** Hardware map names. They must match the Robot Controller configuration. */
    public static final String FRONT_LEFT_MOTOR = "front_left_motor";
    public static final String FRONT_RIGHT_MOTOR = "front_right_motor";
    public static final String BACK_LEFT_MOTOR = "back_left_motor";
    public static final String BACK_RIGHT_MOTOR = "back_right_motor";
    public static final String IMU_NAME = "imu";

    /** Speed limits for the two precision modes. */
    public static final double PRECISION_SPEED = 0.5;
    public static final double SUPER_PRECISION_SPEED = 0.333;

    /** Stick values with a smaller magnitude than this are treated as zero. */
    public static final double STICK_DEADBAND = 0.05;

    public enum State {
        DISABLED,
        IDLE,
        ROBOT_RELATIVE,
        FIELD_RELATIVE
    }

    private final LinearOpMode myOpMode;

    private DcMotor frontLeftMotor = null;
    private DcMotor frontRightMotor = null;
    private DcMotor backLeftMotor = null;
    private DcMotor backRightMotor = null;
    private IMU imu = null;

    private State state = State.DISABLED;
    private double speedLimit = 0.0;
    private boolean initialized = false;

    public drivetrain(LinearOpMode opMode) {
        myOpMode = opMode;
    }

    /** Get all drivetrain hardware and put the state machine in IDLE. */
    public void init() {
        frontLeftMotor = myOpMode.hardwareMap.get(DcMotor.class, FRONT_LEFT_MOTOR);
        frontRightMotor = myOpMode.hardwareMap.get(DcMotor.class, FRONT_RIGHT_MOTOR);
        backLeftMotor = myOpMode.hardwareMap.get(DcMotor.class, BACK_LEFT_MOTOR);
        backRightMotor = myOpMode.hardwareMap.get(DcMotor.class, BACK_RIGHT_MOTOR);

        frontLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        frontRightMotor.setDirection(DcMotor.Direction.FORWARD);
        backLeftMotor.setDirection(DcMotor.Direction.REVERSE);
        backRightMotor.setDirection(DcMotor.Direction.FORWARD);

        frontLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        frontRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backLeftMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        backRightMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        imu = myOpMode.hardwareMap.get(IMU.class, IMU_NAME);
        RevHubOrientationOnRobot.LogoFacingDirection logoDirection =
                RevHubOrientationOnRobot.LogoFacingDirection.UP;
        RevHubOrientationOnRobot.UsbFacingDirection usbDirection =
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;
        RevHubOrientationOnRobot orientationOnRobot =
                new RevHubOrientationOnRobot(logoDirection, usbDirection);
        imu.initialize(new IMU.Parameters(orientationOnRobot));

        initialized = true;
        enterState(State.IDLE);
        myOpMode.telemetry.addData(">", "Drivetrain initialized");
        myOpMode.telemetry.update();
    }

    /**
     * Choose the next state from the driver inputs and apply the wheel powers.
     * Call this once each OpMode loop after {@link #init()}.
     *
     * @param forward       -1 (back) to +1 (forward)
     * @param right         -1 (left) to +1 (right)
     * @param rotate        -1 (turn left) to +1 (turn right)
     * @param fieldRelative hold to drive relative to the field
     * @param precision     hold to limit speed to {@link #PRECISION_SPEED}
     * @param superPrecision hold to limit speed to {@link #SUPER_PRECISION_SPEED}
     */
    public void update(double forward, double right, double rotate,
                       boolean fieldRelative, boolean precision, boolean superPrecision) {
        if (!initialized || state == State.DISABLED) {
            return;
        }

        forward = Range.clip(forward, -1.0, 1.0);
        right = Range.clip(right, -1.0, 1.0);
        rotate = Range.clip(rotate, -1.0, 1.0);

        boolean moving = Math.abs(forward) > STICK_DEADBAND
                || Math.abs(right) > STICK_DEADBAND
                || Math.abs(rotate) > STICK_DEADBAND;

        speedLimit = superPrecision ? SUPER_PRECISION_SPEED
                : precision ? PRECISION_SPEED : 1.0;

        enterState(nextState(state, moving, fieldRelative));

        if (state == State.IDLE) {
            applyWheelPowers(new double[]{0.0, 0.0, 0.0, 0.0});
            return;
        }

        if (Math.abs(forward) <= STICK_DEADBAND) {
            forward = 0.0;
        }
        if (Math.abs(right) <= STICK_DEADBAND) {
            right = 0.0;
        }
        if (Math.abs(rotate) <= STICK_DEADBAND) {
            rotate = 0.0;
        }

        if (state == State.FIELD_RELATIVE) {
            double yaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
            double[] rotated = toRobotRelative(forward, right, yaw);
            forward = rotated[0];
            right = rotated[1];
        }

        applyWheelPowers(wheelPowers(forward, right, rotate, speedLimit));
    }

    /**
     * Pure state transition table. Useful for tests and for reading the logic.
     * DISABLED never leaves DISABLED. IDLE needs stick input to start driving.
     */
    static State nextState(State current, boolean moving, boolean fieldRelative) {
        if (current == State.DISABLED) {
            return State.DISABLED;
        }
        if (!moving) {
            return State.IDLE;
        }
        return fieldRelative ? State.FIELD_RELATIVE : State.ROBOT_RELATIVE;
    }

    private void enterState(State next) {
        if (state == next) {
            return;
        }
        state = next;
        if (next == State.IDLE || next == State.DISABLED) {
            stopDriving();
        }
    }

    /** Reset yaw to zero at the robot's current heading. */
    public void resetYaw() {
        if (imu != null) {
            imu.resetYaw();
        }
    }

    /** Stop all drive motors. They will not move again until the OpMode ends. */
    public void stop() {
        state = State.DISABLED;
        speedLimit = 0.0;
        if (initialized) {
            stopDriving();
        }
    }

    /** Set all four wheel powers to zero. */
    public void stopDriving() {
        applyWheelPowers(new double[]{0.0, 0.0, 0.0, 0.0});
    }

    public State getState() {
        return state;
    }

    public double getSpeedLimit() {
        return speedLimit;
    }

    /** Add the drivetrain state and heading to the OpMode telemetry. */
    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Drive", "%s (speed %.2f)", state, speedLimit);
        if (initialized) {
            telemetry.addData("Yaw (deg)", "%.1f",
                    imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES));
        }
    }

    private void applyWheelPowers(double[] powers) {
        frontLeftMotor.setPower(powers[0]);
        frontRightMotor.setPower(powers[1]);
        backLeftMotor.setPower(powers[2]);
        backRightMotor.setPower(powers[3]);
    }

    /**
     * Mix forward, strafe and rotate into four wheel powers.
     * The result is scaled so no wheel is above {@code maxSpeed}.
     *
     * @return wheel powers in this order: front-left, front-right, back-left, back-right
     */
    public static double[] wheelPowers(double forward, double right, double rotate,
                                       double maxSpeed) {
        double frontLeft = forward + right + rotate;
        double frontRight = forward - right - rotate;
        double backLeft = forward - right + rotate;
        double backRight = forward + right - rotate;

        // Normalize by the largest raw power so the robot keeps its direction.
        double maxPower = 1.0;
        maxPower = Math.max(maxPower, Math.abs(frontLeft));
        maxPower = Math.max(maxPower, Math.abs(frontRight));
        maxPower = Math.max(maxPower, Math.abs(backLeft));
        maxPower = Math.max(maxPower, Math.abs(backRight));

        return new double[]{
                maxSpeed * frontLeft / maxPower,
                maxSpeed * frontRight / maxPower,
                maxSpeed * backLeft / maxPower,
                maxSpeed * backRight / maxPower
        };
    }

    /**
     * Rotate a field-relative stick vector into the robot's frame.
     *
     * @return {forward, right} relative to the robot
     */
    static double[] toRobotRelative(double forward, double right, double yawRadians) {
        double theta = Math.atan2(forward, right);
        double r = Math.hypot(right, forward);
        theta = AngleUnit.normalizeRadians(theta - yawRadians);
        return new double[]{r * Math.sin(theta), r * Math.cos(theta)};
    }
}
