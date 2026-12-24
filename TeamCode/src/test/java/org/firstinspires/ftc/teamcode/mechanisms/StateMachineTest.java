package org.firstinspires.ftc.teamcode.mechanisms;

import org.junit.Test;

import static org.junit.Assert.assertEquals;

/**
 * Desktop tests for the pure state tables and drivetrain math.
 * They do not need a robot or a Robot Controller.
 */
public class StateMachineTest {

    private static final double EPSILON = 1.0e-9;

    @Test
    public void driveMixerMatchesReadmeExample() {
        double[] power = drivetrain.wheelPowers(0.50, 0.30, 0.20, 1.0);

        assertEquals(1.00, power[0], EPSILON); // front left
        assertEquals(0.00, power[1], EPSILON); // front right
        assertEquals(0.40, power[2], EPSILON); // back left
        assertEquals(0.60, power[3], EPSILON); // back right
    }

    @Test
    public void driveMixerAppliesPrecisionSpeed() {
        double[] power = drivetrain.wheelPowers(0.50, 0.30, 0.20, drivetrain.PRECISION_SPEED);

        assertEquals(0.50, power[0], EPSILON);
        assertEquals(0.00, power[1], EPSILON);
        assertEquals(0.20, power[2], EPSILON);
        assertEquals(0.30, power[3], EPSILON);
    }

    @Test
    public void driveMixerNormalizesFullScaleInput() {
        double[] power = drivetrain.wheelPowers(1.0, 1.0, 1.0, 1.0);

        assertEquals(1.0, power[0], EPSILON);
        assertEquals(-1.0 / 3.0, power[1], EPSILON);
        assertEquals(1.0 / 3.0, power[2], EPSILON);
        assertEquals(1.0 / 3.0, power[3], EPSILON);
    }

    @Test
    public void driveFieldVectorRotatesWithYaw() {
        double[] noTurn = drivetrain.toRobotRelative(1.0, 0.0, 0.0);
        assertEquals(1.0, noTurn[0], EPSILON);
        assertEquals(0.0, noTurn[1], EPSILON);

        // Facing left (yaw +90 degrees): field-forward becomes robot-right.
        double[] facingLeft = drivetrain.toRobotRelative(1.0, 0.0, Math.PI / 2.0);
        assertEquals(0.0, facingLeft[0], EPSILON);
        assertEquals(1.0, facingLeft[1], EPSILON);
    }

    @Test
    public void driveStateMachineTransitions() {
        assertEquals(drivetrain.State.DISABLED,
                drivetrain.nextState(drivetrain.State.DISABLED, true, true));
        assertEquals(drivetrain.State.IDLE,
                drivetrain.nextState(drivetrain.State.ROBOT_RELATIVE, false, true));
        assertEquals(drivetrain.State.ROBOT_RELATIVE,
                drivetrain.nextState(drivetrain.State.IDLE, true, false));
        assertEquals(drivetrain.State.FIELD_RELATIVE,
                drivetrain.nextState(drivetrain.State.IDLE, true, true));
        assertEquals(drivetrain.State.ROBOT_RELATIVE,
                drivetrain.nextState(drivetrain.State.FIELD_RELATIVE, true, false));
    }

    @Test
    public void intakeStateMachineTransitions() {
        assertEquals(intakeAndIndex.State.DISABLED,
                intakeAndIndex.nextState(intakeAndIndex.State.DISABLED,
                        intakeAndIndex.Command.INTAKE));
        assertEquals(intakeAndIndex.State.INTAKING,
                intakeAndIndex.nextState(intakeAndIndex.State.IDLE,
                        intakeAndIndex.Command.INTAKE));
        assertEquals(intakeAndIndex.State.FEEDING,
                intakeAndIndex.nextState(intakeAndIndex.State.INTAKING,
                        intakeAndIndex.Command.FEED));
        assertEquals(intakeAndIndex.State.REVERSING,
                intakeAndIndex.nextState(intakeAndIndex.State.FEEDING,
                        intakeAndIndex.Command.REVERSE));
        assertEquals(intakeAndIndex.State.IDLE,
                intakeAndIndex.nextState(intakeAndIndex.State.REVERSING,
                        intakeAndIndex.Command.IDLE));
        assertEquals(intakeAndIndex.State.DISABLED,
                intakeAndIndex.nextState(intakeAndIndex.State.INTAKING,
                        intakeAndIndex.Command.DISABLE));
    }

    @Test
    public void shooterStateMachineTransitions() {
        assertEquals(shooterTurret.State.DISABLED,
                shooterTurret.nextState(shooterTurret.State.DISABLED, true, true, false));
        assertEquals(shooterTurret.State.IDLE,
                shooterTurret.nextState(shooterTurret.State.READY, false, true, false));
        assertEquals(shooterTurret.State.SPINNING_UP,
                shooterTurret.nextState(shooterTurret.State.IDLE, true, false, false));
        assertEquals(shooterTurret.State.SPINNING_UP,
                shooterTurret.nextState(shooterTurret.State.SPINNING_UP, true, false, false));
        assertEquals(shooterTurret.State.READY,
                shooterTurret.nextState(shooterTurret.State.SPINNING_UP, true, true, false));
        assertEquals(shooterTurret.State.FAULT,
                shooterTurret.nextState(shooterTurret.State.SPINNING_UP, true, false, true));
        // FAULT holds until the operator releases spin-up.
        assertEquals(shooterTurret.State.FAULT,
                shooterTurret.nextState(shooterTurret.State.FAULT, true, true, false));
        assertEquals(shooterTurret.State.IDLE,
                shooterTurret.nextState(shooterTurret.State.FAULT, false, true, false));
        // A drop in speed sends READY back to SPINNING_UP.
        assertEquals(shooterTurret.State.SPINNING_UP,
                shooterTurret.nextState(shooterTurret.State.READY, true, false, false));
    }
}
