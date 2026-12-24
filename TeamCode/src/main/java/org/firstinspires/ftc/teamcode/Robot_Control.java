package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.mechanisms.drivetrain;
import org.firstinspires.ftc.teamcode.mechanisms.intakeAndIndex;
import org.firstinspires.ftc.teamcode.mechanisms.shooterTurret;

/**
 * Main TeleOp for the Bensalem Ball Juggler.
 *
 * <p>Gamepad 1 (driver):
 * <ul>
 *   <li>Left stick: drive and strafe</li>
 *   <li>Right stick X: rotate</li>
 *   <li>A: reset IMU yaw</li>
 *   <li>Hold left bumper: field-relative drive</li>
 *   <li>Hold right bumper: precision mode (50% speed)</li>
 *   <li>Hold left trigger: super precision mode (33.3% speed)</li>
 * </ul>
 *
 * <p>Gamepad 2 (operator):
 * <ul>
 *   <li>Hold left trigger: intake</li>
 *   <li>Hold right trigger: feed balls (only while the flywheel is READY)</li>
 *   <li>Hold left bumper: reverse the intake to clear a jam</li>
 *   <li>Hold right bumper: spin up the flywheel</li>
 *   <li>Right stick X: turn the turret</li>
 *   <li>Left stick Y: move the hood up or down</li>
 * </ul>
 */
@TeleOp
public class Robot_Control extends LinearOpMode {

    private final drivetrain drivetrain = new drivetrain(this);
    private final intakeAndIndex intake = new intakeAndIndex(this);
    private final shooterTurret shooter = new shooterTurret(this);

    @Override
    public void runOpMode() {
        drivetrain.init();
        intake.init();
        shooter.init();

        telemetry.addLine("Waiting for start");
        telemetry.addLine("P1: sticks move/turn, LB field-relative, RB precision, LT slow");
        telemetry.addLine("P2: LT intake, RT feed, LB reverse, hold RB flywheel");
        telemetry.addLine("P2: right stick X turret, left stick Y hood");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Gamepad 1: drivetrain.
            if (gamepad1.a) {
                drivetrain.resetYaw();
            }
            drivetrain.update(
                    -gamepad1.left_stick_y,
                    gamepad1.left_stick_x,
                    gamepad1.right_stick_x,
                    gamepad1.left_bumper,
                    gamepad1.right_bumper,
                    gamepad1.left_trigger > 0.5);

            // Gamepad 2: flywheel, turret and hood.
            if (gamepad2.right_bumper) {
                shooter.requestSpinUp();
            } else {
                shooter.requestStop();
            }
            shooter.aim(gamepad2.right_stick_x, -gamepad2.left_stick_y);
            shooter.update();

            // Gamepad 2: intake and indexer. Feed only when the flywheel is ready.
            if (gamepad2.left_bumper) {
                intake.requestReverse();
            } else if (gamepad2.right_trigger > 0.5 && shooter.isReady()) {
                intake.requestFeed();
            } else if (gamepad2.left_trigger > 0.5) {
                intake.requestIntake();
            } else {
                intake.requestIdle();
            }
            intake.update();

            // Telemetry.
            drivetrain.addTelemetry(telemetry);
            intake.addTelemetry(telemetry);
            shooter.addTelemetry(telemetry);
            if (gamepad2.right_trigger > 0.5 && !shooter.isReady()) {
                telemetry.addData("Feed", "Wait for flywheel: %s", shooter.getState());
            }
            telemetry.update();
        }

        // Turn all mechanisms off when the OpMode ends.
        drivetrain.stop();
        intake.stop();
        shooter.stop();
    }
}
