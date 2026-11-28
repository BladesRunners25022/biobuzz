package org.firstinspires.ftc.teamcode.opmodes.manual;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystems.Chassis;

/**
 * Manual (driver-controlled) OpMode.
 *
 * Gamepad 1 — driving:
 *   Left stick              : drive forward/back and strafe
 *   Right stick X           : turn
 *   Left stick button       : ROBOT-centric driving
 *   Right stick button      : FIELD-centric driving
 *   Back / Share            : reset heading (robot's current facing = "forward")
 *
 * Gamepad 1 — shooter:
 *   B                       : shoot one ball
 *   Left bumper             : toggle port 2 motor (starts ON)
 *   Right bumper            : toggle port 3 motor
 *   D-pad up / down         : +/- 0.05 power
 *   D-pad right / left      : +/- 0.25 power
 *   Y                       : full power (1.0)
 *   X                       : reverse direction
 *   A                       : stop both motors
 *   Right trigger (held)    : analog power override
 */
@TeleOp(name = "Manual OpMode", group = "Manual")
public class ManualOpMode extends LinearOpMode {

    private static final double FINE_STEP = 0.05;
    private static final double COARSE_STEP = 0.25;

    private Robot robot;

    @Override
    public void runOpMode() {
        robot = new Robot(hardwareMap);

        // INIT screen: full instructions + live check that gamepad 1 is seen
        while (opModeInInit()) {
            addDriveWarning();
            robot.addMissingDevicesTelemetry(telemetry);
            telemetry.addLine("Press ▶ to start. Port 2 motor starts ON.");
            telemetry.addLine("Gamepad not responding? Hold START + A on it.");
            addGamepadTelemetry();
            telemetry.addLine();
            addInstructions();
            telemetry.update();
        }

        robot.shooter.setMotor2On(true);

        while (opModeIsActive()) {
            robot.update(); // fresh sensor data first (heading for field-centric)
            handleDriveControls();
            handleShooterControls();
            updateTelemetry();
        }

        robot.stop();
    }

    private void handleDriveControls() {
        if (gamepad1.leftStickButtonWasPressed())  robot.chassis.setMode(Chassis.DriveMode.ROBOT_CENTRIC);
        if (gamepad1.rightStickButtonWasPressed()) robot.chassis.setMode(Chassis.DriveMode.FIELD_CENTRIC);
        if (gamepad1.backWasPressed())             robot.chassis.resetHeading();

        double forward = -gamepad1.left_stick_y; // stick Y is negative when pushed up
        double strafe  =  gamepad1.left_stick_x;
        double turn    =  gamepad1.right_stick_x;

        robot.chassis.drive(forward, strafe, turn);
    }

    private void handleShooterControls() {
        if (gamepad1.bWasPressed())           robot.shooter.shoot();
        if (gamepad1.leftBumperWasPressed())  robot.shooter.toggleMotor2();
        if (gamepad1.rightBumperWasPressed()) robot.shooter.toggleMotor3();
        if (gamepad1.dpadUpWasPressed())      robot.shooter.changePower(FINE_STEP);
        if (gamepad1.dpadDownWasPressed())    robot.shooter.changePower(-FINE_STEP);
        if (gamepad1.dpadRightWasPressed())   robot.shooter.changePower(COARSE_STEP);
        if (gamepad1.dpadLeftWasPressed())    robot.shooter.changePower(-COARSE_STEP);
        if (gamepad1.yWasPressed())           robot.shooter.setPower(1.0);
        if (gamepad1.xWasPressed())           robot.shooter.toggleReversed();
        if (gamepad1.aWasPressed())           robot.shooter.stopAll();

        robot.shooter.setOverridePower(gamepad1.right_trigger);
    }

    private void updateTelemetry() {
        addDriveWarning();
        robot.addTelemetry(telemetry);
        addGamepadTelemetry();
        telemetry.addLine();
        addInstructions();
        telemetry.update();
    }

    /** Big warning when the drive motors are not in the active configuration. */
    private void addDriveWarning() {
        int wheels = robot.chassis.getWheelCount();
        if (wheels < 4) {
            telemetry.addLine("!!! ONLY " + wheels + "/4 DRIVE MOTORS FOUND !!!");
            telemetry.addLine("Activate config 'biobuzz' (⋮ > Configure Robot)");
            telemetry.addLine("or name motors frontLeft frontRight backLeft backRight");
        }
    }

    /** Live stick values: if these stay at 0 when you move the sticks, the gamepad isn't assigned. */
    private void addGamepadTelemetry() {
        telemetry.addData("Gamepad 1 sticks", "fwd %+.2f  strafe %+.2f  turn %+.2f",
                -gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
    }

    private void addInstructions() {
        telemetry.addLine("--- DRIVING ---");
        telemetry.addLine("Left stick: drive + strafe   Right stick: turn");
        telemetry.addLine("L-stick click: robot-centric");
        telemetry.addLine("R-stick click: field-centric");
        telemetry.addLine("Back/Share: reset heading (field-centric forward)");
        telemetry.addLine("--- SHOOTER ---");
        telemetry.addLine("B: shoot   LB: port 2 on/off   RB: port 3 on/off");
        telemetry.addLine("A: stop motors   Y: full power   X: reverse");
        telemetry.addLine("D-pad up/down: ±5%   right/left: ±25%   RT: analog");
    }
}
