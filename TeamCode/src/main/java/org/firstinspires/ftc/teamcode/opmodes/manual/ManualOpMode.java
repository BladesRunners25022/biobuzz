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

        telemetry.addLine("Ready. Port 2 motor starts on Play.");
        robot.addMissingDevicesTelemetry(telemetry);
        telemetry.update();

        waitForStart();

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
        robot.addTelemetry(telemetry);
        telemetry.addLine();
        telemetry.addLine("LS btn: robot  RS btn: field  Back: reset heading");
        telemetry.addLine("B: shoot  LB: port 2  RB: port 3  A: stop");
        telemetry.addLine("Dpad: power  Y: full  X: reverse  RT: analog");
        telemetry.update();
    }
}
