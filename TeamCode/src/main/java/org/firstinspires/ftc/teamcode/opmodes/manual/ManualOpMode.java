package org.firstinspires.ftc.teamcode.opmodes.manual;

import com.bylazar.gamepad.PanelsGamepad;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystems.Chassis;

/**
 * Manual (driver-controlled) OpMode.
 *
 * Gamepad 1 is combined with the Panels virtual gamepad 1 (and gamepad 2 with
 * Panels gamepad 2), so the robot can also be driven from the Panels web UI.
 *
 * Gamepad 1 — driving:
 *   Left stick              : drive forward/back and strafe
 *   Right stick X           : turn
 *   Left stick button       : ROBOT-centric driving
 *   Right stick button      : FIELD-centric driving
 *   Back / Share            : reset heading (robot's current facing = "forward")
 *
 * Gamepad 1 — shooter:
 *   Right bumper            : flywheel on/off (starts OFF)
 *   B                       : transfer: push the balls in, closes by itself after
 *   Y                       : pollen pusher up / down
 *   D-pad up / down         : +/- 0.05 power
 *   D-pad right / left      : +/- 0.25 power
 *   X                       : reverse direction
 *   A                       : stop flywheel
 *   Right trigger (held)    : analog power override
 */
@TeleOp(name = "Manual OpMode", group = "Manual")
public class ManualOpMode extends LinearOpMode {

    private static final double FINE_STEP = 0.05;
    private static final double COARSE_STEP = 0.25;

    private Robot robot;

    // Physical gamepads merged with the Panels virtual gamepads, refreshed every loop.
    private Gamepad driver1 = new Gamepad();
    private Gamepad driver2 = new Gamepad();
    // driver1 from the previous loop, for "just pressed" detection. The combined
    // gamepad is a new object each loop, so the SDK's xWasPressed() can't be used.
    private Gamepad prev1 = new Gamepad();

    @Override
    public void runOpMode() {
        robot = new Robot(hardwareMap);

        // INIT screen: full instructions + live check that gamepad 1 is seen
        while (opModeInInit()) {
            updateGamepads();
            addDriveWarning();
            robot.addMissingDevicesTelemetry(telemetry);
            telemetry.addLine("Press ▶ to start. Flywheel starts OFF.");
            telemetry.addLine("Gamepad not responding? Hold START + A on it.");
            addGamepadTelemetry();
            telemetry.addLine();
            addInstructions();
            telemetry.update();
        }

        while (opModeIsActive()) {
            updateGamepads();
            robot.update(); // fresh sensor data first (heading for field-centric)
            handleDriveControls();
            handleShooterControls();
            updateTelemetry();
        }

        robot.stop();
    }

    /** Merge physical + Panels gamepads. Use driver1 / driver2 instead of gamepad1 / gamepad2. */
    private void updateGamepads() {
        prev1 = driver1;
        driver1 = PanelsGamepad.INSTANCE.getFirstManager().asCombinedFTCGamepad(gamepad1);
        driver2 = PanelsGamepad.INSTANCE.getSecondManager().asCombinedFTCGamepad(gamepad2);
    }

    /** True only on the loop where the button went from released to pressed. */
    private static boolean pressed(boolean now, boolean before) {
        return now && !before;
    }

    private void handleDriveControls() {
        if (pressed(driver1.left_stick_button, prev1.left_stick_button))  robot.chassis.setMode(Chassis.DriveMode.ROBOT_CENTRIC);
        if (pressed(driver1.right_stick_button, prev1.right_stick_button)) robot.chassis.setMode(Chassis.DriveMode.FIELD_CENTRIC);
        if (pressed(driver1.back, prev1.back))             robot.chassis.resetHeading();

        double forward = -driver1.left_stick_y; // stick Y is negative when pushed up
        double strafe  =  driver1.left_stick_x;
        double turn    =  driver1.right_stick_x;

        robot.chassis.drive(forward, strafe, turn);
    }

    private void handleShooterControls() {
        if (pressed(driver1.right_bumper, prev1.right_bumper)) robot.shooter.toggleFlywheel();
        if (pressed(driver1.b, prev1.b))           robot.shooter.feed();
        if (pressed(driver1.dpad_up, prev1.dpad_up))      robot.shooter.changePower(FINE_STEP);
        if (pressed(driver1.dpad_down, prev1.dpad_down))    robot.shooter.changePower(-FINE_STEP);
        if (pressed(driver1.dpad_right, prev1.dpad_right))   robot.shooter.changePower(COARSE_STEP);
        if (pressed(driver1.dpad_left, prev1.dpad_left))    robot.shooter.changePower(-COARSE_STEP);
        if (pressed(driver1.y, prev1.y))           robot.shooter.togglePollenPusher();
        if (pressed(driver1.x, prev1.x))           robot.shooter.toggleReversed();
        if (pressed(driver1.a, prev1.a))           robot.shooter.stopAll();

        robot.shooter.setOverridePower(driver1.right_trigger);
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
                -driver1.left_stick_y, driver1.left_stick_x, driver1.right_stick_x);
    }

    private void addInstructions() {
        telemetry.addLine("--- DRIVING ---");
        telemetry.addLine("Left stick: drive + strafe   Right stick: turn");
        telemetry.addLine("L-stick click: robot-centric");
        telemetry.addLine("R-stick click: field-centric");
        telemetry.addLine("Back/Share: reset heading (field-centric forward)");
        telemetry.addLine("--- SHOOTER ---");
        telemetry.addLine("RB: flywheel on/off   B: push balls in   Y: pollen pusher");
        telemetry.addLine("A: stop flywheel   X: reverse");
        telemetry.addLine("D-pad up/down: ±5%   right/left: ±25%   RT: analog");
    }
}
