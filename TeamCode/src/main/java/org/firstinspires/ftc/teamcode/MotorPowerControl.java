package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.Range;

/**
 * Runs the motors on port 2 and port 3, each switched on/off by its own button.
 *
 * Gamepad 1:
 *   Left bumper         : toggle port 2 motor on/off
 *   Right bumper        : toggle port 3 motor on/off
 *   D-pad up / down     : +/- 0.05 power per press
 *   D-pad right / left  : +/- 0.25 power per press
 *   Y                   : full speed (1.0)
 *   A                   : stop both motors
 *   X                   : reverse direction
 *   Right trigger (held): overrides with analog power 0..1 (release to go back)
 *
 * The power setting is shared by both motors. Current state is shown on the
 * Driver Station telemetry screen.
 *
 * In the robot configuration, name the motor on port 2 "motor2" and the
 * motor on port 3 "motor3".
 */
@TeleOp(name = "Motor Power Control", group = "Test")
public class MotorPowerControl extends LinearOpMode {

    private static final double FINE_STEP = 0.05;
    private static final double COARSE_STEP = 0.25;

    @Override
    public void runOpMode() {
        DcMotor motor2 = initMotor("motor2");
        DcMotor motor3 = initMotor("motor3");

        double power = 1.0;          // full speed by default
        boolean reversed = false;
        boolean run2 = false;
        boolean run3 = false;

        telemetry.addLine("Ready. LB = port 2, RB = port 3.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            // Edge-triggered buttons (true only on the frame the button is pressed)
            if (gamepad1.leftBumperWasPressed())  run2 = !run2;
            if (gamepad1.rightBumperWasPressed()) run3 = !run3;
            if (gamepad1.dpadUpWasPressed())      power += FINE_STEP;
            if (gamepad1.dpadDownWasPressed())    power -= FINE_STEP;
            if (gamepad1.dpadRightWasPressed())   power += COARSE_STEP;
            if (gamepad1.dpadLeftWasPressed())    power -= COARSE_STEP;
            if (gamepad1.yWasPressed())           power = 1.0;
            if (gamepad1.xWasPressed())           reversed = !reversed;
            if (gamepad1.aWasPressed()) {
                run2 = false;
                run3 = false;
            }

            power = Range.clip(power, 0.0, 1.0);

            // Holding the right trigger acts as a live analog slider
            boolean triggerActive = gamepad1.right_trigger > 0.05;
            double applied = triggerActive ? gamepad1.right_trigger : power;
            if (reversed) applied = -applied;

            motor2.setPower(run2 ? applied : 0.0);
            motor3.setPower(run3 ? applied : 0.0);

            telemetry.addData("Port 2", run2 ? "ON" : "off");
            telemetry.addData("Port 3", run3 ? "ON" : "off");
            telemetry.addData("Set power", "%.2f  (%d%%)", power, Math.round(power * 100));
            telemetry.addData("Applied power", "%.2f%s", applied, triggerActive ? "  [trigger]" : "");
            telemetry.addData("Direction", reversed ? "REVERSE" : "FORWARD");
            telemetry.addLine();
            telemetry.addLine("LB: port 2  RB: port 3  A: stop all");
            telemetry.addLine("Dpad Up/Down: ±5%   Dpad Right/Left: ±25%");
            telemetry.addLine("Y: full  X: reverse  RT: analog");
            telemetry.update();
        }

        motor2.setPower(0);
        motor3.setPower(0);
    }

    private DcMotor initMotor(String name) {
        DcMotor m = hardwareMap.get(DcMotor.class, name);
        m.setDirection(DcMotorSimple.Direction.FORWARD);
        m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        return m;
    }
}
//coucoucoucou.