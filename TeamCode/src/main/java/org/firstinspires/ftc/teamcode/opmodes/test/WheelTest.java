package org.firstinspires.ftc.teamcode.opmodes.test;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.util.CachingMotor;

/**
 * Spins one wheel at a time so you can check the wiring and directions.
 * Uses the same directions as Chassis, so each wheel should roll FORWARD.
 *
 * Hold on gamepad 1:
 *   Y = front left    B = front right
 *   X = back left     A = back right
 *
 * Wrong wheel moves  -> the port is wrong in the config.
 * Right wheel but rolls backward -> flip its direction in Chassis.java.
 */
@TeleOp(name = "Wheel Test", group = "Test")
public class WheelTest extends LinearOpMode {

    private static final double TEST_POWER = 0.3;

    @Override
    public void runOpMode() {
        CachingMotor frontLeft  = new CachingMotor(hardwareMap, HardwareNames.FRONT_LEFT,  DcMotorSimple.Direction.REVERSE);
        CachingMotor backLeft   = new CachingMotor(hardwareMap, HardwareNames.BACK_LEFT,   DcMotorSimple.Direction.REVERSE);
        CachingMotor frontRight = new CachingMotor(hardwareMap, HardwareNames.FRONT_RIGHT, DcMotorSimple.Direction.FORWARD);
        CachingMotor backRight  = new CachingMotor(hardwareMap, HardwareNames.BACK_RIGHT,  DcMotorSimple.Direction.FORWARD);

        while (opModeInInit()) {
            telemetry.addLine("Put the robot on a block (wheels off the ground), then press ▶.");
            telemetry.addLine("Hold Y=front left  B=front right  X=back left  A=back right");
            telemetry.addLine("Each wheel should roll FORWARD.");
            telemetry.update();
        }

        while (opModeIsActive()) {
            frontLeft.setPower(gamepad1.y ? TEST_POWER : 0);
            frontRight.setPower(gamepad1.b ? TEST_POWER : 0);
            backLeft.setPower(gamepad1.x ? TEST_POWER : 0);
            backRight.setPower(gamepad1.a ? TEST_POWER : 0);

            telemetry.addData("Y  frontLeft ", status(frontLeft, gamepad1.y));
            telemetry.addData("B  frontRight", status(frontRight, gamepad1.b));
            telemetry.addData("X  backLeft  ", status(backLeft, gamepad1.x));
            telemetry.addData("A  backRight ", status(backRight, gamepad1.a));
            telemetry.addLine();
            telemetry.addLine("Wrong wheel moves -> port wrong in config.");
            telemetry.addLine("Rolls backward -> flip direction in Chassis.java.");
            telemetry.update();
        }
    }

    private static String status(CachingMotor m, boolean pressed) {
        if (!m.isPresent()) return "MISSING from config";
        return pressed ? "SPINNING" : "-";
    }
}
