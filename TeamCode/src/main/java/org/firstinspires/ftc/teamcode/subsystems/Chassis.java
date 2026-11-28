package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.util.CachingMotor;

/**
 * Mecanum drivetrain with robot-centric and field-centric driving.
 */
public class Chassis {

    public enum DriveMode { ROBOT_CENTRIC, FIELD_CENTRIC }

    // ---- Tune these for your robot ----
    // How the Control Hub is mounted. If wrong, field-centric turns the wrong way.
    private static final RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO =
            RevHubOrientationOnRobot.LogoFacingDirection.UP;
    private static final RevHubOrientationOnRobot.UsbFacingDirection HUB_USB =
            RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;
    // Mecanum wheels strafe a bit slower than they drive forward; this compensates.
    private static final double STRAFE_CORRECTION = 1.1;

    private final CachingMotor frontLeft;
    private final CachingMotor frontRight;
    private final CachingMotor backLeft;
    private final CachingMotor backRight;
    private final IMU imu;

    private DriveMode mode = DriveMode.ROBOT_CENTRIC;
    private double heading = 0.0; // radians, refreshed in update() only when field-centric

    public Chassis(HardwareMap hardwareMap) {
        frontLeft  = new CachingMotor(hardwareMap, HardwareNames.FRONT_LEFT,  DcMotorSimple.Direction.REVERSE);
        backLeft   = new CachingMotor(hardwareMap, HardwareNames.BACK_LEFT,   DcMotorSimple.Direction.REVERSE);
        frontRight = new CachingMotor(hardwareMap, HardwareNames.FRONT_RIGHT, DcMotorSimple.Direction.FORWARD);
        backRight  = new CachingMotor(hardwareMap, HardwareNames.BACK_RIGHT,  DcMotorSimple.Direction.FORWARD);

        imu = hardwareMap.get(IMU.class, HardwareNames.IMU);
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(HUB_LOGO, HUB_USB)));
        imu.resetYaw();
    }

    /**
     * Reads sensors once per loop. The IMU is slow (I2C), so it is only read
     * when field-centric driving actually needs it.
     */
    public void update() {
        if (mode == DriveMode.FIELD_CENTRIC) {
            heading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        }
    }

    /**
     * Drives using the selected mode.
     *
     * @param forward +1 = forward
     * @param strafe  +1 = right
     * @param turn    +1 = clockwise
     */
    public void drive(double forward, double strafe, double turn) {
        if (mode == DriveMode.FIELD_CENTRIC) {
            driveFieldCentric(forward, strafe, turn);
        } else {
            driveRobotCentric(forward, strafe, turn);
        }
    }

    /** Stick directions are relative to the robot: forward is where the robot faces. */
    public void driveRobotCentric(double forward, double strafe, double turn) {
        strafe *= STRAFE_CORRECTION;

        // Scale down so no wheel is asked for more than 100%
        double denominator = Math.max(Math.abs(forward) + Math.abs(strafe) + Math.abs(turn), 1.0);

        frontLeft.setPower((forward + strafe + turn) / denominator);
        backLeft.setPower((forward - strafe + turn) / denominator);
        frontRight.setPower((forward - strafe - turn) / denominator);
        backRight.setPower((forward + strafe - turn) / denominator);
    }

    /** Stick directions are relative to the field: forward is away from the driver. */
    public void driveFieldCentric(double forward, double strafe, double turn) {
        // Rotate the joystick vector by the opposite of the robot's heading
        double cos = Math.cos(-heading);
        double sin = Math.sin(-heading);
        double rotStrafe  = strafe * cos - forward * sin;
        double rotForward = strafe * sin + forward * cos;

        driveRobotCentric(rotForward, rotStrafe, turn);
    }

    public void stop() {
        frontLeft.setPower(0);
        frontRight.setPower(0);
        backLeft.setPower(0);
        backRight.setPower(0);
    }

    public void setMode(DriveMode mode) {
        if (mode == DriveMode.FIELD_CENTRIC && this.mode != mode) {
            // Get a fresh heading right away instead of using a stale one
            heading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        }
        this.mode = mode;
    }

    public DriveMode getMode() {
        return mode;
    }

    /** Makes the direction the robot faces right now the new "forward" for field-centric. */
    public void resetHeading() {
        imu.resetYaw();
        heading = 0.0;
    }

    public void addTelemetry(Telemetry telemetry) {
        if (mode == DriveMode.FIELD_CENTRIC) {
            telemetry.addData("Drive", "FIELD-centric  (heading %.1f°)", Math.toDegrees(heading));
        } else {
            telemetry.addData("Drive", "ROBOT-centric");
        }
    }
}
