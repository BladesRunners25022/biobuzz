package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.util.CachingMotor;

import java.util.List;

/**
 * Mecanum drivetrain with robot-centric and field-centric driving.
 * Any missing motor is skipped; without an IMU, field-centric is unavailable
 * and the chassis stays robot-centric.
 */
public class Chassis {

    public enum DriveMode { ROBOT_CENTRIC, FIELD_CENTRIC }

    // ---- Tune these for your robot ----
    // How the Control Hub is mounted. If wrong, field-centric turns the wrong way.
    private static final RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO =
            RevHubOrientationOnRobot.LogoFacingDirection.UP;
    private static final RevHubOrientationOnRobot.UsbFacingDirection HUB_USB =
            RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;
    // Motor directions: set so every wheel rolls FORWARD on positive power.
    // Check with the Wheel Test OpMode; if a wheel rolls backward, flip it here.
    // (Wheel Test uses these same values.)
    public static final DcMotorSimple.Direction FRONT_LEFT_DIR  = DcMotorSimple.Direction.REVERSE; // Control Hub 2
    public static final DcMotorSimple.Direction BACK_LEFT_DIR   = DcMotorSimple.Direction.FORWARD; // Control Hub 3
    public static final DcMotorSimple.Direction FRONT_RIGHT_DIR = DcMotorSimple.Direction.REVERSE; // Expansion Hub 0
    public static final DcMotorSimple.Direction BACK_RIGHT_DIR  = DcMotorSimple.Direction.REVERSE; // Expansion Hub 1
    // Mecanum wheels strafe a bit slower than they drive forward; this compensates.
    private static final double STRAFE_CORRECTION = 1.1;

    private final CachingMotor frontLeft;
    private final CachingMotor frontRight;
    private final CachingMotor backLeft;
    private final CachingMotor backRight;
    private final IMU imu; // null when missing or failed to start

    private DriveMode mode = DriveMode.ROBOT_CENTRIC;
    private double heading = 0.0; // radians, refreshed in update() only when field-centric

    public Chassis(HardwareMap hardwareMap) {
        frontLeft  = new CachingMotor(hardwareMap, HardwareNames.FRONT_LEFT,  FRONT_LEFT_DIR);
        backLeft   = new CachingMotor(hardwareMap, HardwareNames.BACK_LEFT,   BACK_LEFT_DIR);
        frontRight = new CachingMotor(hardwareMap, HardwareNames.FRONT_RIGHT, FRONT_RIGHT_DIR);
        backRight  = new CachingMotor(hardwareMap, HardwareNames.BACK_RIGHT,  BACK_RIGHT_DIR);

        imu = initImu(hardwareMap);
    }

    private static IMU initImu(HardwareMap hardwareMap) {
        IMU imu = hardwareMap.tryGet(IMU.class, HardwareNames.IMU);
        if (imu == null) return null;
        try {
            if (!imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(HUB_LOGO, HUB_USB)))) {
                return null;
            }
            imu.resetYaw();
            return imu;
        } catch (RuntimeException e) {
            return null; // wrong IMU type in the configuration, etc.
        }
    }

    public boolean hasImu() {
        return imu != null;
    }

    /**
     * Reads sensors once per loop. The IMU is slow (I2C), so it is only read
     * when field-centric driving actually needs it.
     */
    public void update() {
        if (mode == DriveMode.FIELD_CENTRIC) {
            heading = readHeading();
        }
    }

    private double readHeading() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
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

    /** Field-centric is ignored when there is no IMU. */
    public void setMode(DriveMode mode) {
        if (mode == DriveMode.FIELD_CENTRIC) {
            if (imu == null) return;
            if (this.mode != mode) heading = readHeading(); // fresh heading, not a stale one
        }
        this.mode = mode;
    }

    public DriveMode getMode() {
        return mode;
    }

    /** Makes the direction the robot faces right now the new "forward" for field-centric. */
    public void resetHeading() {
        if (imu == null) return;
        imu.resetYaw();
        heading = 0.0;
    }

    /** Number of the 4 drive motors found in the active configuration. */
    public int getWheelCount() {
        int n = 0;
        for (CachingMotor m : wheels()) if (m.isPresent()) n++;
        return n;
    }

    private CachingMotor[] wheels() {
        return new CachingMotor[] { frontLeft, frontRight, backLeft, backRight };
    }

    public void addMissingDevices(List<String> missing) {
        for (CachingMotor m : wheels()) {
            if (!m.isPresent()) missing.add(m.getName());
        }
        if (imu == null) missing.add(HardwareNames.IMU);
    }

    public void addTelemetry(Telemetry telemetry) {
        if (imu == null) {
            telemetry.addData("Drive", "ROBOT-centric  (no IMU: field-centric off)");
        } else if (mode == DriveMode.FIELD_CENTRIC) {
            telemetry.addData("Drive", "FIELD-centric  (heading %.1f°)", Math.toDegrees(heading));
        } else {
            telemetry.addData("Drive", "ROBOT-centric");
        }
        // Power the code is sending to each wheel. If these change with the sticks
        // but the wheels don't turn, the problem is wiring/ports, not the code.
        telemetry.addData("Wheels FL FR", "%s  %s", wheelText(frontLeft), wheelText(frontRight));
        telemetry.addData("Wheels BL BR", "%s  %s", wheelText(backLeft), wheelText(backRight));
    }

    private static String wheelText(CachingMotor m) {
        return m.isPresent() ? String.format("%+.2f", m.getPower()) : "DISCONNECTED";
    }
}
