package org.firstinspires.ftc.teamcode.config;

/**
 * Every device name used in the code, in one place.
 * These must match the names in the Driver Station robot configuration exactly.
 */
public final class HardwareNames {

    private HardwareNames() {}

    // Chassis (mecanum)
    public static final String FRONT_LEFT  = "frontLeft";
    public static final String FRONT_RIGHT = "frontRight";
    public static final String BACK_LEFT   = "backLeft";
    public static final String BACK_RIGHT  = "backRight";
    public static final String IMU         = "imu";

    // Shooter
    public static final String MOTOR_2  = "motor2";   // flywheel, port 2
    public static final String MOTOR_3  = "motor3";   // port 3
    public static final String TRANSFER = "transfer"; // servo that pushes balls in
}
