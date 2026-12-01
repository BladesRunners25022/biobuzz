package org.firstinspires.ftc.teamcode.config;

/**
 * Every device name used in the code, in one place.
 * These must match the names in the Driver Station robot configuration exactly.
 */
public final class HardwareNames {

    private HardwareNames() {}

    // Chassis (mecanum) — all on the Control Hub
    public static final String BACK_LEFT   = "backLeft";   // port 0
    public static final String FRONT_LEFT  = "frontLeft";  // port 1
    public static final String BACK_RIGHT  = "backRight";  // port 2
    public static final String FRONT_RIGHT = "frontRight"; // port 3
    public static final String IMU         = "imu";

    // Shooter
    public static final String MOTOR_2  = "motor2";   // flywheel (not wired yet)
    public static final String MOTOR_3  = "motor3";   // (not wired yet)
    public static final String TRANSFER = "transfer"; // servo that pushes balls in
}
//coucou