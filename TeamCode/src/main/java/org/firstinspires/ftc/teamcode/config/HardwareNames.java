package org.firstinspires.ftc.teamcode.config;

/**
 * Every device name used in the code, in one place.
 * These must match the names in the Driver Station robot configuration exactly.
 */
public final class HardwareNames {

    private HardwareNames() {}

    // Chassis (mecanum)
    public static final String FRONT_LEFT  = "frontLeft";  // Control Hub port 2
    public static final String BACK_LEFT   = "backLeft";   // Control Hub port 3
    public static final String FRONT_RIGHT = "frontRight"; // Expansion Hub port 0
    public static final String BACK_RIGHT  = "backRight";  // Expansion Hub port 1
    public static final String IMU         = "imu";

    // Shooter
    public static final String FLYWHEEL = "flywheel"; // Control Hub motor port 0
    public static final String TRANSFER = "transfer"; // Control Hub servo port 0, pushes balls into the flywheel
    public static final String POLLEN_PUSHER = "pollenPusher"; // Expansion Hub servo port 0, up / down

    // Vision
    public static final String HUSKYLENS = "huskylens"; // Control Hub I2C bus 2
}
