package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * A DcMotor that:
 *  - only sends a new power to the hub when it actually changes (every
 *    setPower() is a ~1-2 ms round trip, so re-sending the same value wastes loop time)
 *  - is optional: if the name is not in the robot configuration, every call
 *    does nothing instead of crashing, so the rest of the robot still runs.
 */
public class CachingMotor {

    /** Changes smaller than this are not worth a hardware write. */
    private static final double TOLERANCE = 0.005;

    private final String name;
    private final DcMotor motor; // null when not in the configuration
    private double lastPower = Double.NaN; // NaN forces the first write

    public CachingMotor(HardwareMap hardwareMap, String name, DcMotorSimple.Direction direction) {
        this.name = name;
        motor = hardwareMap.tryGet(DcMotor.class, name);
        if (motor != null) {
            motor.setDirection(direction);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
    }

    public void setPower(double power) {
        if (motor == null) return;
        // Always send an exact 0 so the motor really stops
        boolean stopping = power == 0.0 && lastPower != 0.0;
        if (stopping || Double.isNaN(lastPower) || Math.abs(power - lastPower) > TOLERANCE) {
            motor.setPower(power);
            lastPower = power;
        }
    }

    public double getPower() {
        return Double.isNaN(lastPower) ? 0.0 : lastPower;
    }

    public boolean isPresent() {
        return motor != null;
    }

    public String getName() {
        return name;
    }
}
