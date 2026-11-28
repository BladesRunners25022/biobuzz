package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * A DcMotor that only sends a new power to the hub when it actually changes.
 *
 * Every setPower() is a round trip to the hub (~1-2 ms each), so with six motors
 * re-sending the same value every loop wastes a lot of loop time.
 */
public class CachingMotor {

    /** Changes smaller than this are not worth a hardware write. */
    private static final double TOLERANCE = 0.005;

    private final DcMotor motor;
    private double lastPower = Double.NaN; // NaN forces the first write

    public CachingMotor(HardwareMap hardwareMap, String name, DcMotorSimple.Direction direction) {
        motor = hardwareMap.get(DcMotor.class, name);
        motor.setDirection(direction);
        motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    public void setPower(double power) {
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
}
