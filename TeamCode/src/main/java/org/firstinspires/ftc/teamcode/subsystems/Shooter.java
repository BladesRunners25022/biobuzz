package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.util.CachingMotor;

import java.util.List;

/**
 * Shooter: port 2 motor (flywheel), port 3 motor, and the transfer servo that
 * pushes balls into the flywheel.
 *
 * Call {@link #update()} once every loop; it applies motor power and runs the
 * shot sequence without blocking the rest of the robot.
 * Any missing device is skipped; the rest keeps working.
 */
public class Shooter {

    // ---- Tune these for your mechanism ----
    private static final double TRANSFER_REST = 0.0;        // servo position when idle
    private static final double TRANSFER_PUSH = 0.5;        // servo position that pushes a ball in
    private static final double TRANSFER_PUSH_TIME = 0.4;   // seconds the servo stays pushed
    private static final double TRANSFER_RETURN_TIME = 0.3; // seconds to get back before the next shot
    private static final double SPIN_UP_TIME = 1.0;         // seconds to wait if the flywheel was off
    private static final double TRIGGER_DEADZONE = 0.05;

    private enum ShotState { IDLE, SPINNING_UP, PUSHING, RETURNING }

    private final CachingMotor motor2;
    private final CachingMotor motor3;
    private final Servo transfer; // null when not in the configuration
    private final ElapsedTime shotTimer = new ElapsedTime();

    private double power = 1.0;         // set power shared by both motors (0..1)
    private double overridePower = 0.0; // analog override from the trigger, 0 = none
    private boolean reversed = false;
    private boolean motor2On = false;
    private boolean motor3On = false;
    private ShotState shotState = ShotState.IDLE;

    public Shooter(HardwareMap hardwareMap) {
        motor2 = new CachingMotor(hardwareMap, HardwareNames.MOTOR_2, DcMotorSimple.Direction.FORWARD);
        motor3 = new CachingMotor(hardwareMap, HardwareNames.MOTOR_3, DcMotorSimple.Direction.FORWARD);
        transfer = hardwareMap.tryGet(Servo.class, HardwareNames.TRANSFER);
        setTransfer(TRANSFER_REST);
    }

    // ------------------------------------------------------------------ shooting

    /**
     * Fires one ball: turns the flywheel on and waits for spin-up if it was off,
     * pushes the ball in with the transfer, then brings the servo back.
     * Ignored while a shot is already in progress.
     */
    public void shoot() {
        if (isShooting()) return;

        if (motor2On) {
            startPush();
        } else {
            motor2On = true;
            setShotState(ShotState.SPINNING_UP);
        }
    }

    public boolean isShooting() {
        return shotState != ShotState.IDLE;
    }

    /** Runs the shot sequence and applies motor power. Call once per loop. */
    public void update() {
        double t = shotTimer.seconds();
        switch (shotState) {
            case SPINNING_UP:
                if (t >= SPIN_UP_TIME) startPush();
                break;
            case PUSHING:
                if (t >= TRANSFER_PUSH_TIME) {
                    setTransfer(TRANSFER_REST);
                    setShotState(ShotState.RETURNING);
                }
                break;
            case RETURNING:
                if (t >= TRANSFER_RETURN_TIME) setShotState(ShotState.IDLE);
                break;
            default:
                break;
        }

        double applied = getAppliedPower();
        motor2.setPower(motor2On ? applied : 0.0);
        motor3.setPower(motor3On ? applied : 0.0);
    }

    private void startPush() {
        setTransfer(TRANSFER_PUSH);
        setShotState(ShotState.PUSHING);
    }

    private void setTransfer(double position) {
        if (transfer != null) transfer.setPosition(position);
    }

    private void setShotState(ShotState state) {
        shotState = state;
        shotTimer.reset();
    }

    // ------------------------------------------------------------------ motors

    public void setMotor2On(boolean on) { motor2On = on; }
    public void toggleMotor2()          { motor2On = !motor2On; }
    public void toggleMotor3()          { motor3On = !motor3On; }
    public void toggleReversed()        { reversed = !reversed; }

    public void setPower(double power)    { this.power = Range.clip(power, 0.0, 1.0); }
    public void changePower(double delta) { setPower(power + delta); }

    /** Analog override (e.g. a trigger). Values inside the deadzone mean "no override". */
    public void setOverridePower(double value) {
        overridePower = value > TRIGGER_DEADZONE ? value : 0.0;
    }

    private double getAppliedPower() {
        double applied = overridePower > 0 ? overridePower : power;
        return reversed ? -applied : applied;
    }

    /** Stops both motors and cancels any shot in progress. */
    public void stopAll() {
        motor2On = false;
        motor3On = false;
        if (isShooting()) {
            setTransfer(TRANSFER_REST);
            shotState = ShotState.IDLE;
        }
    }

    /** Turns everything off immediately. Call when the OpMode ends. */
    public void shutdown() {
        stopAll();
        motor2.setPower(0);
        motor3.setPower(0);
    }

    // ------------------------------------------------------------------ telemetry

    public void addMissingDevices(List<String> missing) {
        if (!motor2.isPresent()) missing.add(motor2.getName());
        if (!motor3.isPresent()) missing.add(motor3.getName());
        if (transfer == null)    missing.add(HardwareNames.TRANSFER);
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Port 2 / Port 3", "%s / %s", motor2On ? "ON" : "off", motor3On ? "ON" : "off");
        telemetry.addData("Shot", shotState);
        telemetry.addData("Power", "set %.2f  applied %.2f%s%s",
                power, getAppliedPower(),
                overridePower > 0 ? "  [trigger]" : "",
                reversed ? "  [REVERSE]" : "");
    }
}
