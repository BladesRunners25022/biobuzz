package org.firstinspires.ftc.teamcode.subsystems;

import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.config.HardwareNames;
import org.firstinspires.ftc.teamcode.config.ShooterConfig;
import org.firstinspires.ftc.teamcode.util.CachingMotor;

import java.util.List;

/**
 * Shooter: the flywheel motor and two servos.
 *  - flywheel (Control Hub motor 0): on / off
 *  - transfer (Control Hub servo 0): opens to push the balls into the flywheel,
 *    stays open until they have all gone past, then closes by itself
 *  - pollenPusher (Expansion Hub servo 0): up / down toggle
 *
 * Positions and timings live in {@link ShooterConfig} (editable live from Panels).
 *
 * Call {@link #update()} once every loop; it applies the motor power and servo
 * positions and runs the transfer timing without blocking the rest of the robot.
 * Any missing device is skipped; the rest keeps working.
 */
public class Shooter {

    // ---- Tune for your mechanism ----
    private static final DcMotorSimple.Direction FLYWHEEL_DIRECTION = DcMotorSimple.Direction.FORWARD;
    private static final double TRIGGER_DEADZONE = 0.05;

    private enum TransferState { CLOSED, OPEN, RETURNING }

    private final CachingMotor flywheel;
    private final Servo transfer; // null when not in the configuration
    private final Servo pollenPusher; // null when not in the configuration
    private final ElapsedTime transferTimer = new ElapsedTime();

    private double power = ShooterConfig.FLYWHEEL_POWER; // set flywheel power (0..1)
    private double overridePower = 0.0; // analog override from the trigger, 0 = none
    private boolean reversed = false;
    private boolean flywheelOn = false;
    private boolean pollenPusherUp = false;
    private TransferState transferState = TransferState.CLOSED;

    // Last position sent to each servo: only send when it changes (each write costs loop time)
    private double transferSent = Double.NaN;
    private double pollenPusherSent = Double.NaN;

    public Shooter(HardwareMap hardwareMap) {
        flywheel = new CachingMotor(hardwareMap, HardwareNames.FLYWHEEL, FLYWHEEL_DIRECTION);
        transfer = hardwareMap.tryGet(Servo.class, HardwareNames.TRANSFER);
        pollenPusher = hardwareMap.tryGet(Servo.class, HardwareNames.POLLEN_PUSHER);
        applyServos(); // move both servos to their start positions (closed / down)
    }

    /** Runs the transfer timing and applies motor power and servo positions. Call once per loop. */
    public void update() {
        double t = transferTimer.seconds();
        switch (transferState) {
            case OPEN:
                if (t >= ShooterConfig.TRANSFER_OPEN_TIME) setTransferState(TransferState.RETURNING);
                break;
            case RETURNING:
                if (t >= ShooterConfig.TRANSFER_RETURN_TIME) setTransferState(TransferState.CLOSED);
                break;
            default:
                break;
        }

        flywheel.setPower(flywheelOn ? getAppliedPower() : 0.0);
        applyServos();
    }

    /**
     * Sends the servo positions. They are re-read from ShooterConfig every loop,
     * so a value changed in Panels moves the servo right away.
     */
    private void applyServos() {
        double transferTarget = transferState == TransferState.OPEN
                ? ShooterConfig.TRANSFER_OPEN : ShooterConfig.TRANSFER_CLOSED;
        double pollenPusherTarget = pollenPusherUp ? ShooterConfig.POLLEN_PUSHER_UP : ShooterConfig.POLLEN_PUSHER_DOWN;

        if (transfer != null && transferTarget != transferSent) {
            transfer.setPosition(transferTarget);
            transferSent = transferTarget;
        }
        if (pollenPusher != null && pollenPusherTarget != pollenPusherSent) {
            pollenPusher.setPosition(pollenPusherTarget);
            pollenPusherSent = pollenPusherTarget;
        }
    }

    // ------------------------------------------------------------------ transfer

    /**
     * Opens the transfer to push the balls into the flywheel. It stays open for
     * TRANSFER_OPEN_TIME so every ball gets past, then closes by itself.
     * Ignored while the transfer is already open or returning.
     */
    public void feed() {
        if (isFeeding()) return;
        setTransferState(TransferState.OPEN);
    }

    public boolean isFeeding() {
        return transferState != TransferState.CLOSED;
    }

    private void setTransferState(TransferState state) {
        transferState = state;
        transferTimer.reset();
    }

    // ------------------------------------------------------------------ pollen pusher

    /** Up if it was down, down if it was up. */
    public void togglePollenPusher()     { pollenPusherUp = !pollenPusherUp; }
    public boolean isPollenPusherUp()    { return pollenPusherUp; }

    // ------------------------------------------------------------------ flywheel

    public void setFlywheelOn(boolean on) { flywheelOn = on; }
    public void toggleFlywheel()          { flywheelOn = !flywheelOn; }
    public boolean isFlywheelOn()         { return flywheelOn; }
    public void toggleReversed()          { reversed = !reversed; }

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

    /** Stops the flywheel and closes the transfer. The pollen pusher stays where it is. */
    public void stopAll() {
        flywheelOn = false;
        transferState = TransferState.CLOSED;
    }

    /** Turns everything off immediately. Call when the OpMode ends. */
    public void shutdown() {
        stopAll();
        flywheel.setPower(0);
        applyServos();
    }

    // ------------------------------------------------------------------ telemetry

    public void addMissingDevices(List<String> missing) {
        if (!flywheel.isPresent()) missing.add(flywheel.getName());
        if (transfer == null)      missing.add(HardwareNames.TRANSFER);
        if (pollenPusher == null)          missing.add(HardwareNames.POLLEN_PUSHER);
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Flywheel", flywheelOn ? "ON" : "off");
        telemetry.addData("Power", "set %.2f  applied %.2f%s%s",
                power, getAppliedPower(),
                overridePower > 0 ? "  [trigger]" : "",
                reversed ? "  [REVERSE]" : "");
        telemetry.addData("Transfer", transferText());
        telemetry.addData("Pollen pusher", pollenPusherUp ? "UP" : "down");
    }

    private String transferText() {
        switch (transferState) {
            case OPEN:
                return String.format("OPEN (closes in %.1f s)",
                        Math.max(0, ShooterConfig.TRANSFER_OPEN_TIME - transferTimer.seconds()));
            case RETURNING:
                return "closing";
            default:
                return "closed";
        }
    }
}
