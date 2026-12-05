package org.firstinspires.ftc.teamcode;

import android.text.TextUtils;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.Chassis;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

import java.util.ArrayList;
import java.util.List;

/**
 * The whole robot: creates every subsystem and runs them each loop.
 * OpModes (manual or autonomous) only talk to this class.
 */
public class Robot {

    public final Chassis chassis;
    public final Shooter shooter;

    private final List<LynxModule> hubs;
    private final List<String> missingDevices = new ArrayList<>();

    public Robot(HardwareMap hardwareMap) {
        // Bulk reads: all sensor/encoder values from a hub come back in one
        // command instead of one command per value. Cache is cleared in update().
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        chassis = new Chassis(hardwareMap);
        shooter = new Shooter(hardwareMap);

        chassis.addMissingDevices(missingDevices);
        shooter.addMissingDevices(missingDevices);
    }

    /** Names from HardwareNames that are not in the active robot configuration. */
    public List<String> getMissingDevices() {
        return missingDevices;
    }

    /** Adds a "not configured" line if anything is missing. */
    public void addMissingDevicesTelemetry(Telemetry telemetry) {
        if (!missingDevices.isEmpty()) {
            // TextUtils.join, not String.join: the Control Hub runs Android 7 (API 25)
            telemetry.addData("DISCONNECTED (not in config, skipped)", TextUtils.join(", ", missingDevices));
            telemetry.addLine("Everything else still runs (OK when testing without the robot).");
        }
    }

    /** Call once at the start of every loop, before reading any input. */
    public void update() {
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
        chassis.update();
        shooter.update();
    }

    public void stop() {
        chassis.stop();
        shooter.shutdown();
    }

    public void addTelemetry(Telemetry telemetry) {
        addMissingDevicesTelemetry(telemetry);
        chassis.addTelemetry(telemetry);
        telemetry.addLine();
        shooter.addTelemetry(telemetry);
    }
}
