package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.subsystems.Chassis;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;

import java.util.List;

/**
 * The whole robot: creates every subsystem and runs them each loop.
 * OpModes (manual or autonomous) only talk to this class.
 */
public class Robot {

    public final Chassis chassis;
    public final Shooter shooter;

    private final List<LynxModule> hubs;

    public Robot(HardwareMap hardwareMap) {
        // Bulk reads: all sensor/encoder values from a hub come back in one
        // command instead of one command per value. Cache is cleared in update().
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        }

        chassis = new Chassis(hardwareMap);
        shooter = new Shooter(hardwareMap);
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
        chassis.addTelemetry(telemetry);
        telemetry.addLine();
        shooter.addTelemetry(telemetry);
    }
}
