package org.firstinspires.ftc.teamcode.Java.Teleop;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.FileWriter;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/*
 * Writes one line per volley to a file on the Robot Controller, so shots can be compared after a match:
 * /sdcard/FIRST/settings/volleys.csv (opens in Excel or Google Sheets). Written on another thread, so
 * the loop never waits for it. If it can't write, it just doesn't.
 */
class ShotLog {

    private static final String HEADER = "time,opmode,distance_in,target_tps,battery_v,pace,boost,balls\n";
    private final ExecutorService writer = Executors.newSingleThreadExecutor();

    void add(String line) {
        try {
            writer.execute(() -> write(line));
        } catch (RuntimeException e) {
            // already closed
        }
    }

    private static void write(String line) {
        try {
            File file = AppUtil.getInstance().getSettingsFile("volleys.csv");
            boolean isNew = !file.exists();
            try (FileWriter out = new FileWriter(file, true)) {
                out.write((isNew ? HEADER : "") + line + "\n");
            }
        } catch (Throwable e) {
            // no log is better than a crash
        }
    }

    void close() {
        writer.shutdown();
    }
}
