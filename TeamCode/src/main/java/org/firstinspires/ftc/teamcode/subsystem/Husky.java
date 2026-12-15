package org.firstinspires.ftc.teamcode.subsystem;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.subsystem.husky2.HuskyLens2;
import org.firstinspires.ftc.teamcode.subsystem.husky2.HuskyLens2Link;
import org.firstinspires.ftc.teamcode.subsystem.husky2.HuskyLens2Protocol.Result;

/**
 * Tag count from the HUSKYLENS 2. Config: an I2C device of type "HuskyLens 2" named "husky".
 * A background thread talks to the camera, so a slow or dead camera never stalls the OpMode loop. Call tagsVisible()
 * or tipped() every loop. They return the latest reading at once. The thread starts on the first call and stops by
 * itself once nobody has asked for idleMs, so nothing keeps running after the OpMode ends.
 */
@Config
public class Husky {
    private static final int tags = HuskyLens2.Algorithm.TAG_RECOGNITION.id;
    public static long staleMs = 500; // a reading older than this counts as unknown
    public static long idleMs = 1000;
    public static long pollMs = 50; // the camera shares the hub with the drive motors, so don't hog it
    public static long retryMs = 2000; // a failed knock reads the bus nonstop for 0.9 s, so rest well before the next
    public static int reconnectMisses = 10;

    private static final class Reading {
        final int tags;
        final long at;

        Reading(int tags, long at) {
            this.tags = tags;
            this.at = at;
        }
    }

    private final HuskyLens2Link link;
    private volatile Reading last;
    private volatile long askedAt;
    private Thread poller;

    public Husky(HardwareMap hardwareMap) {
        this(hardwareMap.get(HuskyLens2.class, "husky").link);
    }

    Husky(HuskyLens2Link link) {
        this.link = link;
    }

    /** Tags the camera sees, or null when unknown, which covers booting, unplugged and not answering. */
    public Integer tagsVisible() {
        ask();
        Reading r = last;
        return r != null && now() - r.at <= staleMs ? r.tags : null;
    }

    /** True only when the camera answered and saw no tags. Unknown is never tipped, so a dropout can't look like one. */
    public boolean tipped() {
        Integer n = tagsVisible();
        return n != null && n == 0;
    }

    private synchronized void ask() {
        askedAt = now();
        if (poller != null && poller.isAlive()) return;
        poller = new Thread(this::poll, "husky");
        poller.setDaemon(true);
        poller.start();
    }

    private void poll() {
        boolean connected = false, algoSet = false;
        int misses = 0;
        try {
            while (now() - askedAt < idleMs) {
                boolean ok;
                if (!connected) ok = connected = link.knock(); // about 0.9 s per failed knock, but only this thread waits
                else if (!algoSet) ok = algoSet = link.setAlgorithm(tags);
                else {
                    Result r = link.result(tags);
                    ok = r != null;
                    if (ok) last = new Reading(r.blocks.size(), now());
                }
                if (ok) misses = 0;
                else if (++misses >= reconnectMisses) {
                    connected = algoSet = false; // the camera may have rebooted, so knock and set the algorithm again
                    misses = 0;
                }
                Thread.sleep(ok || algoSet ? pollMs : retryMs);
            }
        } catch (Throwable e) {
            // an exception escaping this thread would crash the whole app. Stop quietly, and the next call starts over
        }
    }

    private static long now() {
        return System.nanoTime() / 1_000_000;
    }
}
