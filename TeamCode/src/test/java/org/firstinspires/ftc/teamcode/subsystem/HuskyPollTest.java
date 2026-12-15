package org.firstinspires.ftc.teamcode.subsystem;

import static org.firstinspires.ftc.teamcode.subsystem.husky2.HuskyLens2Protocol.*;
import static org.junit.Assert.*;

import org.firstinspires.ftc.teamcode.subsystem.husky2.HuskyLens2Link;
import org.junit.Test;

import java.util.ArrayDeque;
import java.util.function.BooleanSupplier;

/** Husky against a fake camera: readings come from the background thread, and nothing ever blocks the caller. */
public class HuskyPollTest {
    /** Fake camera. It answers at once, sees {@code tags} tags, and says nothing while {@code present} is false. */
    static class Cam implements HuskyLens2Link.Bus {
        volatile boolean present = true;
        volatile int tags = 2;
        volatile int writes = 0;
        private final ArrayDeque<Byte> out = new ArrayDeque<>();

        @Override public synchronized void write(byte[] f) {
            writes++;
            if (!present) return;
            if ((f[2] & 0xFF) != GET_RESULT) {
                queue(frame(RETURN_ARGS, 0, new byte[FIELDS]));
                return;
            }
            byte[] info = new byte[FIELDS];
            info[2] = (byte) tags;
            info[6] = (byte) tags;
            queue(frame(RETURN_INFO, f[3], info));
            for (int i = 0; i < tags; i++) queue(frame(RETURN_BLOCK, f[3], new byte[FIELDS]));
        }

        @Override public synchronized byte[] read() {
            byte[] r = new byte[32];
            for (int i = 0; i < 32 && !out.isEmpty(); i++) r[i] = out.poll();
            return r;
        }

        private void queue(byte[] f) { for (byte b : f) out.add(b); }
    }

    final Cam cam = new Cam();
    final Husky husky = new Husky(new HuskyLens2Link(cam));

    /** Keeps asking, like an OpMode loop, until {@code done} or 3 s pass. */
    void loopUntil(BooleanSupplier done) throws InterruptedException {
        for (long end = System.nanoTime() + 3_000_000_000L; System.nanoTime() < end; Thread.sleep(10)) {
            if (done.getAsBoolean()) return;
        }
        fail("timed out");
    }

    @Test
    public void countsTagsAndTipsOnlyOnARealZero() throws InterruptedException {
        loopUntil(() -> husky.tagsVisible() != null);
        assertEquals(Integer.valueOf(2), husky.tagsVisible());
        assertFalse(husky.tipped());
        cam.tags = 0;
        loopUntil(husky::tipped);
    }

    @Test
    public void dropoutIsUnknownNotTipped() throws InterruptedException {
        cam.tags = 0;
        loopUntil(husky::tipped);
        cam.present = false;
        loopUntil(() -> husky.tagsVisible() == null);
        assertFalse(husky.tipped());
    }

    @Test
    public void deadCameraNeverBlocksTheCaller() {
        cam.present = false; // every knock now waits out its 3 x 300 ms tries on the poller thread
        long worst = 0;
        for (int i = 0; i < 100; i++) {
            long t = System.nanoTime();
            assertNull(husky.tagsVisible());
            assertFalse(husky.tipped());
            worst = Math.max(worst, System.nanoTime() - t);
        }
        assertTrue("a call blocked for " + worst / 1_000_000 + " ms", worst < 20_000_000L);
    }

    @Test
    public void pollerStopsOnceNobodyAsks() throws InterruptedException {
        loopUntil(() -> husky.tagsVisible() != null);
        Thread.sleep(Husky.idleMs + 500); // longer than the idle limit plus one camera call
        int writes = cam.writes;
        Thread.sleep(300);
        assertEquals("the poller kept talking to the camera after the OpMode stopped asking", writes, cam.writes);
    }
}
