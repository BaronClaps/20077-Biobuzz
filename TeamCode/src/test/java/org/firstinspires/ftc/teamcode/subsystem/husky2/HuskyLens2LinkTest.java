package org.firstinspires.ftc.teamcode.subsystem.husky2;

import static org.firstinspires.ftc.teamcode.subsystem.husky2.HuskyLens2Protocol.*;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertNotNull;
import static org.junit.Assert.assertNull;
import static org.junit.Assert.assertTrue;

import org.junit.Before;
import org.junit.Test;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;
import java.util.function.Function;
import java.util.function.ToLongFunction;

/**
 * Request/reply ordering against a fake camera whose replies become readable some ms after each write.
 * setUp cuts the timeouts to quick 30, slow 100 and result 40 ms, so the suite runs in about a second.
 * Run: gradlew :TeamCode:testDebugUnitTest
 */
public class HuskyLens2LinkTest {
    static final int TAG = 16;

    /** Fake camera. It replies to each write after {@code delay} ms, reads 32 bytes at a time, and idles with zero bytes. */
    static class Cam implements HuskyLens2Link.Bus {
        final ArrayDeque<long[]> due = new ArrayDeque<>(); // [readyAt, index into frames]
        final List<byte[]> frames = new ArrayList<>();
        final ArrayDeque<Byte> out = new ArrayDeque<>();
        Function<byte[], List<byte[]>> reply = w -> Collections.emptyList();
        ToLongFunction<byte[]> delay = w -> 0;
        boolean present = true;
        int writes = 0;

        @Override public synchronized void write(byte[] f) {
            writes++;
            if (!present) return;
            long at = System.currentTimeMillis() + delay.applyAsLong(f);
            for (byte[] r : reply.apply(f)) {
                frames.add(r);
                due.add(new long[]{at, frames.size() - 1});
            }
        }

        @Override public synchronized byte[] read() {
            long now = System.currentTimeMillis();
            while (!due.isEmpty() && due.peek()[0] <= now) for (byte b : frames.get((int) due.poll()[1])) out.add(b);
            byte[] r = new byte[32];
            for (int i = 0; i < 32 && !out.isEmpty(); i++) r[i] = out.poll();
            return r;
        }

        /** Frames already sitting on the camera before the next request. */
        void queued(byte[]... fs) { for (byte[] f : fs) for (byte b : f) out.add(b); }
    }

    Cam cam;
    HuskyLens2Link link;

    @Before
    public void setUp() {
        cam = new Cam();
        link = new HuskyLens2Link(cam);
        link.quickMs = 30;
        link.slowMs = 100;
        link.resultMs = 40;
    }

    static byte[] args(int ret, int v) {
        byte[] d = new byte[FIELDS];
        d[0] = 1;
        d[1] = (byte) ret;
        d[2] = (byte) v;
        return frame(RETURN_ARGS, 0, d);
    }

    static byte[] argsWithString(int v, int len) {
        byte[] d = new byte[FIELDS + 2 + len];
        d[0] = 1;
        d[2] = (byte) v;
        d[FIELDS] = (byte) len;
        Arrays.fill(d, FIELDS + 1, FIELDS + 1 + len, (byte) 'a');
        return frame(RETURN_ARGS, 0, d);
    }

    static byte[] info(int total, int blocks) {
        byte[] d = new byte[FIELDS];
        d[2] = (byte) total;
        d[6] = (byte) blocks;
        return frame(RETURN_INFO, TAG, d);
    }

    static byte[] block(int id, int x) {
        ByteBuffer b = ByteBuffer.allocate(FIELDS + 2).order(ByteOrder.LITTLE_ENDIAN);
        b.put((byte) id).put((byte) 0).putShort((short) x).putShort((short) 5).putShort((short) 10).putShort((short) 10).putFloat(0.9f);
        return frame(RETURN_BLOCK, TAG, b.array());
    }

    /** A result set of n blocks, all with the given id. */
    static List<byte[]> set(int id, int n) {
        List<byte[]> l = new ArrayList<>();
        l.add(info(n, n));
        for (int i = 0; i < n; i++) l.add(block(id, i));
        return l;
    }

    static byte[][] arr(List<byte[]> l) { return l.toArray(new byte[0][]); }

    @Test
    public void blocksSpanningReadsParse() {
        cam.reply = w -> Arrays.asList(info(3, 3), block(1, 100), block(2, 200), block(3, 300));
        Result r = link.result(TAG);
        assertNotNull(r);
        assertEquals(3, r.blocks.size());
        assertEquals(300, r.blocks.get(2).x);
    }

    @Test
    public void queuedStaleReplyIsNotTakenForLearn() {
        cam.reply = w -> Collections.singletonList(args(0, 4));
        cam.queued(args(0, 9));
        assertEquals(4, link.learn(TAG));
    }

    @Test
    public void longStaleFrameWithHeaderlessTailIsFullyDrained() {
        cam.reply = w -> Collections.singletonList(args(0, 4));
        cam.delay = w -> 5;
        cam.queued(argsWithString(7, 60), args(0, 9)); // the 60-char string makes a 32-byte read with no 0x55
        assertEquals(4, link.learn(TAG));
    }

    @Test
    public void manyQueuedStaleSetsAreDrained() {
        cam.reply = w -> set(1, 2);
        cam.queued(arr(set(8, 15)));
        cam.queued(arr(set(9, 15)));
        Result r = link.result(TAG);
        assertNotNull(r);
        assertEquals(2, r.blocks.size());
        assertEquals(1, r.blocks.get(0).id);
    }

    @Test
    public void lateReplyToTimedOutRequestIsNeverAnAnswer() {
        cam.reply = w -> w[2] == LEARN ? Collections.singletonList(args(0, 4)) : Collections.singletonList(args(0, 0));
        cam.delay = w -> w[2] == SET_ALGORITHM ? 120 : 30; // set times out at 100, its reply lands during learn
        assertFalse(link.setAlgorithm(TAG));
        assertEquals(4, link.learn(TAG));
    }

    @Test
    public void slowCameraGivesUnknownNeverAStaleScene() {
        int[] seq = {0};
        cam.reply = w -> set(++seq[0], 1);
        cam.delay = w -> 50; // slower than the 40 ms result timeout
        for (int k = 0; k < 6; k++) {
            Result r = link.result(TAG);
            if (r != null) assertEquals("call " + k + " returned an older scene", seq[0], r.blocks.get(0).id);
        }
        link.resultMs = 200; // the camera keeps up again, so results come back and they're current
        for (int k = 0; k < 3; k++) {
            Result r = link.result(TAG);
            assertNotNull(r);
            assertEquals(seq[0], r.blocks.get(0).id);
        }
    }

    @Test
    public void midResultInfoGivesNullNotAMix() {
        cam.reply = w -> Arrays.asList(info(2, 2), block(1, 1), info(1, 1), block(5, 5));
        assertNull(link.result(TAG));
    }

    @Test
    public void shortSetGivesNullAndNextCallIsClean() {
        cam.reply = w -> Arrays.asList(info(3, 3), block(1, 1));
        assertNull(link.result(TAG));
        cam.reply = w -> set(2, 2);
        Result r = link.result(TAG);
        assertNotNull(r);
        assertEquals(2, r.blocks.get(0).id);
    }

    @Test
    public void rejectedCommandIsFalse() {
        cam.reply = w -> Collections.singletonList(args(1, 0));
        assertFalse(link.setAlgorithm(TAG));
    }

    @Test
    public void learnIsSentOnce() {
        link.learn(TAG); // no reply, so it times out
        assertEquals(1, cam.writes);
    }

    @Test
    public void knockWorksAfterUnansweredBootKnocks() {
        cam.present = false; // still booting, so requests are never received
        for (int i = 0; i < 5; i++) assertFalse(link.knock());
        for (int i = 0; i < 3; i++) link.result(TAG); // these time out too, leaving a reply owed that never comes
        cam.present = true;
        cam.reply = w -> w[2] == KNOCK ? Collections.singletonList(args(0, 0)) : set(3, 1);
        assertTrue(link.knock());
        Result r = link.result(TAG);
        assertNotNull(r);
        assertEquals(3, r.blocks.get(0).id);
    }

    @Test
    public void lostReplyIsWrittenOffAndResultsComeBack() {
        link.lostMs = 100;
        cam.reply = w -> set(1, 1);
        cam.present = false;
        assertNull(link.result(TAG)); // this request is lost, so its owed reply never comes
        cam.present = true;
        Result r = null;
        for (int k = 0; k < 10 && r == null; k++) r = link.result(TAG);
        assertNotNull("one lost reply locked out every later result", r);
        assertEquals(1, r.blocks.get(0).id);
    }

    @Test
    public void nothingIsSentOnceTheDeadlineIsGone() {
        int[] writes = {0};
        HuskyLens2Link chatty = new HuskyLens2Link(new HuskyLens2Link.Bus() {
            @Override public void write(byte[] f) { writes[0]++; }
            @Override public byte[] read() { return Arrays.copyOf(block(1, 1), 32); }
        });
        chatty.slowMs = 50;
        assertEquals(0, chatty.learn(TAG)); // draining old frames uses up all 50 ms
        assertEquals("LEARN went out with no time left to hear the answer", 0, writes[0]);
    }

    @Test
    public void absentCameraIsBounded() {
        cam.present = false;
        long t = System.currentTimeMillis();
        assertNull(link.result(TAG));
        assertTrue(System.currentTimeMillis() - t < 40 + 30);
    }

    @Test
    public void interruptReturnsAtOnceEvenWhileCameraChatters() {
        HuskyLens2Link chatty = new HuskyLens2Link(new HuskyLens2Link.Bus() {
            @Override public void write(byte[] f) { }
            @Override public byte[] read() { return Arrays.copyOf(block(1, 1), 32); }
        });
        Thread.currentThread().interrupt();
        long t = System.currentTimeMillis();
        chatty.setAlgorithm(TAG); // default 5 s timeout
        boolean wasInterrupted = Thread.interrupted();
        assertTrue(wasInterrupted);
        assertTrue(System.currentTimeMillis() - t < 50);
    }
}
