package org.firstinspires.ftc.teamcode.subsystem.husky2;

import static org.firstinspires.ftc.teamcode.subsystem.husky2.HuskyLens2Protocol.*;

/**
 * Request/reply logic for the HUSKYLENS 2 over any byte bus. It's pure Java, so PC tests can drive it with a fake camera.
 * HuskyLens2 connects it to the hub's I2C.
 *
 * Replies carry no request tag, so a late reply could pass for the answer to a newer request. Three guards stop that.
 * Before each request, drain() reads and discards whatever the camera already has queued. A request that times out
 * leaves its reply owed, and route() throws that reply away when it shows up. While a reply is owed, no new request
 * goes out, so at most one is ever in flight. An owed reply that hasn't come within lostMs counts as lost, so one
 * dropped transaction costs about lostMs of null results instead of the camera for the rest of the match.
 * All of this assumes the camera answers in order.
 */
public final class HuskyLens2Link {
    /** One bus transaction each. write sends a whole frame. read returns a fixed-size chunk, all idle bytes if nothing is queued. */
    public interface Bus {
        void write(byte[] frame);
        byte[] read();
    }

    static final int MAX_RESULTS = 64; // sanity cap on the counts in RETURN_INFO
    private static final byte[] ABORT = new byte[0];

    public volatile long quickMs = 300; // knock. The camera answers fast once booted, and init shouldn't stall
    public volatile long slowMs = 5000; // commands that may load a model; DFRobot's Arduino library also waits 5 s
    public volatile long resultMs = 300; // one whole getResult call
    public volatile long lostMs = 1000; // how long after a timeout to give up on its reply. Needs a hardware check

    private final Bus bus;
    private final Parser parser = new Parser();
    private byte[] chunk = new byte[0];
    private int pos = 0;
    private boolean owed = false; // the last request timed out, so its reply is discarded if it arrives
    private long owedUntil = 0; // after this, the owed reply counts as lost
    private int skip = 0; // block/arrow frames still to come from a RETURN_INFO being discarded

    public HuskyLens2Link(Bus bus) {
        this.bus = bus;
    }

    /** Handshake, up to 3 tries. Any RETURN_ARGS proves the camera is up, so this also clears an owed reply. */
    public synchronized boolean knock() {
        owed = false; // knocks sent while the camera booted were never received, so nothing is really owed
        skip = 0;
        for (int i = 0; i < 3; i++) {
            long deadline = now() + quickMs;
            drain(deadline);
            if (Thread.currentThread().isInterrupted()) return false;
            bus.write(frame(KNOCK, 0, oneByte(1))); // 1 = host has large RAM
            byte[] f = await(RETURN_ARGS, deadline);
            if (f != null && f != ABORT) return ok(f);
        }
        return false;
    }

    public synchronized boolean setAlgorithm(int algo) {
        return ok(command(frame(SET_ALGORITHM, 0, oneByte(algo)), RETURN_ARGS, now() + slowMs));
    }

    /** Returns the learned ID, or 0. Sent only once, because a retry could learn twice. */
    public synchronized int learn(int algo) {
        byte[] r = command(frame(LEARN, algo, new byte[0]), RETURN_ARGS, now() + slowMs);
        return ok(r) ? arg0(r) : 0;
    }

    public synchronized boolean forget(int algo) {
        return ok(command(frame(FORGET, algo, new byte[0]), RETURN_ARGS, now() + slowMs));
    }

    /** Null when the camera didn't answer in resultMs. That means "unknown", not "nothing seen". Never retried, so sets can't mix. */
    public synchronized Result result(int algo) {
        long deadline = now() + resultMs;
        byte[] info = command(frame(GET_RESULT, algo, new byte[0]), RETURN_INFO, deadline);
        if (info == null) return null;
        int total = s16(info, 2), blocks = s16(info, 6);
        if (blocks < 0 || total < blocks || total > MAX_RESULTS) return null;
        Result result = new Result(u8(info, 0));
        for (int i = 0; i < total; i++) {
            byte[] f = await(i < blocks ? RETURN_BLOCK : RETURN_ARROW, deadline);
            if (f == ABORT) return null;
            if (f == null) {
                skip = total - i; // the rest of this set may still arrive, so throw it away
                return null;
            }
            if (i < blocks) result.blocks.add(new Block(f));
            else result.arrows.add(new Arrow(f));
        }
        return result;
    }

    private byte[] command(byte[] request, int reply, long deadline) {
        drain(deadline);
        if (!settle(deadline)) return null; // an older reply is still due, and sending now could pair it with this request
        if (Thread.currentThread().isInterrupted()) return null; // the OpMode stopped, so don't send LEARN or FORGET
        bus.write(request);
        byte[] f = await(reply, deadline);
        if (f == null) { // timed out, but its reply may still arrive
            owed = true;
            owedUntil = now() + lostMs;
        }
        return f == ABORT ? null : f;
    }

    /** Waits for an owed reply to arrive or count as lost. False if the deadline or an interrupt comes first. */
    private boolean settle(long deadline) {
        while (owed) {
            if (now() >= owedUntil) {
                owed = false;
                break;
            }
            if (Thread.currentThread().isInterrupted() || now() >= deadline) return false;
            if (pos >= chunk.length) {
                chunk = bus.read();
                pos = 0;
                if (chunk.length == 0 || !hasHeader(chunk) && parser.idle()) pause();
            }
            while (owed && pos < chunk.length) {
                byte[] f = parser.feed(chunk[pos++]);
                if (f != null) route(f, -1);
            }
        }
        return true;
    }

    /** Routes whatever the camera already has queued, until a read comes back as pure idle bytes. */
    private void drain(long deadline) {
        while (!Thread.currentThread().isInterrupted() && now() < deadline) {
            byte[] b = bus.read();
            if (b.length == 0) pause(); // a failed read. Pause so the bus isn't hammered until the deadline
            boolean busy = !parser.idle() || hasHeader(b);
            for (byte x : b) {
                byte[] f = parser.feed(x);
                if (f != null) {
                    route(f, -1);
                    busy = true;
                }
            }
            if (!busy && parser.idle()) break;
        }
        parser.reset();
        chunk = new byte[0];
        pos = 0;
    }

    /**
     * Next frame that answers {@code cmd}. Returns null at the deadline or on interrupt, which is how an OpMode stop arrives.
     * Returns ABORT if a new reply cut ours short.
     */
    private byte[] await(int cmd, long deadline) {
        while (!Thread.currentThread().isInterrupted() && now() < deadline) {
            if (pos >= chunk.length) {
                chunk = bus.read();
                pos = 0;
                if (chunk.length == 0 || !hasHeader(chunk) && parser.idle()) pause(); // nothing yet, so don't flood the bus
            }
            while (pos < chunk.length) {
                byte[] f = parser.feed(chunk[pos++]);
                if (f == null) continue;
                byte[] r = route(f, cmd);
                if (r != null) return r;
            }
        }
        return null;
    }

    /** Sorts one complete frame while waiting for {@code cmd}. Returns the frame if it answers, null to drop it, or ABORT. */
    private byte[] route(byte[] f, int cmd) {
        int c = cmd(f);
        if (c != RETURN_ARGS && c != RETURN_INFO) { // a block or arrow belongs to the last RETURN_INFO
            if (skip > 0) {
                skip--;
                return null;
            }
            return c == cmd ? f : null;
        }
        skip = 0; // a new reply started, so whatever we were skipping is over
        if (owed) {
            owed = false;
            if (c == RETURN_INFO) skip = Math.max(0, Math.min(MAX_RESULTS, s16(f, 2)));
            return null;
        }
        if (c == cmd) return f;
        return cmd == RETURN_BLOCK || cmd == RETURN_ARROW ? ABORT : null;
    }

    private static long now() {
        return System.nanoTime() / 1_000_000; // the wall clock jumps when the hub syncs its time to the Driver Station
    }

    private static void pause() {
        try {
            Thread.sleep(2);
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt(); // await's loop sees it and returns
        }
    }

    private static boolean hasHeader(byte[] b) {
        for (byte x : b) if (x == 0x55) return true;
        return false;
    }
}
