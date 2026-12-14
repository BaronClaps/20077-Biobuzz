package org.firstinspires.ftc.teamcode.subsystem.husky2;

import static org.firstinspires.ftc.teamcode.subsystem.husky2.HuskyLens2Protocol.*;

import com.qualcomm.robotcore.hardware.I2cAddr;
import com.qualcomm.robotcore.hardware.I2cDeviceSynchDevice;
import com.qualcomm.robotcore.hardware.I2cDeviceSynchSimple;
import com.qualcomm.robotcore.hardware.configuration.annotations.DeviceProperties;
import com.qualcomm.robotcore.hardware.configuration.annotations.I2cDeviceType;

import java.util.ArrayList;
import java.util.List;

/**
 * I2C driver for the DFRobot HUSKYLENS 2 (not the original HuskyLens, which the SDK already supports at 0x32).
 * Camera side: System Settings > Protocol Type > I2C, address 0x50. The camera takes a while to boot, so
 * knock() can fail for the first minute or two after power-up; call it again until it returns true.
 * Transport copies DFRobot's Python smbus2 driver: write the frame after register byte 0, read 32 bytes from register 0.
 * Before each request, replies still queued on the camera are drained so a late reply is never taken for the new one.
 */
@I2cDeviceType
@DeviceProperties(
        name = "HuskyLens 2",
        xmlTag = "HuskyLens2",
        description = "DFRobot HUSKYLENS 2 AI camera (I2C 0x50)"
)
public class HuskyLens2 extends I2cDeviceSynchDevice<I2cDeviceSynchSimple> {
    public static final I2cAddr ADDRESS = I2cAddr.create7bit(0x50);
    static final int READ_SIZE = 32; // what DFRobot's Python driver reads per transaction
    static final long QUICK_MS = 300; // knock: the camera answers fast once booted, and init shouldn't stall long
    static final long SLOW_MS = 5000; // commands that may load a model; DFRobot's Arduino library also waits 5 s
    static final int MAX_RESULTS = 64; // sanity cap on the counts in RETURN_INFO

    /** Algorithm IDs from the protocol spec. Built-ins only; user-installed models are 128-255. */
    public enum Algorithm {
        FACE_RECOGNITION(1), OBJECT_RECOGNITION(2), OBJECT_TRACKING(3), COLOR_RECOGNITION(4),
        OBJECT_CLASSIFICATION(5), SELF_LEARNING_CLASSIFICATION(6), SEGMENT(7), HAND_RECOGNITION(8),
        POSE_RECOGNITION(9), LICENSE_RECOGNITION(10), OCR_RECOGNITION(11), LINE_TRACKING(12),
        EMOTION_RECOGNITION(13), GAZE_RECOGNITION(14), FACE_ORIENTATION(15), TAG_RECOGNITION(16),
        BARCODE_RECOGNITION(17), QRCODE_RECOGNITION(18), FALLDOWN_RECOGNITION(19), DEPTH_DETECTION(20),
        AUTO_DRIVE_SMART_TRAFFIC(21), AUTO_DRIVE_CITY_ROADS(22);

        public final int id;
        Algorithm(int id) { this.id = id; }
    }

    /** One GET_RESULT reply. Line tracking fills arrows; every other algorithm fills blocks. */
    public static class Result {
        public final int maxId;
        public final List<Block> blocks = new ArrayList<>();
        public final List<Arrow> arrows = new ArrayList<>();
        Result(int maxId) { this.maxId = maxId; }
    }

    /** Time limit for one whole getResult() call. */
    public volatile long resultTimeoutMs = 300;

    private final Parser parser = new Parser();
    private byte[] chunk = new byte[0];
    private int pos = 0;

    public HuskyLens2(I2cDeviceSynchSimple deviceClient, boolean deviceClientIsOwned) {
        super(deviceClient, deviceClientIsOwned);
        this.deviceClient.setI2cAddress(ADDRESS);
        super.registerArmingStateCallback(false);
        this.deviceClient.engage();
    }

    @Override
    public Manufacturer getManufacturer() {
        return Manufacturer.Other;
    }

    @Override
    protected synchronized boolean doInitialize() {
        return knock(); // false only means "not answering yet": the camera may still be booting
    }

    @Override
    public String getDeviceName() {
        return "DFRobot HUSKYLENS 2";
    }

    /** Handshake. True once the camera answers. Safe to call repeatedly while the camera boots (~0.9 s per failed call). */
    public synchronized boolean knock() {
        return ok(command(frame(KNOCK, 0, oneByte(1)), RETURN_ARGS, QUICK_MS, 3)); // 1 = host has large RAM
    }

    /** Switches the camera's running algorithm. Can block up to 5 s while it loads. */
    public synchronized boolean setAlgorithm(Algorithm algo) {
        return ok(command(frame(SET_ALGORITHM, 0, oneByte(algo.id)), RETURN_ARGS, SLOW_MS, 1));
    }

    /** Learns what is in the camera's frame box. Returns the new ID, or 0 if it failed. Sent once: a retry could learn twice. */
    public synchronized int learn(Algorithm algo) {
        byte[] r = command(frame(LEARN, algo.id, new byte[0]), RETURN_ARGS, SLOW_MS, 1);
        return ok(r) ? arg0(r) : 0;
    }

    /** Forgets everything learned in this algorithm. */
    public synchronized boolean forget(Algorithm algo) {
        return ok(command(frame(FORGET, algo.id, new byte[0]), RETURN_ARGS, SLOW_MS, 1));
    }

    /**
     * Current detections for {@code algo} (the camera must already be running it). Null if the camera didn't answer in
     * resultTimeoutMs: treat null as "unknown", not as "nothing seen". Not retried, so two result sets can never mix.
     */
    public synchronized Result getResult(Algorithm algo) {
        long deadline = System.currentTimeMillis() + resultTimeoutMs;
        byte[] info = command(frame(GET_RESULT, algo.id, new byte[0]), RETURN_INFO, resultTimeoutMs, 1);
        if (info == null) return null;
        int total = s16(info, 2), blocks = s16(info, 6);
        if (blocks < 0 || total < blocks || total > MAX_RESULTS) return null;
        Result result = new Result(u8(info, 0));
        for (int i = 0; i < total; i++) {
            byte[] f = await(i < blocks ? RETURN_BLOCK : RETURN_ARROW, deadline);
            if (f == null) return null;
            if (i < blocks) result.blocks.add(new Block(f));
            else result.arrows.add(new Arrow(f));
        }
        return result;
    }

    private byte[] command(byte[] request, int reply, long timeoutMs, int tries) {
        for (int i = 0; i < tries; i++) {
            drain();
            deviceClient.write(0, request); // our frames are 20 bytes, well under the hub's ~100-byte transaction limit
            byte[] f = await(reply, System.currentTimeMillis() + timeoutMs);
            if (f != null) return f;
        }
        return null;
    }

    /** Throws away replies still queued on the camera (e.g. a late answer to an earlier timed-out request). */
    private void drain() {
        parser.reset();
        chunk = new byte[0];
        pos = 0;
        for (int i = 0; i < 8 && hasHeader(deviceClient.read(0, READ_SIZE)); i++) { }
    }

    /**
     * Reads until a frame of type {@code cmd} arrives, skipping others as DFRobot's Arduino library does. Gives up at the
     * deadline, on interrupt (OpMode stop), or if a new RETURN_INFO shows up mid-result (the set we were reading is gone).
     */
    private byte[] await(int cmd, long deadline) {
        while (System.currentTimeMillis() < deadline) {
            if (pos >= chunk.length) {
                chunk = deviceClient.read(0, READ_SIZE);
                pos = 0;
                if (!hasHeader(chunk) && !pause()) return null;
            }
            while (pos < chunk.length) {
                byte[] f = parser.feed(chunk[pos++]);
                if (f == null) continue;
                if (cmd(f) == cmd) return f;
                if (cmd(f) == RETURN_INFO && cmd != RETURN_ARGS) return null;
            }
        }
        return null;
    }

    /** Short back-off between empty reads so polling doesn't flood the hub's I2C bus. False if interrupted. */
    private static boolean pause() {
        try {
            Thread.sleep(2);
            return true;
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
            return false;
        }
    }

    private static boolean hasHeader(byte[] b) {
        for (byte x : b) if (x == 0x55) return true;
        return false;
    }
}
