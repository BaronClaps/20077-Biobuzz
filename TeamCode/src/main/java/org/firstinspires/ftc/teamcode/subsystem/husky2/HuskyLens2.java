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
    static final int TRIES = 3;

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

    public long timeoutMs = 300; // per reply frame; raise it if the camera is slow under a heavy algorithm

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

    /** Handshake. True once the camera answers. */
    public synchronized boolean knock() {
        byte[] r = command(frame(KNOCK, 0, oneByte(1)), RETURN_ARGS); // 1 = host has large RAM
        return r != null && ok(r);
    }

    public synchronized boolean setAlgorithm(Algorithm algo) {
        byte[] r = command(frame(SET_ALGORITHM, 0, oneByte(algo.id)), RETURN_ARGS);
        return r != null && ok(r);
    }

    /** Learns what is in the camera's frame box. Returns the new ID, or 0 if it failed. */
    public synchronized int learn(Algorithm algo) {
        byte[] r = command(frame(LEARN, algo.id, new byte[0]), RETURN_ARGS);
        return r != null && ok(r) ? arg0(r) : 0;
    }

    /** Forgets everything learned in this algorithm. */
    public synchronized boolean forget(Algorithm algo) {
        byte[] r = command(frame(FORGET, algo.id, new byte[0]), RETURN_ARGS);
        return r != null && ok(r);
    }

    /** Current detections for {@code algo} (the camera must already be running it). Null if the camera didn't answer. */
    public synchronized Result getResult(Algorithm algo) {
        byte[] info = command(frame(GET_RESULT, algo.id, new byte[0]), RETURN_INFO);
        if (info == null) return null;
        int total = s16(info, 2), blocks = s16(info, 6);
        Result result = new Result(u8(info, 0));
        for (int i = 0; i < blocks; i++) {
            byte[] f = await(RETURN_BLOCK);
            if (f == null) return null;
            result.blocks.add(new Block(f));
        }
        for (int i = 0; i < total - blocks; i++) {
            byte[] f = await(RETURN_ARROW);
            if (f == null) return null;
            result.arrows.add(new Arrow(f));
        }
        return result;
    }

    /** Sends a request and waits for the reply type, retrying like DFRobot's libraries do. */
    private byte[] command(byte[] request, int reply) {
        for (int i = 0; i < TRIES; i++) {
            parser.reset();
            pos = chunk.length; // drop bytes left from an earlier reply
            deviceClient.write(0, request); // frames we send are 20 bytes or less, under the hub's write limit
            byte[] f = await(reply);
            if (f != null) return f;
        }
        return null;
    }

    /** Reads until a frame of type {@code cmd} arrives; other frames are skipped, as in DFRobot's Arduino library. */
    private byte[] await(int cmd) {
        long end = System.currentTimeMillis() + timeoutMs;
        while (System.currentTimeMillis() < end) {
            if (pos >= chunk.length) {
                chunk = deviceClient.read(0, READ_SIZE);
                pos = 0;
            }
            while (pos < chunk.length) {
                byte[] f = parser.feed(chunk[pos++]);
                if (f != null && cmd(f) == cmd) return f;
            }
        }
        return null;
    }
}
