package org.firstinspires.ftc.teamcode.subsystem.husky2;

import com.qualcomm.robotcore.hardware.I2cAddr;
import com.qualcomm.robotcore.hardware.I2cDeviceSynchDevice;
import com.qualcomm.robotcore.hardware.I2cDeviceSynchSimple;
import com.qualcomm.robotcore.hardware.configuration.annotations.DeviceProperties;
import com.qualcomm.robotcore.hardware.configuration.annotations.I2cDeviceType;

import org.firstinspires.ftc.teamcode.subsystem.husky2.HuskyLens2Protocol.Result;

/**
 * I2C driver for the DFRobot HUSKYLENS 2 (not the original HuskyLens, which the SDK already supports at 0x32).
 * Camera side: System Settings > Protocol Type > I2C, address 0x50. The camera takes a while to boot, so
 * knock() can fail for the first minute or two after power-up; call it again until it returns true.
 * Transport copies DFRobot's Python smbus2 driver: write the frame after register byte 0, read 32 bytes from register 0.
 * Request/reply logic lives in HuskyLens2Link.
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

    /** Timeouts live here: link.resultMs (default 300) bounds one getResult call. */
    public final HuskyLens2Link link;

    public HuskyLens2(I2cDeviceSynchSimple deviceClient, boolean deviceClientIsOwned) {
        super(deviceClient, deviceClientIsOwned);
        this.deviceClient.setI2cAddress(ADDRESS);
        super.registerArmingStateCallback(false);
        this.deviceClient.engage();
        final I2cDeviceSynchSimple client = this.deviceClient;
        link = new HuskyLens2Link(new HuskyLens2Link.Bus() {
            // our frames are 20 bytes, well under the hub's ~100-byte transaction limit
            @Override public void write(byte[] frame) { client.write(0, frame); }
            @Override public byte[] read() { return client.read(0, READ_SIZE); }
        });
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

    /** Handshake. True once the camera answers. Safe to call repeatedly while it boots (~0.9 s per failed call). */
    public boolean knock() { return link.knock(); }

    /** Switches the camera's running algorithm. Can block up to 5 s while it loads. */
    public boolean setAlgorithm(Algorithm algo) { return link.setAlgorithm(algo.id); }

    /** Learns what is in the camera's frame box. Returns the new ID, or 0 if it failed. */
    public int learn(Algorithm algo) { return link.learn(algo.id); }

    /** Forgets everything learned in this algorithm. */
    public boolean forget(Algorithm algo) { return link.forget(algo.id); }

    /** Current detections for {@code algo} (the camera must already be running it). Null means "unknown", not "nothing seen". */
    public Result getResult(Algorithm algo) { return link.result(algo.id); }
}
