package org.firstinspires.ftc.teamcode.subsystem.husky2;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;

/**
 * HUSKYLENS 2 wire protocol. It uses no SDK classes, so PC unit tests can run it.
 * Frame: 0x55 0xAA cmd algo len data[len] checksum, checksum = low byte of the sum of every byte before it.
 * Numbers are little-endian. Spec: DFRobot_HuskylensV2/HuskyLens2_Protocol.md, library 1.4.3.
 */
public final class HuskyLens2Protocol {
    private HuskyLens2Protocol() {}

    public static final int KNOCK = 0x00, GET_RESULT = 0x01, SET_ALGORITHM = 0x0A,
            RETURN_ARGS = 0x1A, RETURN_INFO = 0x1B, RETURN_BLOCK = 0x1C, RETURN_ARROW = 0x1D,
            LEARN = 0x22, FORGET = 0x23;

    public static final int HEADER = 5; // 0x55 0xAA cmd algo len
    public static final int FIELDS = 14; // fixed numeric part at the start of data

    public static byte[] frame(int cmd, int algo, byte[] data) {
        if (data.length > 255) throw new IllegalArgumentException("data longer than 255 bytes");
        byte[] f = new byte[HEADER + data.length + 1];
        f[0] = 0x55;
        f[1] = (byte) 0xAA;
        f[2] = (byte) cmd;
        f[3] = (byte) algo;
        f[4] = (byte) data.length;
        System.arraycopy(data, 0, f, HEADER, data.length);
        f[f.length - 1] = checksum(f, f.length - 1);
        return f;
    }

    /** 14 data bytes, with {@code first} as byte 0 and the rest zero. KNOCK and SET_ALGORITHM use this shape. */
    public static byte[] oneByte(int first) {
        byte[] d = new byte[FIELDS];
        d[0] = (byte) first;
        return d;
    }

    static byte checksum(byte[] b, int n) {
        int sum = 0;
        for (int i = 0; i < n; i++) sum += b[i] & 0xFF;
        return (byte) sum;
    }

    public static int cmd(byte[] frame) { return frame[2] & 0xFF; }

    /** Data byte i of a received frame. */
    public static int u8(byte[] frame, int i) { return frame[HEADER + i] & 0xFF; }

    /** Signed 16-bit data field at data offset i. */
    public static int s16(byte[] frame, int i) { return (short) ((frame[HEADER + i] & 0xFF) | (frame[HEADER + i + 1] << 8)); }

    /** RETURN_ARGS success flag, set when data[1] == 0. False for null, which means no reply. */
    public static boolean ok(byte[] frame) { return frame != null && cmd(frame) == RETURN_ARGS && u8(frame, 1) == 0; }

    /** First int argument of a RETURN_ARGS frame, or 0 if none. For LEARN it's the learned ID. */
    public static int arg0(byte[] frame) { return u8(frame, 0) > 0 ? u8(frame, 2) | u8(frame, 3) << 8 : 0; }

    /**
     * Turns a byte stream into checked frames. It skips bytes outside a frame, such as idle reads and the register byte.
     * Every camera reply carries the 14 fixed bytes, so the parser drops shorter frames instead of reading past their end.
     */
    public static final class Parser {
        private final byte[] buf = new byte[HEADER + 255 + 1];
        private int n = 0;

        /** Returns a complete frame when {@code b} finishes one with a good checksum, else null. */
        public byte[] feed(byte b) {
            int v = b & 0xFF;
            if (n == 0 && v != 0x55) return null;
            if (n == 1 && v != 0xAA) { n = v == 0x55 ? 1 : 0; return null; }
            buf[n++] = b;
            if (n < HEADER || n < HEADER + (buf[4] & 0xFF) + 1) return null;
            int len = n;
            n = 0;
            if (checksum(buf, len - 1) != buf[len - 1] || (buf[4] & 0xFF) < FIELDS) return null;
            byte[] out = new byte[len];
            System.arraycopy(buf, 0, out, 0, len);
            return out;
        }

        public void reset() { n = 0; }

        /** True between frames, false partway through one. */
        public boolean idle() { return n == 0; }
    }

    /** One GET_RESULT reply. Line tracking fills arrows; every other algorithm fills blocks. */
    public static final class Result {
        public final int maxId;
        public final List<Block> blocks = new ArrayList<>();
        public final List<Arrow> arrows = new ArrayList<>();
        public Result(int maxId) { this.maxId = maxId; }
    }

    /** One detected object from RETURN_BLOCK. Coordinates are pixels on the 640x480 screen, and (x, y) is the box centre. */
    public static final class Block {
        public final int id, x, y, width, height;
        public final float confidence;
        public final String name, content;

        public Block(byte[] f) {
            id = u8(f, 0);
            x = s16(f, 2);
            y = s16(f, 4);
            width = s16(f, 6);
            height = s16(f, 8);
            confidence = ByteBuffer.wrap(f, HEADER + 10, 4).order(ByteOrder.LITTLE_ENDIAN).getFloat();
            String[] s = strings(f, f[4] & 0xFF);
            name = s[0];
            content = s[1];
        }

        @Override public String toString() {
            return String.format("id=%d (%d, %d) %dx%d conf=%.2f %s %s", id, x, y, width, height, confidence, name, content).trim();
        }
    }

    /** One line-tracking vector from RETURN_ARROW. Angle is degrees from vertical, -90..90, clockwise positive. */
    public static final class Arrow {
        public final int id, level, xTarget, yTarget, angle, length;

        public Arrow(byte[] f) {
            id = u8(f, 0);
            level = u8(f, 1);
            xTarget = s16(f, 2);
            yTarget = s16(f, 4);
            angle = s16(f, 6);
            length = s16(f, 8);
        }

        @Override public String toString() {
            return String.format("id=%d level=%d to (%d, %d) angle=%d len=%d", id, level, xTarget, yTarget, angle, length);
        }
    }

    /** name and content strings that follow the 14 fixed bytes, each as [length][utf-8 bytes]. */
    static String[] strings(byte[] f, int dataLen) {
        String[] out = {"", ""};
        int i = FIELDS;
        for (int k = 0; k < 2 && i < dataLen; k++) {
            int l = u8(f, i++);
            if (i + l > dataLen) break;
            out[k] = new String(f, HEADER + i, l, StandardCharsets.UTF_8);
            i += l;
        }
        return out;
    }
}
