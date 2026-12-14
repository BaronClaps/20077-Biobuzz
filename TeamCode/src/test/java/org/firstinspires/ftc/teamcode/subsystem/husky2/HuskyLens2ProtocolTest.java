package org.firstinspires.ftc.teamcode.subsystem.husky2;

import static org.firstinspires.ftc.teamcode.subsystem.husky2.HuskyLens2Protocol.*;
import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.ArrayList;
import java.util.List;

/**
 * Frame building and parsing against hand-checked bytes from the HUSKYLENS 2 protocol spec.
 * Run: gradlew :TeamCode:testDebugUnitTest
 */
public class HuskyLens2ProtocolTest {

    static List<byte[]> feedAll(Parser p, byte[] bytes) {
        List<byte[]> out = new ArrayList<>();
        for (byte b : bytes) {
            byte[] f = p.feed(b);
            if (f != null) out.add(f);
        }
        return out;
    }

    @Test
    public void knockFrame() {
        byte[] f = frame(KNOCK, 0, oneByte(1));
        // 55 AA 00 00 0E 01 + 13 zeros, checksum = 0x55+0xAA+0x0E+0x01 = 0x10E -> 0x0E
        assertEquals(20, f.length);
        assertArrayEquals(new byte[]{0x55, (byte) 0xAA, 0x00, 0x00, 0x0E, 0x01}, java.util.Arrays.copyOf(f, 6));
        assertEquals(0x0E, f[19]);
    }

    @Test
    public void getResultFrameHasNoData() {
        assertArrayEquals(new byte[]{0x55, (byte) 0xAA, 0x01, 0x10, 0x00, 0x10}, frame(GET_RESULT, 16, new byte[0]));
    }

    @Test
    public void parserSkipsJunkAndSplitsBackToBackFrames() {
        byte[] info = new byte[FIELDS];
        info[0] = 3; info[2] = 2; info[6] = 2; // maxId 3, 2 results, 2 blocks
        byte[] block = block(5, 320, -10, 40, 30, 0.75f, "tag", "");
        byte[] stream = concat(new byte[]{0, 0, (byte) 0xFF, 0x55, 0x00}, frame(RETURN_INFO, 16, info), frame(RETURN_BLOCK, 16, block));

        List<byte[]> frames = feedAll(new Parser(), stream);
        assertEquals(2, frames.size());
        assertEquals(RETURN_INFO, cmd(frames.get(0)));
        assertEquals(2, s16(frames.get(0), 6));

        Block b = new Block(frames.get(1));
        assertEquals(5, b.id);
        assertEquals(320, b.x);
        assertEquals(-10, b.y);
        assertEquals(40, b.width);
        assertEquals(30, b.height);
        assertEquals(0.75f, b.confidence, 0);
        assertEquals("tag", b.name);
        assertEquals("", b.content);
    }

    @Test
    public void parserDropsBadChecksum() {
        byte[] f = frame(RETURN_ARGS, 0, oneByte(0));
        f[f.length - 1]++;
        Parser p = new Parser();
        assertTrue(feedAll(p, f).isEmpty());
        assertEquals(1, feedAll(p, frame(RETURN_ARGS, 0, oneByte(0))).size()); // recovers on the next good frame
    }

    @Test
    public void argsSuccessAndLearnedId() {
        byte[] d = new byte[FIELDS];
        d[0] = 1; d[1] = 0; d[2] = 7; // one int arg = 7, success
        byte[] f = feedAll(new Parser(), frame(RETURN_ARGS, 0, d)).get(0);
        assertTrue(ok(f));
        assertEquals(7, arg0(f));
        d[1] = 1;
        assertFalse(ok(frame(RETURN_ARGS, 0, d)));
    }

    @Test
    public void arrowAngleIsSigned() {
        byte[] d = new byte[FIELDS];
        ByteBuffer.wrap(d).order(ByteOrder.LITTLE_ENDIAN).put(0, (byte) 0).put(1, (byte) 1)
                .putShort(2, (short) 300).putShort(4, (short) 200).putShort(6, (short) -45).putShort(8, (short) 120);
        Arrow a = new Arrow(frame(RETURN_ARROW, 12, d));
        assertEquals(1, a.level);
        assertEquals(200, a.yTarget);
        assertEquals(300, a.xTarget);
        assertEquals(-45, a.angle);
        assertEquals(120, a.length);
    }

    @Test
    public void truncatedStringDoesNotThrow() {
        byte[] d = new byte[FIELDS + 2];
        d[FIELDS] = 9; // claims 9 name bytes, only 1 present
        assertEquals("", new Block(frame(RETURN_BLOCK, 16, d)).name);
    }

    @Test
    public void nameAndContentBothParse() {
        Block b = new Block(frame(RETURN_BLOCK, 11, block(1, 0, 0, 0, 0, 0, "hi", "abc")));
        assertEquals("hi", b.name);
        assertEquals("abc", b.content);
    }

    @Test
    public void shortFramesAreDropped() {
        // a checksum-valid reply without the 14 fixed bytes would make Block/ok/arg0 read past the end
        assertTrue(feedAll(new Parser(), frame(RETURN_BLOCK, 1, new byte[0])).isEmpty());
        assertTrue(feedAll(new Parser(), frame(RETURN_ARGS, 0, new byte[FIELDS - 1])).isEmpty());
    }

    @Test
    public void strayHeaderByteBeforeFrameResyncs() {
        assertEquals(1, feedAll(new Parser(), concat(new byte[]{0x55}, frame(RETURN_INFO, 0, new byte[FIELDS]))).size());
    }

    @Test
    public void maxLengthFramesParseBackToBack() {
        byte[] d = new byte[255];
        d[254] = 42;
        List<byte[]> frames = feedAll(new Parser(), concat(frame(RETURN_BLOCK, 7, d), frame(RETURN_BLOCK, 7, d)));
        assertEquals(2, frames.size());
        assertEquals(42, u8(frames.get(1), 254));
    }

    @Test
    public void arg0NeedsAnIntArgAndOkNeedsReturnArgs() {
        byte[] d = new byte[FIELDS];
        d[2] = 7; // value present but count 0
        assertEquals(0, arg0(frame(RETURN_ARGS, 0, d)));
        assertFalse(ok(frame(RETURN_INFO, 0, new byte[FIELDS]))); // data[1] == 0 but wrong command
    }

    @Test(expected = IllegalArgumentException.class)
    public void frameRejectsOversizeData() {
        frame(KNOCK, 0, new byte[256]);
    }

    static byte[] block(int id, int x, int y, int w, int h, float conf, String name, String content) {
        ByteBuffer b = ByteBuffer.allocate(FIELDS + 2 + name.length() + content.length()).order(ByteOrder.LITTLE_ENDIAN);
        b.put((byte) id).put((byte) 0).putShort((short) x).putShort((short) y).putShort((short) w).putShort((short) h).putFloat(conf);
        b.put((byte) name.length()).put(name.getBytes()).put((byte) content.length()).put(content.getBytes());
        return b.array();
    }

    static byte[] concat(byte[]... parts) {
        int n = 0;
        for (byte[] p : parts) n += p.length;
        byte[] out = new byte[n];
        int i = 0;
        for (byte[] p : parts) { System.arraycopy(p, 0, out, i, p.length); i += p.length; }
        return out;
    }
}
