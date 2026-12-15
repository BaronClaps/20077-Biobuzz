package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystem.husky2.HuskyLens2;
import org.firstinspires.ftc.teamcode.subsystem.husky2.HuskyLens2.Algorithm;
import org.firstinspires.ftc.teamcode.subsystem.husky2.HuskyLens2Protocol.Arrow;
import org.firstinspires.ftc.teamcode.subsystem.husky2.HuskyLens2Protocol.Block;
import org.firstinspires.ftc.teamcode.subsystem.husky2.HuskyLens2Protocol.Result;

/**
 * Config: an I2C device of type "HuskyLens 2" named "husky2".
 * Init: knocks until the camera answers, which can take a minute or two after power-up. Keeps knocking after start if
 * needed. After 10 unanswered reads in a row it knocks and sets the algorithm again, for when a brownout reboots the camera.
 * Run: shows every detection. Dpad left and right change the algorithm, starting on tag recognition.
 */
@TeleOp(name = "HuskyLens 2 Test", group = "Tests")
public class HuskyLens2Test extends OpMode {
    HuskyLens2 husky;
    boolean connected = false;
    boolean algoSet = false; // the camera confirmed it is running algo
    int knocks = 0;
    int misses = 0; // getResult nulls in a row; enough of them and we assume the camera rebooted
    Algorithm algo = Algorithm.TAG_RECOGNITION;
    static final Algorithm[] ALL = Algorithm.values();

    @Override
    public void init() {
        husky = hardwareMap.get(HuskyLens2.class, "husky2");
    }

    @Override
    public void init_loop() {
        connect();
        telemetry.update();
    }

    @Override
    public void loop() {
        int step = (gamepad1.dpadRightWasPressed() ? 1 : 0) - (gamepad1.dpadLeftWasPressed() ? 1 : 0);
        if (step != 0) {
            algo = ALL[(algo.ordinal() + step + ALL.length) % ALL.length];
            algoSet = false;
        }
        if (!connect()) {
            telemetry.update();
            return;
        }
        if (!algoSet) algoSet = husky.setAlgorithm(algo);
        telemetry.addData("algorithm", algo + (algoSet ? "" : ", not confirmed yet, retrying"));

        long t = System.nanoTime();
        Result r = husky.getResult(algo);
        telemetry.addData("read ms", "%.1f", (System.nanoTime() - t) / 1e6);
        if (r == null) {
            telemetry.addLine("no reply to GET_RESULT. Unknown, not zero detections");
            if (++misses >= 10) {
                connected = algoSet = false;
                misses = 0;
            }
        } else {
            misses = 0;
            telemetry.addData("blocks", r.blocks.size());
            telemetry.addData("arrows", r.arrows.size());
            for (Block b : r.blocks) telemetry.addLine(b.toString());
            for (Arrow a : r.arrows) telemetry.addLine(a.toString());
        }
        telemetry.update();
    }

    /** One knock per call until the camera answers. A failed knock blocks about 1 s. */
    boolean connect() {
        if (!connected) {
            connected = husky.knock();
            knocks++;
        }
        telemetry.addData("connected", connected);
        if (!connected) {
            telemetry.addData("knock attempts, about 1 s each", knocks);
            telemetry.addLine("No answer. Check the camera's Protocol Type is I2C, the wiring, and that it has finished booting");
        }
        return connected;
    }
}
