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
 * Init: knocks until the camera answers (it can take a minute or two after power-up). Keeps knocking after start if needed,
 * and starts over (knock, set algorithm) after 10 unanswered reads in a row, e.g. after a brownout reboots the camera.
 * Run: shows every detection. Dpad left/right changes algorithm (starts on tag recognition).
 */
@TeleOp(name = "HuskyLens 2 Test", group = "Tests")
public class HuskyLens2Test extends OpMode {
    HuskyLens2 husky;
    boolean connected = false;
    boolean algoSet = false; // the camera confirmed it is running algo
    int knocks = 0;
    int misses = 0; // getResult nulls in a row; enough of them and we assume the camera rebooted
    Algorithm algo = Algorithm.TAG_RECOGNITION;

    @Override
    public void init() {
        husky = hardwareMap.get(HuskyLens2.class, "husky2");
        msStuckDetectLoop = 8000; // setAlgorithm can block 5 s while the camera loads a model, and the SDK force-stops a loop() that runs past this
    }

    @Override
    public void init_loop() {
        connect();
        telemetry.update();
    }

    @Override
    public void loop() {
        Algorithm[] all = Algorithm.values();
        int step = (gamepad1.dpadRightWasPressed() ? 1 : 0) - (gamepad1.dpadLeftWasPressed() ? 1 : 0);
        if (step != 0) {
            algo = all[(algo.ordinal() + step + all.length) % all.length];
            algoSet = false;
        }
        if (!connect()) {
            telemetry.update();
            return;
        }
        if (!algoSet) algoSet = husky.setAlgorithm(algo);
        telemetry.addData("algorithm", algo + (algoSet ? "" : " (camera did not confirm, retrying)"));

        long t = System.nanoTime();
        Result r = husky.getResult(algo);
        telemetry.addData("read ms", "%.1f", (System.nanoTime() - t) / 1e6);
        if (r == null) {
            telemetry.addLine("no reply to GET_RESULT (unknown, not zero detections)");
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

    /** Knocks until the camera answers; each failed knock blocks about 1 s. */
    boolean connect() {
        if (!connected) {
            connected = husky.knock();
            knocks++;
        }
        telemetry.addData("connected", connected);
        if (!connected) {
            telemetry.addData("knock attempts (~1 s each)", knocks);
            telemetry.addLine("No answer. Check the camera's Protocol Type is I2C, the wiring, and that it has finished booting");
        }
        return connected;
    }
}
