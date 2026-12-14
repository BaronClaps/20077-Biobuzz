package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystem.husky2.HuskyLens2;
import org.firstinspires.ftc.teamcode.subsystem.husky2.HuskyLens2.Algorithm;

/**
 * Config: an I2C device of type "HuskyLens 2" named "husky2".
 * Init: knocks until the camera answers (it can take a minute or two after power-up).
 * Run: shows every detection. Dpad left/right changes algorithm (starts on tag recognition).
 */
@TeleOp(name = "HuskyLens 2 Test", group = "Tests")
public class HuskyLens2Test extends OpMode {
    HuskyLens2 husky;
    boolean connected = false;
    int knocks = 0;
    Algorithm algo = Algorithm.TAG_RECOGNITION;
    boolean lastLeft, lastRight;

    @Override
    public void init() {
        husky = hardwareMap.get(HuskyLens2.class, "husky2");
    }

    @Override
    public void init_loop() {
        if (!connected) {
            connected = husky.knock();
            knocks++;
        }
        telemetry.addData("connected", connected);
        telemetry.addData("knocks", knocks);
        if (!connected) telemetry.addLine("No answer: check Protocol Type = I2C on the camera, wiring, and that it has finished booting");
        telemetry.update();
    }

    @Override
    public void start() {
        telemetry.addData("set " + algo, husky.setAlgorithm(algo));
    }

    @Override
    public void loop() {
        Algorithm[] all = Algorithm.values();
        int step = (gamepad1.dpad_right && !lastRight ? 1 : 0) - (gamepad1.dpad_left && !lastLeft ? 1 : 0);
        if (step != 0) {
            algo = all[(algo.ordinal() + step + all.length) % all.length];
            husky.setAlgorithm(algo);
        }
        lastRight = gamepad1.dpad_right;
        lastLeft = gamepad1.dpad_left;

        long t = System.nanoTime();
        HuskyLens2.Result r = husky.getResult(algo);
        telemetry.addData("algorithm", algo);
        telemetry.addData("read ms", "%.1f", (System.nanoTime() - t) / 1e6);
        if (r == null) {
            telemetry.addLine("no reply");
        } else {
            telemetry.addData("blocks", r.blocks.size());
            for (Object b : r.blocks) telemetry.addLine(b.toString());
            for (Object a : r.arrows) telemetry.addLine(a.toString());
        }
        telemetry.update();
    }
}
