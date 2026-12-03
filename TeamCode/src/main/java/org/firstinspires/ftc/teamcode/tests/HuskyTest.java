package org.firstinspires.ftc.teamcode.tests;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.subsystem.Husky;

@TeleOp
public class HuskyTest extends OpMode {

    Husky husky;

    @Override
    public void init() {
        husky = new Husky(hardwareMap);
    }

    @Override
    public void loop() {
        telemetry.addData("#", husky.tagsVisible());
        telemetry.addData("not tipped?", husky.tipped());
        telemetry.update();
    }
}
