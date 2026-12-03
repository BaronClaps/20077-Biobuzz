package org.firstinspires.ftc.teamcode.subsystem;

import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class Husky {
    HuskyLens huskyLens;
    public Husky(HardwareMap hardwareMap) {
        huskyLens = hardwareMap.get(HuskyLens.class, "husky");
//        huskyLens.selectAlgorithm(HuskyLens.Algorithm.TAG_RECOGNITION);
    }

    public double tagsVisible() {
        HuskyLens.Block[] blocks = huskyLens.blocks();
        return blocks.length;
    }

    public boolean tipped() {
        return tagsVisible() == 0;
    }
}
