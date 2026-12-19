package org.firstinspires.ftc.teamcode.subsystem;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

@Config
public class Light {
    private final Servo light;
    public static double red = 0.279, green = 0.5;

    public Light(HardwareMap hardwareMap) {
        light = hardwareMap.get(Servo.class, "light");
    }

    public void ready() {
        light.setPosition(green);
    }

    public void stop() {
        light.setPosition(red);
    }
}
