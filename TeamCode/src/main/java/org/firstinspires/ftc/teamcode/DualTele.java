package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.utils.Alliance;

public class DualTele extends Tele {
    public DualTele(Alliance alliance) {
        super(alliance);
    }

    @Override
    protected void controls() {
        bind(Axis.FORWARD, () -> -gamepad1.left_stick_y);
        bind(Axis.STRAFE, () -> -gamepad1.left_stick_x);
        bind(Axis.TURN, () -> -gamepad1.right_stick_x * 0.5);

        bind(Button.SHOOT, () -> gamepad1.right_trigger > 0.05);
        bind(Button.IN, gamepad1::xWasPressed);
        bind(Button.OUT, gamepad1::bWasPressed);
        bind(Button.SLOW, gamepad1::leftBumperWasPressed);
        bind(Button.FAST, gamepad1::rightBumperWasPressed);
        bind(Button.CENTRIC, gamepad1::yWasPressed);
        bind(Button.RESET_POSE, gamepad1::rightStickButtonWasPressed);
        bind(Button.RESET_LOCALIZER, gamepad1::leftStickButtonWasPressed);

        bind(Button.FLOWER_UP, gamepad2::dpadUpWasPressed);
        bind(Button.FLOWER_DOWN, gamepad2::dpadDownWasPressed);
        bind(Button.AIM_LEFT, gamepad2::leftBumperWasPressed);
        bind(Button.AIM_RIGHT, gamepad2::rightBumperWasPressed);
    }
}
