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
        bind(Axis.TURN, () -> -gamepad1.right_stick_x);

        bind(Button.FLOWER, gamepad1::rightBumperWasPressed);
        bind(Button.ADJUSTABLE, gamepad1::leftBumperWasPressed);
        bind(Button.RESET_POSE, gamepad1::xWasPressed);
        bind(Button.RESET_LOCALIZER, gamepad1::backWasPressed);

        bind(Button.SHOOT, gamepad2::rightBumperWasPressed);
        bind(Button.IN, gamepad2::leftBumperWasPressed);
        bind(Button.OUT, gamepad2::leftTriggerWasPressed);
        bind(Button.SHOOTER, gamepad2::rightTriggerWasPressed);
        bind(Button.AIM_LEFT, gamepad2::dpadLeftWasPressed);
        bind(Button.AIM_RIGHT, gamepad2::dpadRightWasPressed);
        bind(Button.RESET_AIM, gamepad2::xWasPressed);
        bind(Button.VELOCITY_UP, gamepad2::dpadUpWasPressed);
        bind(Button.VELOCITY_DOWN, gamepad2::dpadDownWasPressed);
        bind(Button.TURRET, gamepad2::aWasPressed);
        bind(Button.MANUAL, gamepad2::xWasPressed);
        bind(Button.REACTIVATE, gamepad2::bWasPressed);
        bind(Button.BRIEF_OUTTAKE, gamepad2::yWasPressed);
    }
}
