package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.utils.Alliance;

public class SoloTele extends Tele {
    public SoloTele(Alliance alliance) {
        super(alliance);
    }

    @Override
    protected void controls() {
        bind(Axis.FORWARD, () -> -gamepad1.left_stick_y);
        bind(Axis.STRAFE, () -> -gamepad1.left_stick_x);
        bind(Axis.TURN, () -> -gamepad1.right_stick_x * .67);

        bind(Button.SHOOT, () -> gamepad1.rightTriggerWasPressed());
        bind(Button.IN, () -> gamepad1.leftTriggerWasPressed());
        bind(Button.OUT, () -> gamepad1.dpadDownWasPressed());
        bind(Button.FLOWER, () -> gamepad1.rightBumperWasPressed());
        bind(Button.ADJUSTABLE, () -> gamepad1.leftBumperWasPressed());
        bind(Button.SHOOTER, () -> gamepad1.bWasPressed());
        bind(Button.RESET_POSE, () -> gamepad1.xWasPressed());
        bind(Button.RESET_LOCALIZER, () -> gamepad1.backWasPressed());

        bind(Button.AIM_LEFT, () -> gamepad2.dpadLeftWasPressed());
        bind(Button.AIM_RIGHT, () -> gamepad2.dpadRightWasPressed());
        bind(Button.RESET_AIM, () -> gamepad2.xWasPressed());
        bind(Button.VELOCITY_UP, () -> gamepad2.dpadUpWasPressed());
        bind(Button.VELOCITY_DOWN, () -> gamepad2.dpadDownWasPressed());
        bind(Button.TURRET, () -> gamepad2.aWasPressed());
    }
}
