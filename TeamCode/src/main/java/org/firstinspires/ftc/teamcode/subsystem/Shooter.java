package org.firstinspires.ftc.teamcode.subsystem;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.revhub.drivetrains.CachedMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.Locale;

import static com.pedropathing.ivy.commands.Commands.instant;

@Config
public class Shooter {
    private final CachedMotor flywheel;
    private double target = 0, current = 0, power;
    public static double kS = 0.05, kV = 0.00034, kP = 0.0025, useRaw = 300, targetThreshold = 40;
    public static double writeThreshold = 0.01, settleMs = 20;
    private long inBandSince = -1;
    public boolean activated = false;

    public Shooter(HardwareMap hardwareMap) {
        flywheel = new CachedMotor(hardwareMap.get(DcMotorEx.class, "flywheel2"), writeThreshold);
        flywheel.setDirection(DcMotorSimple.Direction.REVERSE);
    }

    public void update() {
        if (!activated)
            return;

        current = flywheel.raw().getVelocity();

        if (Math.abs(current - target) <= targetThreshold) {
            if (inBandSince < 0)
                inBandSince = System.nanoTime();
        } else {
            inBandSince = -1;
        }

        if (target > 0) {
            if (Math.abs(target - velocity()) > useRaw)
                power(Math.signum(target() - velocity())); // full reverse when far over target
            else
                power(Math.max(0, (kV * target()) + (kP * (target() - velocity())) + kS));
        } else {
            power(0);
        }
    }

    public void power(double power) {
        power = Math.max(-1, Math.min(1, power));
        flywheel.setPower(power);
        this.power = power;
    }

    public double power() {
        return power;
    }

    public void target(double target) {
        this.target = target;
    }

    public double target() {
        return target;
    }

    public double velocity() {
        return current;
    }

    public boolean atTarget() {
        return inBandSince >= 0 && System.nanoTime() - inBandSince >= (long) (settleMs * 1e6);
    }

    public void enable() {
        activated = true;
    }

    public void disable() {
        activated = false;
        inBandSince = -1;
        power(0);
    }

    public void regress(double distance) {
        target((int) (0.000626653 * Math.pow(distance, 4) - 0.144837 * Math.pow(distance, 3) + 12.47127 * Math.pow(distance, 2) - 463.34524 * distance + 8356.66634));
    }

    public double current() {
        return flywheel.raw().getCurrent(CurrentUnit.AMPS);
    }

    public String currentBreakdown() {
        return String.format(Locale.US, "flywheel2: %.2fA", flywheel.raw().getCurrent(CurrentUnit.AMPS));
    }

    public CommandBuilder enable = instant(this::enable);
    public CommandBuilder disable = instant(this::disable);
}
