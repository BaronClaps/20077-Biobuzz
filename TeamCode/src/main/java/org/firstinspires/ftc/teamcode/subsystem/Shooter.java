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
    public static double kS = 0.107, kV = 0.00029170, kP = 0.00327, useRaw = 300, targetThreshold = 40;
    public static double writeThreshold = 0.01, minVelocity = 2000, maxVelocity = 2300;
    public boolean activated = false;

    public Shooter(HardwareMap hardwareMap) {
        flywheel = new CachedMotor(hardwareMap.get(DcMotorEx.class, "flywheel2"), writeThreshold);
        flywheel.setDirection(DcMotorSimple.Direction.FORWARD);
    }

    public void update() {
        if (!activated)
            return;

        current = flywheel.raw().getVelocity();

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

    public void enable() {
        activated = true;
    }

    public void disable() {
        activated = false;
        power(0);
    }

    public void regress(double distance) {
        int velocity = (int) (-0.023914 * Math.pow(distance, 3) + 3.80595 * Math.pow(distance, 2) - 189.75019 * distance + 5112.63422);
        target(Math.max(minVelocity, Math.min(maxVelocity, velocity)));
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
