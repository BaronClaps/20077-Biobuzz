package org.firstinspires.ftc.teamcode.subsystem;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.revhub.drivetrains.CachedMotor;
import com.qualcomm.robotcore.hardware.*;

import static com.pedropathing.ivy.commands.Commands.instant;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.Locale;

@Config
public class Intake {
    public enum Mode {
        IN, OUT, STOP, TRANSFER
    }

    public final CachedMotor i, t;
    public final Servo gate, flower;
    private final DistanceSensor sensor;
    public static double inIntakePower = 1, inTransferPower = 0, outIntakePower = -1, outTransferPower = -1, shootIntakePower = 0.5, shootTransferPower = 0.5;
    public static double gateOpen = 0.36, gateClosed = 0.53;
    public static double flowerDown = 0.63, flowerUp = 0.86;
    public static double sensorThreshold = 5;
    public static double gateMs = 0, transferMs = 1000;
    public Mode mode = Mode.STOP;
    private double distance = DistanceUnit.infinity;

    public Intake(HardwareMap hardwareMap) {
        i = new CachedMotor(hardwareMap.get(DcMotorEx.class, "intake"), 0.01);
        t = new CachedMotor(hardwareMap.get(DcMotorEx.class, "transfer"), 0.01);
        i.setDirection(DcMotorSimple.Direction.FORWARD);
        t.setDirection(DcMotorSimple.Direction.REVERSE);
        i.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        t.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        gate = hardwareMap.get(Servo.class, "gate");
        flower = hardwareMap.get(Servo.class, "flower");
        sensor = hardwareMap.get(DistanceSensor.class, "sensor");
    }

    public void update() {
        distance = sensor.getDistance(DistanceUnit.CM);
    }

    public void in() {
        mode = Mode.IN;
        i.setPower(inIntakePower);
        t.setPower(inTransferPower);
    }

    public void out() {
        mode = Mode.OUT;
        i.setPower(outIntakePower);
        t.setPower(outTransferPower);
    }

    public void stop() {
        mode = Mode.STOP;
        i.setPower(0);
        t.setPower(0);
    }

    public void transfer() {
        mode = Mode.TRANSFER;
        i.setPower(shootIntakePower);
        t.setPower(shootTransferPower);
    }

    public void open() {
        gate.setPosition(gateOpen);
    }

    public void close() {
        gate.setPosition(gateClosed);
    }

    public void setFlower(double position) {
        flower.setPosition(position);
    }

    public void raiseFlower() {
        flower.setPosition(flowerUp);
    }

    public void lowerFlower() {
        flower.setPosition(flowerDown);
    }

    public double distance() {
        return distance;
    }

    public boolean detected() {
        return distance < sensorThreshold;
    }

    public double current() {
        return i.raw().getCurrent(CurrentUnit.AMPS) + t.raw().getCurrent(CurrentUnit.AMPS);
    }

    public String currentBreakdown() {
        return String.format(Locale.US, "intake: %.2fA\ntransfer: %.2fA", i.raw().getCurrent(CurrentUnit.AMPS), t.raw().getCurrent(CurrentUnit.AMPS));
    }

    public CommandBuilder in = instant(this::in);
    public CommandBuilder out = instant(this::out);
    public CommandBuilder stop = instant(this::stop);
    public CommandBuilder transfer = instant(this::transfer);
    public CommandBuilder open = instant(this::open);
    public CommandBuilder close = instant(this::close);
    public CommandBuilder raiseFlower = instant(this::raiseFlower);
    public CommandBuilder lowerFlower = instant(this::lowerFlower);
}
