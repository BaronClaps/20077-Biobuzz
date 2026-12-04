package org.firstinspires.ftc.teamcode.subsystem;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.revhub.drivetrains.CachedMotor;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.hardware.*;

import static com.pedropathing.ivy.commands.Commands.instant;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

import java.util.Locale;

@Config
public class Intake {
    public enum Mode {
        IN, OUT, STOP, SEMI, PASSIVE, TRANSFER
    }

    public final CachedMotor i, t;
    public final Servo gate, adjustableLeft, adjustableRight, flowerLeft, flowerRight;
    public final DigitalChannel beam;
    public final AnalogInput hive;
    public static double inIntakePower = 0.85, inTransferPower = 0.5, outIntakePower = -.75, outTransferPower = -0.6, shootIntakePower = 0.5, shootTransferPower = 0.5, passiveIntakePower = 0.7, passiveTransferPower = 0;
    public static double gateOpen = 0.77, gateClosed = 0.88;
    public static double adjustableDown = 0.45, adjustableUp = 0.14;
    public static double flowerDown = 0.48, flowerUp = 0.67;
    public static double hiveMaxVolt = 3.3, hiveMaxDistance = 5000, hiveThreshold = 650, transferStallThreshold = 2, intakeStallThreshold = 4.5;
    public static double checkMs = 200;
    public Mode mode = Mode.STOP;
    private final Timer checkTimer = new Timer();
    private boolean previouslyDetected = false, previouslySemi = false;

    public Intake(HardwareMap hardwareMap) {
        i = new CachedMotor(hardwareMap.get(DcMotorEx.class, "intake"), 0.01);
        t = new CachedMotor(hardwareMap.get(DcMotorEx.class, "transfer"), 0.01);
        i.raw().setCurrentAlert(intakeStallThreshold, CurrentUnit.AMPS);
        t.raw().setCurrentAlert(transferStallThreshold, CurrentUnit.AMPS);
        i.setDirection(DcMotorSimple.Direction.REVERSE);
        i.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        t.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        gate = hardwareMap.get(Servo.class, "gate");
        flowerLeft = hardwareMap.get(Servo.class, "flowerLeft");
        flowerRight = hardwareMap.get(Servo.class, "flowerRight");
        adjustableLeft = hardwareMap.get(Servo.class, "adjLeft");
        adjustableRight = hardwareMap.get(Servo.class, "adjRight");
        beam = hardwareMap.get(DigitalChannel.class, "beam");
        hive = hardwareMap.get(AnalogInput.class, "hive");
    }

    public void in() {
        if (mode != Mode.IN) {
            previouslyDetected = false;
            previouslySemi = false;
        }
        mode = Mode.IN;
        checkTimer.reset();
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

    public void passive() {
        mode = Mode.PASSIVE;
        i.setPower(passiveIntakePower);
        t.setPower(passiveTransferPower);
    }

    public void semi() {
        mode = Mode.SEMI;
        i.setPower(inIntakePower);
        t.setPower(0);
    }

    public void open() {
        gate.setPosition(gateOpen);
    }

    public void close() {
        gate.setPosition(gateClosed);
    }

    public void setFlower(double position) {
        flowerLeft.setPosition(position);
        flowerRight.setPosition(position);
    }

    public void setAdjustable(double position) {
        adjustableLeft.setPosition(position);
        adjustableRight.setPosition(position);
    }

    public void raiseFlower() {
        flowerLeft.setPosition(flowerUp);
        flowerRight.setPosition(flowerUp);
    }

    public void lowerFlower() {
        flowerLeft.setPosition(flowerDown);
        flowerRight.setPosition(flowerDown);
    }

    public void raiseAdjustable() {
        adjustableLeft.setPosition(adjustableUp);
        adjustableRight.setPosition(adjustableUp);
    }

    public void lowerAdjustable() {
        adjustableLeft.setPosition(adjustableDown);
        adjustableRight.setPosition(adjustableDown);
    }

    public double current() {
        return i.raw().getCurrent(CurrentUnit.AMPS) + t.raw().getCurrent(CurrentUnit.AMPS);
    }

    public String currentBreakdown() {
        return String.format(Locale.US, "intake: %.2fA\ntransfer: %.2fA", i.raw().getCurrent(CurrentUnit.AMPS), t.raw().getCurrent(CurrentUnit.AMPS));
    }

    public boolean detected() {
        return beam.getState() == false;
    }

    public boolean hiveDetected() {
        return hiveDistance() > hiveThreshold;
    }

    public double hiveDistance() {
        return (hive.getVoltage() / hiveMaxVolt) * hiveMaxDistance;
    }

    public boolean transferStalling() {
        return t.raw().isOverCurrent();
    }

    public boolean intakeStalling() {
        return i.raw().isOverCurrent();
    }

    public void check() {
        if (checkTimer.milliseconds() <= checkMs)
            return;

        checkTimer.reset();

        if (mode != Mode.IN && mode != Mode.SEMI)
            return;

        boolean detected = detected();
        if (detected && previouslyDetected) {
            passive();
            return;
        }

        previouslyDetected = detected;

        if (mode == Mode.SEMI)
            return;

        boolean semi = t.raw().getCurrent(CurrentUnit.AMPS) > transferStallThreshold;
        if (semi && previouslySemi) {
            semi();
            return;
        }
        previouslySemi = semi;
    }


    public CommandBuilder in = instant(this::in);
    public CommandBuilder out = instant(this::out);
    public CommandBuilder stop = instant(this::stop);
    public CommandBuilder passive = instant(this::passive);
    public CommandBuilder transfer = instant(this::transfer);
    public CommandBuilder open = instant(this::open);
    public CommandBuilder close = instant(this::close);
    public CommandBuilder raiseFlower = instant(this::raiseFlower);
    public CommandBuilder lowerFlower = instant(this::lowerFlower);
    public CommandBuilder raiseAdjustable = instant(this::raiseAdjustable);
    public CommandBuilder lowerAdjustable = instant(this::lowerAdjustable);
}
