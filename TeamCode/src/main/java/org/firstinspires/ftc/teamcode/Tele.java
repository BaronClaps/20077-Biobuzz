package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import org.firstinspires.ftc.teamcode.subsystem.Intake;
import org.firstinspires.ftc.teamcode.utils.Alliance;

import java.util.EnumMap;
import java.util.EnumSet;
import java.util.Map;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

@Config
public abstract class Tele extends OpMode {

    public enum Button {
        SHOOT, IN, OUT, FLOWER, FLOWER_UP, FLOWER_DOWN, SLOW, FAST, CENTRIC, RESET_POSE, RESET_LOCALIZER, AIM_LEFT, AIM_RIGHT
    }

    public enum Axis {
        FORWARD, STRAFE, TURN
    }

    private final Alliance alliance;
    private MultipleTelemetry telemetryM;
    private Robot robot;
    public static Pose startRed = new Pose(18, 112, Math.toRadians(0));
    public static Pose startBlue = new Pose(123.5, 29.5, Math.toRadians(180));
    public static Pose resetRed = new Pose(38.5, 70.75, Math.toRadians(0));
    public static Pose resetBlue = new Pose(103, 70.75, Math.toRadians(180));
    private Timer transferTimer = new Timer(), telemetryTimer = new Timer(), settleTimer = new Timer();
    private boolean flower = false, opened = false, scoring = false, slow = false, robotCentric = true, recalibrating = false;
    public static double slowSpeed = 0.5, aimStep = 3;
    public static double telemetryMs = 100, settleMs = 300;
    public static boolean currents = false;
    private final Map<Button, BooleanSupplier> buttons = new EnumMap<>(Button.class);
    private final Map<Axis, DoubleSupplier> axes = new EnumMap<>(Axis.class);
    private final EnumSet<Button> pressed = EnumSet.noneOf(Button.class);

    public Tele(Alliance alliance) {
        this.alliance = alliance;
    }

    protected abstract void controls();

    protected void bind(Button button, BooleanSupplier input) {
        buttons.put(button, input);
    }

    protected void bind(Axis axis, DoubleSupplier input) {
        axes.put(axis, input);
    }

    private boolean pressed(Button button) {
        return pressed.contains(button);
    }

    private double axis(Axis axis) {
        DoubleSupplier input = axes.get(axis);
        return input == null ? 0 : input.getAsDouble();
    }

    @Override
    public void init() {
        robot = new Robot(hardwareMap, alliance);
        robot.pose(alliance == Alliance.RED ? startRed : startBlue);
        controls();

        telemetryM = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
    }

    @Override
    public void init_loop() {
        if (gamepad1.xWasPressed()) {
            robot.follower.localizer.reset();
            robot.pose(alliance == Alliance.RED ? startRed : startBlue);
        }
    }

    public void start() {
        robot.intake.raiseFlower();
//        robot.intake.in();
        robot.shooter.enable();
        robot.intake.close();
        robot.intake.stop();
        robot.update();
    }

    @Override
    public void loop() {
        pressed.clear();
        for (Map.Entry<Button, BooleanSupplier> button : buttons.entrySet())
            if (button.getValue().getAsBoolean())
                pressed.add(button.getKey());

        if (pressed(Button.CENTRIC))
            robotCentric = !robotCentric;

        if (pressed(Button.SLOW))
            slow = true;
        else if (pressed(Button.FAST))
            slow = false;

        double slowMultiplier = slow ? slowSpeed : 1;
        double forward = axis(Axis.FORWARD) * slowMultiplier, strafe = axis(Axis.STRAFE) * slowMultiplier, turn = axis(Axis.TURN) * slowMultiplier;

        if (pressed(Button.RESET_LOCALIZER) && !scoring && Math.abs(forward) + Math.abs(strafe) + Math.abs(turn) < 0.3) {
            recalibrating = true;
            settleTimer.reset();
        }

        if (recalibrating)
            robot.follower.manual(0, 0, 0); // the gyro has to be still to calibrate
        else if (robotCentric)
            robot.follower.manual(forward, strafe, turn);
        else
            robot.follower.manual(ManualDrive.fieldCentric(forward, strafe, turn, robot.pose().heading(), alliance == Alliance.BLUE ? Math.PI : 0));

        Intake.Mode intakeMode = robot.intake.mode;

        if (pressed(Button.SHOOT)) {
            transferTimer.reset();
            robot.intake.open();
            scoring = true;
            intakeMode = Intake.Mode.STOP;
            opened = true;
        } else if (opened && transferTimer.milliseconds() > Intake.gateMs) {
            transferTimer.reset();
            intakeMode = Intake.Mode.TRANSFER;
            opened = false;
        } else if (scoring && !opened && transferTimer.milliseconds() > Intake.transferMs) {
            intakeMode = Intake.Mode.IN;
            robot.intake.close();
            scoring = false;
        }

        if (intakeMode != Intake.Mode.TRANSFER) {
            if (pressed(Button.IN))
                intakeMode = intakeMode == Intake.Mode.IN ? Intake.Mode.STOP : Intake.Mode.IN;
            else if (pressed(Button.OUT))
                intakeMode = intakeMode == Intake.Mode.OUT ? Intake.Mode.STOP : Intake.Mode.OUT;
        }

        switch (intakeMode) {
            case IN:
                robot.intake.in();
                break;
            case OUT:
                robot.intake.out();
                break;
            case STOP:
                robot.intake.stop();
                break;
            case TRANSFER:
                robot.intake.transfer();
                break;
        }

        if (pressed(Button.FLOWER))
            flower = !flower;

        if (pressed(Button.FLOWER_UP))
            flower = false;
        else if (pressed(Button.FLOWER_DOWN))
            flower = true;

        if (flower)
            robot.intake.lowerFlower();
        else
            robot.intake.raiseFlower();

        if (pressed(Button.RESET_POSE))
            robot.pose(alliance == Alliance.RED ? resetRed : resetBlue);

        if (pressed(Button.AIM_LEFT))
            robot.goalOffset -= aimStep;
        else if (pressed(Button.AIM_RIGHT))
            robot.goalOffset += aimStep;

        if (scoring)
            recalibrating = false;

        if (recalibrating && settleTimer.milliseconds() > settleMs) {
            recalibrating = false;
            robot.shooter.power(0); // reset() blocks for half a second
            robot.follower.localizer.reset();
        }

        robot.update();

        if (scoring) {
            robot.aim();
        } else {
            robot.turret.angle(0);
            robot.speed();
        }

        if (robot.intake.detected())
            gamepad1.setLedColor(0, 1, 0, 100);
        else if (pressed(Button.SHOOT))
            gamepad1.setLedColor(0, 0, 1, 1100);
        else
            gamepad1.setLedColor(1, 0, 1, 100);

        if (telemetryTimer.milliseconds() > telemetryMs) {
            telemetryTimer.reset();
            Pose pivot = robot.turret.pivot(robot.pose());
            telemetryM.addData("Pose", robot.pose());
            telemetryM.addData("Turret Angle", Math.toDegrees(robot.turret.angle()));
            telemetryM.addData("Turret Position", robot.turret.pwm());
            telemetryM.addData("Loop Time HZ", 1000 / robot.loopTime);
            telemetryM.addData("Intake Mode", robot.intake.mode);
            telemetryM.addData("Shooter Velocity", robot.shooter.velocity());
            telemetryM.addData("Target Velocity", robot.shooter.target());
            telemetryM.addData("Shooter Power", robot.shooter.power());
            telemetryM.addData("Distance from  ", AimTargets.target(alliance, pivot).distance(pivot));
            telemetryM.addData("Intake Distance", robot.intake.distance());
            telemetryM.addData("Ball Detected", robot.intake.detected());
            telemetryM.addData("Scoring", scoring);
            if (currents)
                telemetryM.addLine(robot.currentBreakdown());
            telemetryM.update();
        }
    }
}
