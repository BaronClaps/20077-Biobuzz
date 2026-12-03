package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import org.firstinspires.ftc.teamcode.utils.Alliance;

import java.util.EnumMap;
import java.util.EnumSet;
import java.util.Map;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

@Config
public abstract class Tele extends OpMode {

    enum IntakeMode {
        IN, OUT, STOP, SEMI, PASSIVE, TRANSFER
    }

    public enum Button {
        SHOOT, IN, OUT, FLOWER, ADJUSTABLE, SHOOTER, TURRET, RESET_POSE, RESET_LOCALIZER, AIM_LEFT, AIM_RIGHT, RESET_AIM, VELOCITY_UP, VELOCITY_DOWN, MANUAL
    }

    public enum Axis {
        FORWARD, STRAFE, TURN
    }

    private final Alliance alliance;
    private MultipleTelemetry telemetryM;
    private Robot robot;
    public static Pose start = new Pose(59, 8, Math.toRadians(90));
    public static Pose resetRed = new Pose(7, 36 + 6.25 + 2, Math.toRadians(0));
    public static Pose resetBlue = new Pose(141.5 - 7, 141.5 - 44 + 6.25, Math.toRadians(180));
    private IntakeMode intakeMode = IntakeMode.STOP;
    private Timer transferTimer = new Timer(), checkTimer = new Timer(), stallTimer = new Timer(), telemetryTimer = new Timer();
    private boolean previouslyDetected = false, previouslySemi = false, previouslyIntakeStall = false, wasRaised = false, shooter = false, flower = false, adjustable = true, opened = false, scoring = false, manual = false;
    public static double targetVelocity = 2160.0, scoringAimOffset = 0.0, audienceAimOffset = 0.0;
    public static double checkMs = 200, telemetryMs = 100;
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
        robot.pose(start);
        controls();

        telemetryM = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
    }

    @Override
    public void init_loop() {
        if (gamepad1.xWasPressed())
            robot.follower.localizer.reset();
    }

    public void start() {
        robot.intake.raiseFlower();
        robot.intake.lowerAdjustable();
//        robot.intake.in();
        robot.shooter.enable();
        intakeMode = IntakeMode.STOP;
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

        robot.follower.manual(axis(Axis.FORWARD), axis(Axis.STRAFE), axis(Axis.TURN));

        boolean audienceSide = robot.pose().y() < 70.75;

        if (pressed(Button.SHOOT)) {
            transferTimer.reset();
            robot.intake.open();
            scoring = true;
            intakeMode = IntakeMode.STOP;
            opened = true;
        }

        if (transferTimer.seconds() > 1.7 && intakeMode == IntakeMode.TRANSFER) {
            intakeMode = IntakeMode.IN;
            robot.intake.close();
            scoring = false;
        }

        if (transferTimer.seconds() > 0.2 && opened && intakeMode == IntakeMode.STOP) {
            intakeMode = IntakeMode.TRANSFER;
            opened = false;
        }

        if (pressed(Button.RESET_LOCALIZER))
            robot.follower.localizer.reset();

        if (intakeMode != IntakeMode.TRANSFER) {
            if (pressed(Button.IN)) {
                intakeMode = ((intakeMode == IntakeMode.IN || intakeMode == IntakeMode.SEMI || intakeMode == IntakeMode.PASSIVE)) ? IntakeMode.STOP : IntakeMode.IN;
            } else if (pressed(Button.OUT)) {
                intakeMode = (intakeMode == IntakeMode.OUT) ? IntakeMode.STOP : IntakeMode.OUT;
            }
        }

        switch (intakeMode) {
            case IN:
                robot.intake.in();
                robot.light.in();
                check();
//                stall();
                break;
            case OUT:
                robot.intake.out();
                robot.light.out();
                break;
            case STOP:
                robot.intake.stop();
                robot.light.stop();
                break;
            case PASSIVE:
                robot.intake.passive();
                robot.light.ready();
                check();
//                stall();
                break;
            case TRANSFER:
                robot.intake.transfer();
                robot.light.shoot();
                break;
            case SEMI:
                robot.intake.semi();
                robot.light.in();
                check();
//                stall();
                break;
        }

        if (pressed(Button.FLOWER)) {
            flower = !flower;
            if (flower)
                adjustable = false;
        }

        if (pressed(Button.ADJUSTABLE))
            adjustable = !adjustable;

        if (pressed(Button.SHOOTER))
            shooter = !shooter;

        if (adjustable)
            robot.intake.lowerAdjustable();
        else
            robot.intake.raiseAdjustable();

        if (flower)
            robot.intake.lowerFlower();
        else
            robot.intake.raiseFlower();

        if (shooter) {
            robot.shooter.enable();
        } else {
            robot.shooter.disable();
        }

        if (pressed(Button.RESET_POSE)) {
            robot.pose(alliance == Alliance.RED ? resetRed : resetBlue);
            scoringAimOffset = 0;
            audienceAimOffset = 0;
        }

        if (pressed(Button.AIM_LEFT)) {
            if (audienceSide) {
                audienceAimOffset -= 5;
            } else {
                scoringAimOffset += 5;
            }
        }

        if (pressed(Button.AIM_RIGHT)) {
            if (audienceSide) {
                audienceAimOffset += 5;
            } else {
                scoringAimOffset -= 5;
            }
        }

        if (pressed(Button.RESET_AIM)) {
            scoringAimOffset = 0;
            audienceAimOffset = 0;
        }

        if (pressed(Button.VELOCITY_UP))
            targetVelocity += 20;

        if (pressed(Button.VELOCITY_DOWN))
            targetVelocity -= 20;

        if (pressed(Button.MANUAL))
            manual = !manual;

        if (pressed(Button.TURRET))
            scoring = !scoring;

        double distance = AimTargets.target(alliance, robot.pose()).distance(robot.pose());

        if (scoring) {
            robot.turret.angle(robot.turret.returnFace(AimTargets.target(alliance, robot.pose()).plus(Pose.zero().withX(audienceSide ? audienceAimOffset : scoringAimOffset)), robot.pose()));

            if (manual)
                robot.shooter.target(targetVelocity);
            else
                robot.shooter.regress(distance);
        } else {
            robot.turret.angle(0);
            robot.shooter.target(2160);
        }

        robot.update();

        if (telemetryTimer.milliseconds() > telemetryMs) {
            telemetryTimer.reset();
            telemetryM.addData("Pose", robot.pose());
            telemetryM.addData("Turret Angle", Math.toDegrees(robot.turret.angle()));
            telemetryM.addData("Turret Position", robot.turret.pwm());
            telemetryM.addData("Loop Time HZ", 1000 / robot.loopTime);
            telemetryM.addData("Intake Mode", intakeMode);
            telemetryM.addData("Shooter Velocity", robot.shooter.velocity());
            telemetryM.addData("Target Velocity", robot.shooter.target());
            telemetryM.addData("Shooter Power", robot.shooter.power());
            telemetryM.addData("Distance from Target", distance);
            telemetryM.addData("Scoring Offset", scoringAimOffset);
            telemetryM.addData("Audience Offset", audienceAimOffset);
            telemetryM.addData("Intake Over Current", robot.intake.intakeStalling());
            telemetryM.addData("Transfer Over Current", robot.intake.transferStalling());
            telemetryM.addData("Scoring", scoring);
            if (currents)
                telemetryM.addLine(robot.currentBreakdown());
            telemetryM.update();
        }
    }

    public void stop() {
        robot.light.off();
        super.stop();
    }

    public void check() {
        if (checkTimer.milliseconds() > checkMs) {
            checkTimer.reset();
            if (intakeMode == IntakeMode.PASSIVE)
                return;

            boolean detected = robot.intake.detected();
            if (detected && previouslyDetected) {
                intakeMode = IntakeMode.PASSIVE;
                return;
            }
            previouslyDetected = detected;

            if (intakeMode == IntakeMode.SEMI)
                return;

            boolean semi = robot.intake.transferStalling();
            if (semi && previouslySemi) {
                intakeMode = IntakeMode.SEMI;
                return;
            }
            previouslySemi = semi;
        }
    }

    public void stall() {
        if (stallTimer.milliseconds() > checkMs) {
            stallTimer.reset();
            boolean intakeStall = robot.intake.intakeStalling();
            if (intakeStall && previouslyIntakeStall && !wasRaised) {
                adjustable = false;
                wasRaised = true;
                return;
            } else if (intakeStall && previouslyIntakeStall) {
                return;
            }

            previouslyIntakeStall = intakeStall;
            wasRaised = false;
        }
    }
}
