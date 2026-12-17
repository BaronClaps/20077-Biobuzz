package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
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
        SHOOT, IN, OUT, FLOWER, ADJUSTABLE, SHOOTER, TURRET, RESET_POSE, RESET_LOCALIZER, AIM_LEFT, AIM_RIGHT, RESET_AIM, VELOCITY_UP, VELOCITY_DOWN, MANUAL, REACTIVATE, BRIEF_OUTTAKE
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
    private Timer transferTimer = new Timer(), stallTimer = new Timer(), telemetryTimer = new Timer(), previousIntake = new Timer(), trollTimer = new Timer();
    private boolean previouslyIntakeStall = false, wasRaised = false, shooter = false, flower = false, adjustable = true, opened = false, scoring = false, manual = false, brief = false;
    public static double targetVelocity = 2120.0, scoringAimOffset = 0.0, audienceAimOffset = 0.0, scoringSpeedOffset = -40.0, audienceSpeedOffset = -40.0;
    public static double telemetryMs = 100;
    public static boolean currents = false;
    private Intake.Mode previousIntakeState;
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

//        double trollDirection = Math.random();
//
//        double trollMultiplier = 20 / trollTimer.seconds() * trollDirection * 30;
//        if (trollMultiplier > 1) {
//            trollMultiplier = 1;
//        }
//        if (trollTimer.seconds() > 80) {
//            trollTimer.reset();
//        }
//
//
//        double trollSpin = Math.random() * 2;
//        if (trollDirection > 0.5) {
//            trollSpin *= -1;
//        }

//        robot.follower.manual(axis(Axis.FORWARD) * trollMultiplier, axis(Axis.STRAFE) * trollMultiplier, axis(Axis.TURN) * trollMultiplier + trollSpin);

        double slowMultiplier = 1;
        robot.follower.manual(axis(Axis.FORWARD) * slowMultiplier, axis(Axis.STRAFE) * slowMultiplier, axis(Axis.TURN) * slowMultiplier);

        Intake.Mode intakeMode = robot.intake.mode;

        boolean audienceSide = robot.pose().y() < 70.75;

        if (pressed(Button.SHOOT)) {
            transferTimer.reset();
            robot.intake.open();
            scoring = true;
            intakeMode = Intake.Mode.STOP;
            opened = true;
        }

        if (transferTimer.seconds() > 1.7 && intakeMode == Intake.Mode.TRANSFER) {
            intakeMode = Intake.Mode.IN;
            robot.intake.close();
            scoring = false;
        }

        if (transferTimer.seconds() > 0.2 && opened && intakeMode == Intake.Mode.STOP) {
            intakeMode = Intake.Mode.TRANSFER;
            opened = false;
        }

        if (pressed(Button.RESET_LOCALIZER))
            robot.follower.localizer.reset();

        if (intakeMode != Intake.Mode.TRANSFER) {
            if (pressed(Button.IN)) {
                intakeMode = ((intakeMode == Intake.Mode.IN || intakeMode == Intake.Mode.SEMI || intakeMode == Intake.Mode.PASSIVE)) ? Intake.Mode.STOP : Intake.Mode.IN;
            } else if (pressed(Button.OUT)) {
                intakeMode = (intakeMode == Intake.Mode.OUT) ? Intake.Mode.STOP : Intake.Mode.OUT;
            }
        }

        switch (intakeMode) {
            case IN:
                robot.intake.in();
//                robot.light.in();
                robot.intake.check();
//                stall();
                break;
            case OUT:
                robot.intake.out();
//                robot.light.out();
                break;
            case STOP:
                robot.intake.stop();
//                robot.light.stop();
                break;
            case PASSIVE:
                robot.intake.passive();
//                robot.light.ready();
                robot.intake.check();
//                stall();
                break;
            case TRANSFER:
                robot.intake.transfer();
                //                robot.light.shoot();
                break;
            case SEMI:
                robot.intake.semi();
//                robot.light.in();
                robot.intake.check();
//                stall();
                break;
        }

        if (pressed(Button.FLOWER)) {
            flower = !flower;
            if (flower)
                adjustable = false;
        }

        if (pressed(Button.BRIEF_OUTTAKE)) {
            previousIntakeState = intakeMode;
            robot.intake.out();
            previousIntake.reset();
            brief = true;
        }

        if (previousIntake.milliseconds() < 1500 && intakeMode == Intake.Mode.OUT && brief) {
            robot.intake.mode = previousIntakeState;
            brief = false;
        }

        if (pressed(Button.REACTIVATE)) {
            previousIntakeState = intakeMode;
            robot.intake.transfer();
            previousIntake.reset();
            brief = true;
        }

        if (previousIntake.milliseconds() < 150 && intakeMode == Intake.Mode.TRANSFER && brief) {
            robot.intake.mode = previousIntakeState;
            brief = false;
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
//            scoringSpeedOffset = 0;
//            audienceSpeedOffset = 0;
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

        if (pressed(Button.VELOCITY_UP)) {
            if (audienceSide) {
                audienceSpeedOffset += 20;
            } else {
                scoringSpeedOffset += 20;
            }
        }

        if (pressed(Button.VELOCITY_DOWN)) {
            if (audienceSide) {
                audienceSpeedOffset -= 20;
            } else {
                scoringSpeedOffset -= 20;
            }
        }

        if (pressed(Button.MANUAL))
            manual = !manual;

        if (pressed(Button.TURRET))
            scoring = !scoring;

        double distance = AimTargets.target(alliance, robot.pose()).distance(robot.pose());

        if (scoring) {
            robot.turret.angle(robot.turret.returnFace(AimTargets.target(alliance, robot.pose()).plus(Pose.zero().withX(audienceSide ? audienceAimOffset : scoringAimOffset)), robot.pose()));
            double speedOffset = audienceSide ? audienceSpeedOffset : scoringSpeedOffset;
            if (manual)
                robot.shooter.target(targetVelocity + speedOffset);
            else
                robot.shooter.regress(distance + speedOffset);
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
            telemetryM.addData("Intake Mode", robot.intake.mode);
            telemetryM.addData("Shooter Velocity", robot.shooter.velocity());
            telemetryM.addData("Target Velocity", robot.shooter.target());
            telemetryM.addData("Shooter Power", robot.shooter.power());
            telemetryM.addData("Distance from  ", distance);
            telemetryM.addData("Scoring Offset", scoringAimOffset);
            telemetryM.addData("Audience Offset", audienceAimOffset);
            telemetryM.addData("Intake Over Current", robot.intake.intakeStalling());
            telemetryM.addData("Transfer Over Current", robot.intake.transferStalling());
            telemetryM.addData("Scoring", scoring);
            telemetryM.addData("Manual", manual);
            telemetryM.addData("Delta X", robot.pose().x() - AimTargets.aim(alliance, robot.pose()).x());
            if (currents)
                telemetryM.addLine(robot.currentBreakdown());
            telemetryM.update();
        }
    }

    public void stop() {
//        robot.light.off();
        super.stop();
    }

    public void stall() {
        if (stallTimer.milliseconds() > Intake.checkMs) {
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
