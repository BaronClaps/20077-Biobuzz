package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import org.firstinspires.ftc.teamcode.utils.Alliance;

@Config
public class DualTele extends OpMode {

    enum IntakeMode {
        IN, OUT, STOP, SEMI, PASSIVE, TRANSFER
    }

    private final Alliance alliance;
    private MultipleTelemetry telemetryM;
    private Robot robot;
    public static Pose start = new Pose(59, 8, Math.toRadians(90));
    public static Pose resetRed = new Pose(7, 36 + 6.25 + 2, Math.toRadians(0));
    public static Pose resetBlue = new Pose(141.5 - 7, 141.5 - (36 + 6.25 + 2), Math.toRadians(180));
    private IntakeMode intakeMode = IntakeMode.STOP;
    private Timer transferTimer = new Timer(), checkTimer = new Timer(), stallTimer = new Timer(), telemetryTimer = new Timer();
    private boolean previouslyDetected = false, previouslySemi = false, previouslyIntakeStall = false, wasRaised = false, shooter = false, flower = false, adjustable = true, opened = false, turret = false;
    public static double targetVelocity = 2160.0, scoringAimOffset = 0.0, audienceAimOffset = 0.0;
    public static double checkMs = 75, telemetryMs = 100;
    public static boolean currents = false;

    public DualTele(Alliance alliance) {
        this.alliance = alliance;
    }

    @Override
    public void init() {
        robot = new Robot(hardwareMap, alliance);
        robot.pose(start);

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
        robot.follower.manual(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);

        boolean audienceSide = robot.pose().y() < 70.75;

        if (gamepad2.rightBumperWasPressed()) {
            transferTimer.reset();
            robot.intake.open();
            turret = true;
            intakeMode = IntakeMode.STOP;
            opened = true;
        }

        if (transferTimer.seconds() > 1.7 && intakeMode == IntakeMode.TRANSFER) {
            intakeMode = IntakeMode.IN;
            robot.intake.close();
            turret = false;
        }

        if (transferTimer.seconds() > 0.2 && opened && intakeMode == IntakeMode.STOP) {
            intakeMode = IntakeMode.TRANSFER;
            opened = false;
        }

        if (gamepad1.backWasPressed())
            robot.follower.localizer.reset();

        boolean inPressed = gamepad2.leftBumperWasPressed();
        boolean outPressed = gamepad2.leftTriggerWasPressed();

        if (intakeMode != IntakeMode.TRANSFER) {
            if (inPressed) {
                intakeMode = ((intakeMode == IntakeMode.IN || intakeMode == IntakeMode.SEMI || intakeMode == IntakeMode.PASSIVE)) ? IntakeMode.STOP : IntakeMode.IN;
            } else if (outPressed) {
                intakeMode = (intakeMode == IntakeMode.OUT) ? IntakeMode.STOP : IntakeMode.OUT;
            }
        }

        switch (intakeMode) {
            case IN:
                robot.intake.in();
                robot.light.in();
                check();
                stall();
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
                stall();
                break;
            case TRANSFER:
                robot.intake.transfer();
                robot.light.shoot();
                break;
            case SEMI:
                robot.intake.semi();
                robot.light.in();
                check();
                stall();
                break;
        }

        if (gamepad1.rightBumperWasPressed()) {
            flower = !flower;
            if (flower)
                adjustable = false;
        }

        if (gamepad1.leftBumperWasPressed())
            adjustable = !adjustable;

        if (gamepad2.rightTriggerWasPressed())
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
            robot.shooter.target(targetVelocity);
        } else {
            robot.shooter.disable();
        }

        if (gamepad1.xWasPressed()) {
            robot.pose(alliance == Alliance.RED ? resetRed : resetBlue);
            scoringAimOffset = 0;
            audienceAimOffset = 0;
        }

        if (gamepad2.dpadLeftWasPressed()) {
            if (audienceSide) {
                audienceAimOffset -= 5;
            } else {
                scoringAimOffset += 5;
            }
    }

        if (gamepad2.dpadRightWasPressed()) {
            if (audienceSide) {
                audienceAimOffset += 5;
            } else {
                scoringAimOffset -= 5;
            }
        }

        if (gamepad2.xWasPressed()) {
            scoringAimOffset = 0;
            audienceAimOffset = 0;
        }

        if (gamepad2.dpadUpWasPressed())
            targetVelocity += 20;

        if (gamepad2.dpadDownWasPressed())
            targetVelocity -= 20;

        if (gamepad2.aWasPressed())
            turret = !turret;

        if (turret)
            robot.turret.angle(robot.turret.returnFace(AimTargets.target(alliance, robot.pose()).plus(Pose.zero().withX(audienceSide ? audienceAimOffset : scoringAimOffset)), robot.pose()));
        else
            robot.turret.angle(0);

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
            telemetryM.addData("Shooter Hood", robot.shooter.hood());
            telemetryM.addData("Distance from Target", AimTargets.target(alliance, robot.pose()).distance(robot.pose()));
            telemetryM.addData("X & Y from Target", AimTargets.target(alliance, robot.pose()).minus(robot.pose()));
            telemetryM.addData("Scoring Offset", scoringAimOffset);
            telemetryM.addData("Audience Offset", audienceAimOffset);
            telemetryM.addData("Intake Over Current", robot.intake.intakeStalling());
            telemetryM.addData("Transfer Over Current", robot.intake.transferStalling());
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
            if (intakeMode == IntakeMode.PASSIVE || intakeMode == IntakeMode.SEMI || intakeMode == IntakeMode.IN) {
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
}
