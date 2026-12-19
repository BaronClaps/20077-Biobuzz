package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.commands.Commands;
import com.pedropathing.utils.Timer;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.Tele;
import org.firstinspires.ftc.teamcode.utils.Alliance;
import org.firstinspires.ftc.teamcode.utils.CommandOpMode;

public class TwoTip extends CommandOpMode {
    final Alliance alliance;
    TwoTipPaths paths;
    Robot robot;
    Timer stallTimer = new Timer();

    public TwoTip(Alliance alliance) {
        this.alliance = alliance;
    }

    public void init() {
        robot = new Robot(hardwareMap, alliance);
        paths = new TwoTipPaths(robot.follower, alliance);

        robot.pose(paths.start());
        robot.intake.close();
        robot.intake.stop();
        robot.intake.raiseFlower();

        schedule(
                sequential(
                        robot.intake.stop, // the first command starts in init, the rest wait for start
                        instant(() -> {
                            robot.pose(paths.start());
                            robot.aim(paths.aimStart);
                        }),
                        waitMs(2250),
                        shoot(),
                        waitMs(1500),
                        deadline(waitMs(1500), paths.cornerSetup(), robot.intake()),
                        deadline(waitMs(1500), paths.corner()),
                        deadline(waitMs(3000), paths.cornerScore(), instant(() -> robot.aim(paths.aimScore))),
                        shoot(),
                        waitMs(750),
                        deadline(waitMs(2000), paths.flower1Setup(), robot.intake.lowerFlower),
                        deadline(waitMs(2000), paths.flower1()),
                        deadline(waitMs(2500), paths.flower1Score()),
                        shoot(),
                        waitMs(1000),
                        deadline(waitMs(1000), paths.flower2Setup()),
                        deadline(waitMs(3000), paths.flower2(), robot.intake.lowerFlower),
                        deadline(waitMs(3000), paths.flower2Score()),
                        shoot(),
                        waitMs(750),
                        deadline(waitMs(3000), paths.park()),
                        instant(this::holdHere)
                ),
                Commands.infinite(() -> {
                            robot.update();
                            stall();
                            if (robot.pose() != null) {
                                if (alliance == Alliance.RED)
                                    Tele.startRed = robot.pose();
                                else
                                    Tele.startBlue = robot.pose();
                            }
                            robot.speed();
                            robot.shooter.enable();
                            telemetry.addData("pose", robot.pose());
                            telemetry.addData("intake", robot.intake.mode);
                            telemetry.update();
                        }
                )
        );
    }

    @Override
    public void init_loop() {
        robot.update();
        if (gamepad1.xWasPressed()) {
            robot.follower.localizer.reset();
        }
    }

    // Pedro 3 keeps driving at full power when the wall stops it just short of the end
    private void stall() {
        if (!robot.follower.following() || robot.follower.distanceToEndpoint() > 4 || robot.follower.velocity().linSpeed() > 1)
            stallTimer.reset();
        else if (stallTimer.milliseconds() > 250)
            robot.follower.hold(robot.pose().withHeading(robot.follower.currentPath().endPose().heading()));
    }

    // on its own so the next drive can start before the gate closes
    public CommandBuilder shoot() {
        return instant(() -> {
            holdHere();
            schedule(robot.shoot());
        });
    }

    // a timeout only ends the command, the follower keeps driving
    private void holdHere() {
        robot.follower.hold(robot.pose());
    }
}
