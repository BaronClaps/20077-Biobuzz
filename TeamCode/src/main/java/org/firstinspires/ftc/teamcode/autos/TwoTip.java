package org.firstinspires.ftc.teamcode.autos;

import static com.pedropathing.ivy.commands.Commands.conditional;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.commands.Commands.waitUntil;
import static com.pedropathing.ivy.groups.Groups.sequential;

import com.pedropathing.ivy.CommandBuilder;
import com.pedropathing.ivy.commands.Commands;

import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.Tele;
import org.firstinspires.ftc.teamcode.subsystem.Husky;
import org.firstinspires.ftc.teamcode.utils.Alliance;
import org.firstinspires.ftc.teamcode.utils.CommandOpMode;

public class TwoTip extends CommandOpMode {
    final Alliance alliance;
    TwoTipPaths paths;
    Robot robot;
    //    Husky husky;
    boolean check = false;
    double angle = -117;

    public TwoTip(Alliance alliance) {
        this.alliance = alliance;
    }

    public void init() {
        robot = new Robot(hardwareMap, alliance);
        paths = new TwoTipPaths(robot.follower, alliance);
//        husky = new Husky(hardwareMap);

        robot.pose(paths.start());
        robot.shooter.disable();
        robot.turret.angle(Math.toRadians(angle));
        robot.intake.close();
        robot.intake.stop();
        robot.intake.lowerAdjustable();

        robot.intake.raiseFlower();

        schedule(
                sequential(
                        waitMs(1),
                        setup(2180, 0.45, angle),
                        instant(() -> robot.pose(paths.start())),
                        waitUntil(() -> robot.shooter.atTarget())
                                .raceWith(waitMs(2500)),
                        robot.shoot(),
//                        robot.shoot(),
                        robot.intake(),
                        robot.intake.raiseAdjustable,
                        paths.spike()
                                .raceWith(waitMs(2000)),
                        setup(2180, 0.455, 35),
                        paths.park1()
                                .with(waitMs(250).then(check()))
                                .raceWith(waitMs(2000)),
                        waitMs(500),
                        paths.spikeShoot()
                                .raceWith(waitMs(5000)),
                        noCheck(),
                        waitMs(500),
                        robot.shoot(),
                        robot.intake.raiseAdjustable,
                        robot.intake(),
                        setup(2180, 0.455, 35),
                        paths.flower1()
                                .with(
                                        waitMs(750)
                                                .then(robot.intake.lowerFlower)
                                )
                                .raceWith(waitMs(3000)),
                        setup(2180, 0.455, 35),
                        waitMs(2000),
                        paths.flower1Shoot()
                                .with(
                                        waitMs(250)
                                                .then(check())
                                )
                                .raceWith(waitMs(2000)),
                        robot.intake.lowerAdjustable,
                        noCheck(),
                        robot.shoot(),
                        robot.intake.raiseAdjustable,
                        robot.intake(),
                        paths.flower2()
                                .with(
                                        waitUntil(() -> robot.follower.completion() > 0.2)
                                                .then(
                                                        robot.intake.raiseAdjustable
                                                ),
                                        waitUntil(() -> robot.follower.completion() > 0.8)
                                                .then(
                                                        robot.intake.raiseAdjustable,
                                                        robot.intake.lowerFlower
                                                )
                                )
                                .raceWith(waitMs(5000)),
                        waitMs(2000),
                        setup(2180, 0.455, 35),
                        paths.score()
                                .with(
                                        waitUntil(() -> robot.follower.completion() > 0.3)
                                                .then(
                                                        robot.intake.raiseAdjustable,
                                                        robot.intake.raiseFlower
                                                ),
                                        waitMs(250)
                                                .then(check())
                                )
                                .raceWith(waitMs(5000)),
//                        robot.intake.lowerAdjustable,
//                        waitMs(1000),
//                        conditional(
////                                husky::tipped,
////                                sequential(
////                                        paths.scanPark()
////                                                .with(
////                                                        robot.intake.raiseFlower,
////                                                        robot.intake.raiseAdjustable,
////                                                        robot.intake.stop,
////                                                        robot.shooter.disable
////                                                )
////                                                .raceWith(waitMs(2000))
////
////                                ),
                        noCheck(),
                        sequential(
                                waitMs(500),
                                robot.shoot(),
                                paths.park2()
                                        .with(
                                                robot.intake.raiseFlower,
                                                robot.intake.raiseAdjustable,
                                                robot.intake.stop,
                                                robot.shooter.disable
                                        )
                                        .raceWith(waitMs(2000))
                        )
//                        )
                ),
                Commands.infinite(() -> {
                            robot.update();
                            if (check) {
                                robot.intake.check();
                            }
                            robot.shooter.enable();
                            telemetry.addData("pose", robot.pose());
                            telemetry.addData("intake", robot.intake.mode);
//                            telemetry.addData("#", husky.tagsVisible());
//                            telemetry.addData("tipped", husky.tipped());
                            telemetry.update();
                        }
                )
        );
    }

    @Override
    public void init_loop() {
        if (gamepad1.xWasPressed()) {
            robot.follower.localizer.reset();
        }

        if (gamepad1.dpadLeftWasPressed())
            angle += 2;

        if (gamepad1.dpadRightWasPressed())
            angle -= 2;

        robot.turret.angle(Math.toRadians(angle));
    }

    public CommandBuilder setup(double velocity, double hood, double degrees) {
        return Commands.instant(() -> {
            robot.shooter.hood(hood);
            robot.shooter.target(velocity);
            robot.turret.angle(Math.toRadians(degrees));
        });
    }

    public void stop() {
        Tele.start = robot.pose();
        super.stop();
    }

    public CommandBuilder check() {
        return instant(() -> check = true);
    }

    public CommandBuilder noCheck() {
        return instant(() -> check = false);
    }
}