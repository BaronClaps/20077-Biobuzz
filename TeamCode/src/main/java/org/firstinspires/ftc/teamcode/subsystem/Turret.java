package org.firstinspires.ftc.teamcode.subsystem;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PwmControl;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.ServoImplEx;

import static com.pedropathing.utils.Angle.normalizeSigned;

@Config
public class Turret {
    private final ServoImplEx left, right;
    private double pwm = 1510;
    private static final double ppr = 2000 / Math.toRadians(355);
    public static final double center = 1510;

    // forward is +, left is +
    public static double pivotForward = -1.26, pivotLeft = 0;

    public Turret(HardwareMap hardwareMap) {
        left = hardwareMap.get(ServoImplEx.class, "leftTurret");
        right = hardwareMap.get(ServoImplEx.class, "rightTurret");

        left.setPwmRange(new PwmControl.PwmRange(500, 2500));
        right.setPwmRange(new PwmControl.PwmRange(500, 2500));

        left.setDirection(Servo.Direction.FORWARD);
        right.setDirection(Servo.Direction.REVERSE);
    }

    public void pwm(double pwm) {
        pwm = Math.max(500, Math.min(2500, pwm));
        this.pwm = pwm;
        double position = (pwm - 500) / 2000; // setPulseWidth ignores the right servo's REVERSE
        left.setPosition(position);
        right.setPosition(position);
    }

    public double pwm() {
        return pwm;
    }

    public void manual(double increment) {
        pwm(pwm() + increment);
    }

    public double angle() {
        return normalizeSigned((pwm() - center) / ppr);
    }

    public void angle(double radians) {
        pwm(center + ppr * radians);
    }

    public void face(Pose targetPose, Pose robotPose) {
        angle(returnFace(targetPose, robotPose));
    }

    public Pose pivot(Pose robotPose) {
        double heading = robotPose.heading();
        double pivotX = robotPose.x() + pivotForward * Math.cos(heading) - pivotLeft * Math.sin(heading);
        double pivotY = robotPose.y() + pivotForward * Math.sin(heading) + pivotLeft * Math.cos(heading);
        return new Pose(pivotX, pivotY, heading);
    }

    public double returnFace(Pose targetPose, Pose robotPose) {
        Pose pivot = pivot(robotPose);
        double angleToTargetFromCenter = Math.atan2(targetPose.y() - pivot.y(), targetPose.x() - pivot.x());
        return normalizeSigned(angleToTargetFromCenter - robotPose.heading());
    }
}
