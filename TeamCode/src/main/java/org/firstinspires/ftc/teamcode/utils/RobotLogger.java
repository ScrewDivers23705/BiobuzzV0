package org.firstinspires.ftc.teamcode.utils;

import com.pedropathing.math.Pose;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;
import org.firstinspires.ftc.teamcode.Robot;
import gay.zharel.fateweaver.telemetry.Fate;

public class RobotLogger {
    private final Robot robot;

    private boolean logIntake = false;
    private boolean logShooter = false;
    private boolean logTurret = false;
    private boolean logScorer = false;
    private boolean logFollower = false;
    private boolean logTransfer = false;
    private boolean logCurrent = false;

    public RobotLogger(Robot robot) {
        this.robot = robot;
    }

    private void updateIntake() {
        Fate.log("Intake/State", robot.intake.getState());
        Fate.log("Intake/Current", robot.intake.getCurrent());
        Fate.log("Intake/Color/name", robot.intake.colorString);
        Fate.log("Intake/Color/Hue", robot.intake.hsvValues[0]);
        Fate.log("Intake/Color/Saturation", robot.intake.hsvValues[1]);
        Fate.log("Intake/Color/Value", robot.intake.hsvValues[2]);
    }
    private void updateTransfer() {
        Fate.log("Transfer/Power", robot.transfer.getPower());
        Fate.log("Transfer/BlockerPosition", robot.transfer.getBlockerPosition());
    }
    private void updateShooter() {
        Fate.log("Shooter/Active", robot.shooter.isActive());
        Fate.log("Shooter/TargetRPM", robot.shooter.getTargetRPM());
        Fate.log("Shooter/CurrentRPM", robot.shooter.getCurrentRPM());
        Fate.log("Shooter/TargetHoodPosition", robot.shooter.getTargetHoodPosition());
        Fate.log("Shooter/hoodPosition", robot.shooter.getCurrentHoodPosition());
    }
    private void updateTurret() {
        Fate.log("Turret/TargetAngle", robot.turret.getTargetAngleDegrees());
        Fate.log("Turret/CurrentAngle", robot.turret.getCurrentAngleDegrees());
        Fate.log("Turret/EstimatedAngle", robot.turret.getEstimatedAngle());
        Fate.log("Turret/Ready", robot.turret.isReady());
    }
    private void updateScorer() {
        Fate.log("Scorer/DistanceToHive", robot.scorer.getDistanceCm());
        Fate.log("Scorer/TurretAngle", robot.scorer.getTurretAngleDeg());
        Fate.log("Scorer/VirtualRobotPosition/x", robot.scorer.getVirtualPosition().elements[0]);
        Fate.log("Scorer/VirtualRobotPosition/y", robot.scorer.getVirtualPosition().elements[1]);
        Fate.log("Scorer/HivePosition/x", robot.scorer.getHivePosition().elements[0]);
        Fate.log("Scorer/HivePosition/y", robot.scorer.getHivePosition().elements[1]);
    }
    private void updateFollower() {
        Fate.log("Follower/Pose/x", robot.follower.pose().x());
        Fate.log("Follower/Pose/y", robot.follower.pose().y());
        Fate.log("Follower/Pose/heading", robot.follower.pose().heading());
        Fate.log("Follower/Pose/robot", new Pose(robot.follower.pose().x() * 0.0254,robot.follower.pose().y() * 0.0254, robot.follower.pose().heading()));

    }
    private void updateCurrent() {
        Fate.log("Current/Voltage", robot.voltage);
        Fate.log("Current/Flywheel", robot.shooter.getCurrent());
        Fate.log("Current/Intake", robot.intake.getCurrent());
    }
    public void updateLoopTime() {
        Fate.log("Frequency (Hz)", robot.getFrequency());
    }

    public void update() {
        Fate.log("Alliance", robot.alliance.toString());

        if (logIntake) updateIntake();
        if (logTransfer) updateTransfer();
        if (logShooter) updateShooter();
        if (logTurret) updateTurret();
        if (logScorer) updateScorer();
        if (logFollower) updateFollower();
        if (logCurrent) updateCurrent();
        updateLoopTime();
    }

    public void setIntakeLogging(boolean log) { logIntake = log; }
    public void setTransferLogging(boolean log) { logTransfer = log; }
    public void setShooterLogging(boolean log) { logShooter = log; }
    public void setTurretLogging(boolean log) { logTurret = log; }
    public void setScorerLogging(boolean log) { logScorer = log; }
    public void setFollowerLogging(boolean log) { logFollower = log; }
    public void setCurrentLogging(boolean log) { logCurrent = log; }

}
