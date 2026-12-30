package org.firstinspires.ftc.teamcode.OpModes.utility;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import org.firstinspires.ftc.teamcode.OpModes.CommandOpMode;
import org.slf4j.Logger;
import org.slf4j.LoggerFactory;

@Config
@Utility(name = "Shooter calibration")
public class LookUpCalibration extends CommandOpMode {

    public static double RPM = 0;
    public static double hoodAngle = 0.3;
    public static double currentRPM = 0;

    @Override
    public void init() {
        super.init();
        robot.follower.setPose(new Pose(58,35,0)); // set the robot's pose to the end pose from autonomous
        robot.shooter.setManualControl(true);

        logger.setCurrentLogging(false);
        logger.setFollowerLogging(true);
        logger.setIntakeLogging(false);
        logger.setShooterLogging(true);
        logger.setTransferLogging(false);
        logger.setTurretLogging(false);
    }

    @Override
    public void loop() {
        commandLoop(() -> {
            robot.shooter.setTargetRPM(RPM);
            robot.shooter.setTargetHoodPosition(hoodAngle);

            // manual drive using pedro
            ManualDrive.driveOrHold(robot.follower, -gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x); // manually drive the robot using pedro

            // commands to intake/outtake
            if (gamepad1.leftBumperWasPressed()) {
                if (robot.intake.getState().equals("INTAKE")) {
                    robot.intake.stopCommand().schedule();
                    robot.transfer.disableTransferCommand().schedule();
                }
                else {
                    robot.intake.intakeCommand().schedule();
                    robot.transfer.intakeCommand().schedule();
                    robot.transfer.blockerPassCommand().schedule();
                }
            }
            if (gamepad1.leftTriggerWasPressed()) {
                if (robot.intake.getState().equals("REVERSE")) {
                    robot.intake.stopCommand().schedule();
                    robot.transfer.disableTransferCommand().schedule();
                }
                else {
                    robot.intake.reverseCommand().schedule();
                    robot.transfer.reverseTransferCommand().schedule();
                }
            }

            // commands to shoot
            if (gamepad1.rightTriggerWasPressed()) { robot.scorer.shootCommand().schedule(); }
            if (gamepad1.triangleWasPressed()) { robot.shooter.spinDownCommand().schedule(); }

            currentRPM = robot.shooter.getCurrentRPM();

            telemetry.addData("RPM", RPM);
            telemetry.addData("Current RPM", currentRPM);
            telemetry.addData("Hood Angle", hoodAngle);
            telemetry.addData("Pose(x)", robot.follower.pose().x());
            telemetry.addData("Pose(y)", robot.follower.pose().y());
            telemetry.addData("Turret angle", robot.scorer.getTurretAngleDeg());
        });

    }
}
