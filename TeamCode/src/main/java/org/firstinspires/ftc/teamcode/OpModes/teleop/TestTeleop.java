package org.firstinspires.ftc.teamcode.OpModes.teleop;

import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.OpModes.CommandOpMode;

@TeleOp(name = "Test Teleop", group = "Test")
public class TestTeleop extends CommandOpMode {

    @Override
    public void init() {
        super.init();
        robot.follower.setPose(new Pose(8,8)); // set the robot's pose to the end pose from autonomous
    }

    @Override
    public void loop() {
        commandLoop(() -> {

            // manual drive using pedro
            //ManualDrive.driveOrHold(robot.follower, -gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x); // manually drive the robot using pedro

            robot.follower.manual(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);

            // commands to intake/outtake
            if (gamepad1.leftBumperWasPressed()) {
                if (robot.intake.getState().equals("INTAKE")) {
                    robot.intake.stopCommand().schedule();
                    robot.transfer.disableTransferCommand().schedule();
                }
                else {
                    robot.intake.intakeCommand().schedule();
                    robot.transfer.intakeCommand().schedule();
                }
            }
            if (gamepad1.leftTriggerWasPressed()) {
                if (robot.intake.getState().equals("REVERSE")) {
                    robot.intake.stopCommand().schedule();
                    robot.transfer.disableTransferCommand().schedule();
                } else {
                    robot.intake.reverseCommand().schedule();
                    robot.transfer.reverseTransferCommand().schedule();
                }
            }
            if (gamepad1.dpadUpWasPressed()) { robot.intake.raiseRampCommand().schedule(); }
            if (gamepad1.dpadDownWasPressed()) { robot.intake.lowerRampCommand().schedule(); }

            // commands to shoot
            if (gamepad1.rightTriggerWasPressed()) { robot.scorer.shootCommand().schedule(); }
            if (gamepad1.triangleWasPressed()) { robot.shooter.spinDownCommand().schedule(); }
            if  (gamepad1.leftTriggerWasPressed()) {
                if (robot.follower.pose().y() < 70.5)
                    robot.follower.setPose(new Pose(58, 8, 0));
                else
                    robot.follower.setPose(new Pose(58, 136, 0));
                robot.scorer.shootCommand().schedule();
            }

            telemetry.addData("Shooter RPM", robot.shooter.getCurrentRPM());
            telemetry.addData("Shooter Hood Position", robot.shooter.getCurrentHoodPosition());
            telemetry.addData("Shooter Target RPM", robot.shooter.getTargetRPM());
            if (Math.abs(robot.shooter.getCurrentRPM() - robot.shooter.getTargetRPM()) < 50)
                gamepad1.rumble(100);
        });
    }
}
