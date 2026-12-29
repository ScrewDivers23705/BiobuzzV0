package org.firstinspires.ftc.teamcode.OpModes.teleop;

import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.OpModes.CommandOpMode;
import org.firstinspires.ftc.teamcode.Robot;


@TeleOp(name = "Main Teleop", group = "Comp")
public class MainTeleop extends CommandOpMode {

    @Override
    public void init() {
        super.init();

        robot.follower.setPose(Robot.endPose); // set the robot's pose to the end pose from autonomous

    }

    @Override
    public void loop() {
        commandLoop(() -> {

            // manual drive using pedro
            //ManualDrive.driveOrHold(robot.follower, -gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x); // manually drive the robot using pedro
            robot.follower.manual(-gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);

            // commands to intake/outtake
            {
                /*
                if (gamepad2.rightBumperWasPressed()) {
                    if (robot.intake.getState().equals("INTAKE")) {
                        robot.intake.stopCommand().schedule();
                        robot.transfer.disableTransferCommand().schedule();
                    } else {
                        robot.intake.intakeCommand().schedule();
                        robot.transfer.intakeCommand().schedule();
                    }
                }
                if (gamepad2.leftBumperWasPressed()) {
                    if (robot.intake.getState().equals("REVERSE")) {
                        robot.intake.stopCommand().schedule();
                        robot.transfer.disableTransferCommand().schedule();
                    } else {
                        robot.intake.reverseCommand().schedule();

                        robot.transfer.reverseTransferCommand().schedule();
                    }
                }*/
                if (gamepad2.rightBumperWasPressed()) {
                    robot.intake.intakeCommand().schedule();
                    robot.transfer.intakeCommand().schedule();
                }
                if (gamepad2.rightBumperWasReleased()) {
                    robot.intake.stopCommand().schedule();
                    robot.transfer.disableTransferCommand().schedule();
                }
                if (gamepad2.leftBumperWasPressed()) {
                    robot.intake.reverseCommand().schedule();
                    robot.transfer.reverseTransferCommand().schedule();
                }
                if (gamepad2.leftBumperWasReleased()) {
                    robot.intake.stopCommand().schedule();
                    robot.transfer.disableTransferCommand().schedule();
                }
            }
            if (gamepad2.dpadUpWasPressed()) { robot.intake.raiseRampCommand().schedule(); }
            if (gamepad2.dpadDownWasPressed()) { robot.intake.lowerRampCommand().schedule(); }

            if (gamepad1.leftTriggerWasPressed())
                robot.turret.periodic().cancel();

            // commands to relocalize
            {
                if (gamepad1.dpadRightWasPressed()) {robot.follower.setPose(new Pose(9.1,7.5,0));} // Red garden
                if (gamepad1.dpadLeftWasPressed()) {robot.follower.setPose(new Pose(9.1,133.5,0));} // Red top
                if (gamepad1.dpadUpWasPressed()) {robot.follower.setPose(new Pose(132.5,133.5,Math.PI));} // Blue garden
                if (gamepad1.dpadDownWasPressed()) {robot.follower.setPose(new Pose(132.5,7.5,Math.PI));} // Blue bottom

                if (gamepad2.dpadLeftWasPressed()) {robot.turret.increaseOffset(1);} // increase turret offset by 1 degree
                if (gamepad2.dpadRightWasPressed()) {robot.turret.increaseOffset(-1);} // decrease turret offset by 1 degree
            }

            // commands to shoot
            if (gamepad1.rightTriggerWasPressed()) { robot.scorer.shootCommand().schedule(); }
            if (gamepad1.leftTriggerWasPressed()) { robot.scorer.shootCommand().cancel(); }
            if (gamepad2.triangleWasPressed()) { robot.shooter.spinDownCommand().schedule(); }

            telemetry.addData("pose(x)", robot.follower.pose().x());
            telemetry.addData("pose(y)", robot.follower.pose().y());
        });
    }
}
