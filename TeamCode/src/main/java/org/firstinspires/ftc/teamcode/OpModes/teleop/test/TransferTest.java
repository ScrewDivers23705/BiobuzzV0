package org.firstinspires.ftc.teamcode.OpModes.teleop.test;

import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.subsystems.Intake;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Transfer;

import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;

@TeleOp(name = "Transfer Test", group = "test")
public class TransferTest extends OpMode {
    Transfer transfer;
    Intake intake;
    Shooter shooter;

    public void init(){
        transfer = new Transfer(hardwareMap);
        intake = new Intake(hardwareMap);
        shooter = new Shooter(hardwareMap);
        shooter.setDistance(130);
    }
    public void start(){
        transfer.disableTransferCommand().schedule();
        intake.stopCommand().schedule();
        intake.periodic().schedule();
        shooter.spinDownCommand().schedule();
        shooter.periodic().schedule();
    }

    public void loop(){
        if(gamepad1.triangleWasPressed()){
            transfer.transferCommand().schedule();
        }
        if(gamepad1.crossWasPressed()){
            transfer.disableTransferCommand().schedule();
        }
        if(gamepad1.squareWasPressed()){
            transfer.reverseTransferCommand().schedule();
        }

        if (gamepad1.dpadUpWasPressed()) {
            intake.intakeCommand().schedule();
        }
        if (gamepad1.dpadDownWasPressed()) {
            intake.stopCommand().schedule();
        }
        if (gamepad1.dpadLeftWasPressed()) {
            intake.reverseCommand().schedule();
        }
        if (gamepad1.rightTriggerWasPressed()) {
            shooter.spinUpCommand().schedule();
        }
        if (gamepad1.leftTriggerWasPressed()) {
            shooter.spinDownCommand().schedule();
        }
        if (gamepad1.leftBumperWasPressed()) {
            transfer.blockerPassCommand().schedule();
        }
        if (gamepad1.rightBumperWasPressed()) {
            transfer.blockerBlockCommand().schedule();
        }
        if (gamepad1.dpadUpWasPressed()) { intake.raiseRampCommand().schedule(); }
        if (gamepad1.dpadDownWasPressed()) { intake.lowerRampCommand().schedule(); }

        if (gamepad1.touchpadWasPressed()) {
            sequential(
                    shooter.spinUpCommand(),
                    waitMs(2000),
                    parallel(
                        intake.feedCommand(),
                        transfer.shootCommand()
                    )
            ).schedule();
        }


        telemetry.addData("transfer current ", transfer.getPower());
        telemetry.addData("intake current ", intake.getCurrent());
        telemetry.addData("shooter current", shooter.getCurrent());
        telemetry.addData("shooter rpm", shooter.getCurrentRPM());
        telemetry.addData("intake hue", intake.hsvValues[0]);
        telemetry.addData("intake satu", intake.hsvValues[1]);
        telemetry.addData("intake val", intake.hsvValues[2]);
        telemetry.addData("intake distance", intake.colorString);

        Scheduler.execute();
        telemetry.update();
    }
}

