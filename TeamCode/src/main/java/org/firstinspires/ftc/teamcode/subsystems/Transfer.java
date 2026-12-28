package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.InterruptedBehavior;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.utils.LazyMotor;
import org.firstinspires.ftc.teamcode.utils.LazyServo;

import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.commands.Commands.waitMs;

@Config
public class Transfer {

    /** Hardware components */
    private final LazyMotor transfer;
    private final LazyServo blocker;

    /** State variables */
    public static double transferPower = 1.0; // power for transfer
    public static double disabledPower = 0.0; // power for disabled transfer
    public static double reversePower = -1.0; // power for reverse transfer
    public static double blockerBlock = 0.007; // position for blocker when blocking
    public static double blockerPass = 0.0; // position for blocker when letting balls pass

    public Transfer(HardwareMap hardwareMap) {
        transfer = new LazyMotor(hardwareMap, "transfer");
        transfer.setPowerTolerance(0.05); // since it's a transfer we don't need to be precise with the power
        transfer.setDirection(DcMotorSimple.Direction.REVERSE);

        blocker = new LazyServo(hardwareMap, "blocker");
        blocker.setThreshold(0.05); // since it's a blocker we don't need to be precise with the position
    }

    /** Setters & Getters */
    private void set(double power) { transfer.setPower(power); }
    private void on() { set(transferPower); }
    private void off() { set(disabledPower); }
    private void reverse() { set(reversePower); }

    private void block() { blocker.setPosition(blockerBlock); }
    private void pass() { blocker.setPosition(blockerPass); }

    public double getPower() { return transfer.getPower(); }
    public double getBlockerPosition() { return blocker.getPosition(); }
    public double getCurrent() { return transfer.getCurrent(CurrentUnit.AMPS); }

    /* Commands */
    public Command transferCommand() { return instant(this::on).requiring(transfer); }
    public Command intakeCommand() { return instant(this::block).then(waitMs(250).then(reverseTransferCommand())).requiring(transfer); }
    public Command disableTransferCommand() { return instant(this::off).requiring(transfer); }
    public Command reverseTransferCommand() { return instant(this::reverse).requiring(transfer); }
    public Command blockerBlockCommand() { return instant(this::block).requiring(blocker); }
    public Command blockerPassCommand() { return instant(this::pass).requiring(blocker); }

    public Command shootCommand() {
        return instant(
            () -> pass())
            .then(waitMs(250))
            .then(instant(() -> on()))
            .then(waitMs(2000))
            .then(instant(() -> off()))
            .then(waitMs(500))
            .then(instant(() -> block()))
            .requiring(transfer, blocker)
                .setInterruptedBehavior(InterruptedBehavior.END);
    }
}
