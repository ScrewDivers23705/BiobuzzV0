package org.firstinspires.ftc.teamcode.subsystems;

import android.graphics.Color;
import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.InterruptedBehavior;
import com.qualcomm.hardware.rev.RevColorSensorV3;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.utils.LazyMotor;
import org.firstinspires.ftc.teamcode.utils.LazyServo;

import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
enum IntakeState {
    INTAKE,
    REVERSE,
    STOPPED
}
/**
 * Intake subsystem for the robot.
 * This class manages the intake motor and color sensors.
 */
@Config
public class Intake {


    /** Hardware components */
    private final LazyMotor intakeMotor;
    private final LazyServo rampServo;
    private final RevColorSensorV3 colorSensor;
    /** State variables */
    public static double intakePower = 1.0; // power for intake
    public static double disabledPower = 0.0; // power for disabled intake
    public static double reversePower = -1.0; // power for reverse intake
    public static double rampLowered = 0.0; // position for ramp lowered
    public static double rampRaised = 1.0; // position for ramp raised
    private int loopCounter = 0; // loop counter for periodic checks
    public float[] hsvValues = new float[3];
    public String colorString = "Unknown";

    private IntakeState intakeState = IntakeState.STOPPED; // current state of the intake
    /** Sensor variables */

    public Intake(HardwareMap hardwareMap) {
        intakeMotor = new LazyMotor(hardwareMap, "intake");
        intakeMotor.setPowerTolerance(0.05); // since it's an intake we don't need to be precise with the power
        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        rampServo = new LazyServo(hardwareMap, "ramp");

        colorSensor = hardwareMap.get(RevColorSensorV3.class, "color");
    }
    private void set(double power) {
        intakeMotor.setPower(power);
    }
    private void intake() {intakeState = IntakeState.INTAKE;set(intakePower);}
    private void stop() {intakeState = IntakeState.STOPPED;}
    private void reverse() {intakeState = IntakeState.REVERSE;}
    private void raiseRamp() {
        rampServo.setPosition(rampRaised);
    }
    private void lowerRamp() {
        rampServo.setPosition(rampLowered);
    }

    /**
     * Checks if an object is detected by either of the color sensors.
     * @return true if an object is detected, false otherwise
     */

    public Command periodic() {
    return infinite(() -> {
        loopCounter++;
        if (loopCounter % 20 == 0 && intakeState != IntakeState.STOPPED) { // check possession every 20 loops while intake is running
            checkPosssion();
        }

        switch(intakeState) {
            case INTAKE:
                set(intakePower);
                break;
            case REVERSE:
                set(reversePower);
                break;
            case STOPPED:
                set(disabledPower);
                break;
            default:
                set(disabledPower);
                break;
        }
    })
    .requiring(intakeMotor)
    .setInterruptedBehavior(InterruptedBehavior.SUSPEND);
    }
    public void checkPosssion(){
        boolean hadPollen = (hsvValues[0] >= 35 && hsvValues[0] <= 85); // check if had pollen last loop too or currently intaking

        Color.colorToHSV(colorSensor.getNormalizedColors().toColor(), hsvValues);

        float hue = hsvValues[0];
        float saturation = hsvValues[1];
        float value = hsvValues[2];

        colorString = "NONE";
        intakeState = IntakeState.INTAKE; // default to intake if no color detected

        if (saturation < 0.35 || value < 0.005) return;

        if (hue < 25 || hue > 335) {
            colorString = "Red";
            intakeState = IntakeState.REVERSE; // reverse if has red nectar
        }
        else if (hue >= 190 && hue <= 265) {
            colorString = "Blue";
            intakeState = IntakeState.REVERSE; // reverse if has blue nectar
        }
        else if (hue >= 35 && hue <= 85 && hadPollen) {
            colorString = "YELLOW";
            intakeState = IntakeState.STOPPED; // stop if already has 4 pollen
        }
    }
    public String getState() { return intakeState.toString(); }

    public Command intakeCommand() {
        return instant(this::intake).requiring(intakeMotor);
    }
    public Command intakeFlowerCommand() {
        return parallel(instant(this::intake).requiring(intakeMotor), instant(this::lowerRamp).requiring(rampServo));
    }
    public Command reverseCommand() {
        return instant(this::reverse);
    }
    public Command stopCommand() {
        return instant(this::stop);
    }
    public Command raiseRampCommand() {
        return instant(this::raiseRamp).requiring(rampServo);
    }
    public Command lowerRampCommand() {
        return instant(this::lowerRamp).requiring(rampServo);
    }

    public double getCurrent() {
        return intakeMotor.getCurrent(CurrentUnit.AMPS);
    }
    public Command feedCommand() { // feed command for the shooting sequence
        return instant( () ->
                 waitMs(250))
                .then(intakeCommand())
                .then(waitMs(2000))
                .then(stopCommand())
                .setInterruptedBehavior(InterruptedBehavior.END);
    }
}
