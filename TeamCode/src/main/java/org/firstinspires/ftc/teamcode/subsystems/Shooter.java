package org.firstinspires.ftc.teamcode.subsystems;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.behaviors.InterruptedBehavior;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.utils.LazyMotor;
import org.firstinspires.ftc.teamcode.utils.LazyServo;
import org.firstinspires.ftc.teamcode.utils.math.LookUpTable;

import static com.pedropathing.ivy.commands.Commands.infinite;
import static com.pedropathing.ivy.commands.Commands.instant;

@Config
public class Shooter {

    private final LazyMotor flywheel;
    private final LazyServo hood;
    private LookUpTable lookUpTable;

    public static double kP = 0.0018, kV = 0.0002, kS = 0.045; // TODO tune them according to flywheel
    public static double tolerance = 70; // RPM tolerance for the flywheel to be considered "ready"

    // State variables for the shooter
    private boolean active = false;
    private double targetRPM = 0;
    private double currentRPM = 0;
    private double targetHoodPosition = 0;
    private double distance = 0; // distance to the target, used to look up the target RPM and hood position

    private double currentVoltage = 12; // current battery voltage, used for feedforward control
    public boolean manualControl = false; // whether the shooter is in manual control mode

    public Shooter(HardwareMap hardwareMap) {
        flywheel = new LazyMotor(hardwareMap, "flywheel"); // initialize the flywheel motor
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // set to run without encoder for our own PIDFs control
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        flywheel.setPowerTolerance(0.001); // since it's a flywheel we want to be able to adjust the power very precisely
        flywheel.setDirection(DcMotorSimple.Direction.FORWARD);
        flywheel.setCustomTicksPerRev(28); // since its a bare motor.
        hood = new LazyServo(hardwareMap, "hood"); // initialize the hood servo

        setupLookUpTable(); // setup the lookup table for distance to RPM and hood position
    }

    public Command periodic() {
        return infinite(() -> {
            // Update the target RPM and hood position based on the distance using the lookup table
            if (!manualControl) {
                double[] outputs = lookUpTable.get(distance);
                targetRPM = outputs[0];
                targetHoodPosition = outputs[1];
            }

            currentRPM = flywheel.getVelocityRPM();

            if (active && targetRPM > 0) {
                if (Math.abs(targetRPM - currentRPM) > 100 )
                    flywheel.setPower((targetRPM - currentRPM) > 0 ? 1 : 0); // bang bang
                else
                    flywheel.setPowerCompensated(calculateFlywheelPower(), currentVoltage, 12.0); // TODO change the nominal voltage to whatever it was tuned at.

                hood.setPosition(targetHoodPosition);
            }
            else {
                flywheel.setPower(0.0);
            }
        })
        .requiring(flywheel)
        .setInterruptedBehavior(InterruptedBehavior.SUSPEND);

    }
    public double calculateFlywheelPower() {
        // Calculate the power needed to reach the target RPM using a simple feedforward control
        double error = targetRPM - currentRPM;
        return (kP * error) + (kV * targetRPM) + (kS * Math.signum(targetRPM)); // standard feedforward control calculation
    }

    public boolean isReady(){
        // Check if the flywheel is within a certain tolerance of the target RPM
        return active && (currentRPM > 0) && (Math.abs(targetRPM - currentRPM) <= tolerance);
    }

    private void setupLookUpTable() {
        this.lookUpTable = new LookUpTable(2); // 2 outputs: RPM and hood position
        // Add entries to the lookup table (distance in cm, RPM, hood position)
        lookUpTable.add(61, 2800, 0.42); // 125cm: 3000 RPM, hood position 0.26 for exmaple
        lookUpTable.add(80, 3000, 0.28);
        lookUpTable.add(125, 3100, 0.25);
        lookUpTable.add(175,3280,0.215);
        //TODO find acutal points for the lookuptable
    }

    public Command spinUpCommand() { return instant(() -> setActive(true)); }
    public Command spinDownCommand() { return instant(() -> setActive(false)); }

    // Getters and setters for the shooter state variables
    public boolean isActive() { return active; }
    private void setActive(boolean active) { this.active = active; }
    public double getTargetRPM() { return targetRPM; }
    public void setTargetRPM(double targetRPM) { this.targetRPM = targetRPM; }
    public double getCurrentRPM() { return currentRPM; }
    public double getTargetHoodPosition() { return targetHoodPosition; }
    public double getCurrentHoodPosition() { return hood.getPosition(); }
    public void setTargetHoodPosition(double targetHoodPosition) { this.targetHoodPosition = targetHoodPosition; }
    public double getCurrentVoltage() { return currentVoltage; }
    public void setDistance(double distance) { this.distance = distance; }
    public double getDistance() { return distance; }
    public void setCurrentVoltage(double currentVoltage) { this.currentVoltage = currentVoltage; }
    public double getCurrent () { return flywheel.getCurrent(CurrentUnit.AMPS); }
    public void setManualControl(boolean manualControl) { this.manualControl = manualControl; }
    public boolean isManualControl() { return manualControl; }
}
