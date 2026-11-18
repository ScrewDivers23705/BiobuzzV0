package org.firstinspires.ftc.teamcode.OpModes.teleop.test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import gay.zharel.fateweaver.flight.FateFtcTelemetry;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.utils.Alliance;
import org.firstinspires.ftc.teamcode.utils.noBotScorer;

@Config
@TeleOp(name = "Scorer Test", group = "test")
public class scorerTest extends OpMode {
    private Shooter shooter;
    private Turret turret;
    private noBotScorer scorer;

    public static double X = 0;
    public static double Y = 0;
    public static double heading = 0;

    public static double RPM = 0;
    public static double hoodPosition = 0;

    @Override
    public void init() {
        Scheduler.reset();

        shooter = new Shooter(hardwareMap);
        turret = new Turret(hardwareMap);

        shooter.setManualControl(true);

        scorer = new noBotScorer(shooter, turret);

        telemetry = new MultipleTelemetry(
                super.telemetry,
                FtcDashboard.getInstance().getTelemetry(),
                FateFtcTelemetry.INSTANCE
        );
    }

    @Override
    public void start() {
        shooter.periodic().schedule();
        turret.periodic().schedule();
    }


    @Override
    public void loop() {
        Scheduler.execute();

        scorer.periodic(Alliance.RED, new Pose(X, Y, heading));

        shooter.setTargetRPM(RPM);
        shooter.setTargetHoodPosition(hoodPosition);

        if (gamepad1.rightBumperWasPressed()) {
            scorer.shootCommand().schedule();
        }

        telemetry.addData("Shooter Distance (cm)", shooter.getDistance());
        telemetry.addData("RPM: ", shooter.getCurrentRPM());
        telemetry.addData("target RPM: ", shooter.getTargetRPM());
        telemetry.addData("hood position: ", shooter.getTargetHoodPosition());
        telemetry.addData("Current (Amps): ", shooter.getCurrent());
        telemetry.addData("Current Voltage (V): ", shooter.getCurrentVoltage());
        telemetry.addData("control", shooter.isManualControl());
        telemetry.addData("Calculated Power", shooter.calculateFlywheelPower());
        telemetry.addData("Active", shooter.isActive());
        telemetry.addLine("======================================================================");
        telemetry.addData("Turret Angle (deg)", turret.getCurrentAngleDegrees());
        telemetry.addData("Turret Angle estiamted (deg)", turret.getEstimatedAngle());
        telemetry.addData("Turret Target Angle (deg)", turret.getTargetAngleDegrees());
        telemetry.addLine("======================================================================");
        telemetry.update();
    }


}
