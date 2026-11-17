package org.firstinspires.ftc.teamcode.OpModes.teleop.test;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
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

    @Override
    public void init() {
        shooter = new Shooter(hardwareMap);
        turret = new Turret(hardwareMap);

        scorer = new noBotScorer(shooter, turret);
    }

    @Override
    public void start() {
        shooter.periodic().schedule();
        turret.periodic().schedule();

        shooter.spinUpCommand().schedule();
    }


    @Override
    public void loop() {

        scorer.periodic(Alliance.RED, new Pose(X, Y, heading));

        telemetry.addData("Shooter Distance (cm)", shooter.getDistance());
        telemetry.addData("shooter velocity", shooter.getCurrentRPM());
        telemetry.addData("shooter target velocity", shooter.getTargetRPM());
        telemetry.addData("hood angle", shooter.getCurrentHoodPosition());
        telemetry.addData("shooter target hood position", shooter.getTargetHoodPosition());
        telemetry.addData("shooter is ready", shooter.isReady());
        telemetry.addLine("======================================================================");
        telemetry.addData("Turret Angle (deg)", turret.getCurrentAngleDegrees());
        telemetry.addData("Turret Angle estiamted (deg)", turret.getEstimatedAngle());
        telemetry.addData("Turret Target Angle (deg)", turret.getTargetAngleDegrees());
        telemetry.addLine("======================================================================");
        telemetry.update();
    }


}
