package org.firstinspires.ftc.teamcode.OpModes.teleop.test;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import gay.zharel.fateweaver.flight.FateFtcTelemetry;
import gay.zharel.fateweaver.telemetry.Fate;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.utils.Alliance;
import org.firstinspires.ftc.teamcode.utils.noBotScorer;

import static org.firstinspires.ftc.teamcode.pedro.Constants.create;

@Config
@TeleOp(name = "Scorer Test", group = "test")
public class scorerTest extends OpMode {
    private Shooter shooter;
    private Turret turret;
    private Follower follower;
    private noBotScorer scorer;

    public static double X = 0;
    public static double Y = 0;
    public static double heading = 0;

    public static double RPM = 0;
    public static double hoodPosition = 0;

    private final Timer loop = new Timer();  // make timer object for looptime calculation
    public double loops = 0, lastLoop = 0, loopTime = 1; // make loopTime values for calculation


    @Override
    public void init() {
        Scheduler.reset();

        shooter = new Shooter(hardwareMap);
        turret = new Turret(hardwareMap);
        follower = create(hardwareMap);
        shooter.setManualControl(true);

        follower.setPose(new Pose(5,8,0));

        scorer = new noBotScorer(shooter, turret, follower);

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

        loops++;

        if (lastLoop == 0) {
            lastLoop = loop.milliseconds();
        }

        if (loops >= 25) { // only calculate looptime after 25 loops to avoid initial startup lag
            double curTime = loop.milliseconds(); // get the current time in milliseconds
            loopTime = (curTime - lastLoop) / loops; // calculate the average looptime in milliseconds
            lastLoop = curTime; // set lastLoop to the current time for the next calculation
            loops = 0; // reset loops for the next calculation
        }

        //ManualDrive.driveOrHold(follower, -gamepad1.left_stick_y, -gamepad1.left_stick_x, gamepad1.right_stick_x);

        scorer.periodic(Alliance.RED);

        shooter.setTargetRPM(RPM);
        shooter.setTargetHoodPosition(hoodPosition);

        if (gamepad1.dpad_up) { shooter.spinUpCommand().schedule(); }
        if (gamepad1.dpad_down) { shooter.spinDownCommand().schedule(); }


        if (gamepad1.rightBumperWasPressed()) {
            scorer.shootCommand().schedule();
        }


        telemetry.addData("looptime", loopTime);
        telemetry.addData("looptime (hz)", 1000 / loopTime );
        telemetry.addLine("======================================================================");
        telemetry.addData("Shooter Distance (cm)", shooter.getDistance());
        telemetry.addData("RPM: ", shooter.getCurrentRPM());
        telemetry.addData("target RPM: ", shooter.getTargetRPM());
        telemetry.addData("hood position: ", shooter.getTargetHoodPosition());
        telemetry.addData("Current (Amps): ", shooter.getCurrent());
        telemetry.addData("Current Voltage (V): ", shooter.getCurrentVoltage());
        telemetry.addData("control", shooter.isManualControl());
        telemetry.addData("Calculated Power", shooter.calculateFlywheelPower());
        telemetry.addData("Active", shooter.isActive());
        telemetry.addData("Is Ready", shooter.isReady());
        telemetry.addLine("======================================================================");
        telemetry.addData("Turret Angle (deg)", turret.getCurrentAngleDegrees());
        telemetry.addData("Turret Angle estiamted (deg)", turret.getEstimatedAngle());
        telemetry.addData("Turret Target Angle (deg)", turret.getTargetAngleDegrees());
        telemetry.addLine("======================================================================");
        telemetry.addData("Pose (X)", follower.pose().x());
        telemetry.addData("Pose (Y)", follower.pose().y());
        telemetry.addData("Pose (heading)", follower.pose().heading());
        telemetry.addLine("======================================================================");

        telemetry.update();
        follower.update();

        Fate.log("current RPM:", shooter.getCurrentRPM());
        Fate.log("Target RPM:", shooter.getTargetRPM());
        Fate.log("X", follower.pose().x());
        Fate.log("Y", follower.pose().y());
        Fate.log("heading", follower.pose().heading());
    }


}
