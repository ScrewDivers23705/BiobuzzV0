package org.firstinspires.ftc.teamcode.OpModes;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import gay.zharel.fateweaver.flight.FateFtcTelemetry;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.utils.Alliance;
import org.firstinspires.ftc.teamcode.utils.RobotLogger;
import org.slf4j.Logger;
import org.slf4j.LoggerFactory;

public abstract class CommandOpMode extends OpMode {
    private static final Logger log = LoggerFactory.getLogger(CommandOpMode.class);
    protected Robot robot;
    protected RobotLogger logger;
    private static Alliance alliance = Alliance.BLUE;
    protected Telemetry telemetry;

    protected static Alliance getAlliance() {
        return alliance;
    }
    public static void setAlliance(Alliance alliance) {
        CommandOpMode.alliance = alliance;
    }

    @Override
    public void init() {
        Scheduler.reset();

        robot = new Robot(hardwareMap, alliance);
        logger = new RobotLogger(robot);
        telemetry = new MultipleTelemetry(
                super.telemetry,
                FtcDashboard.getInstance().getTelemetry(),
                FateFtcTelemetry.INSTANCE
        );

        logger.setIntakeLogging(false);
        logger.setTransferLogging(false);
        logger.setShooterLogging(false);
        logger.setTurretLogging(false);
        logger.setScorerLogging(false);

        logger.setFollowerLogging(false);
    }

    @Override
    public void init_loop() {
        if (gamepad1.dpad_left) {
            alliance = Alliance.BLUE;
        } else if (gamepad1.dpad_right) {
            alliance = Alliance.RED;
        }
        robot.alliance = alliance;

        telemetry.addLine("Select Alliance, press dpad left for blue, dpad right for red.");
        telemetry.addData("alliance: ", robot.alliance);
        telemetry.addData("robot pose: ", robot.follower.pose().toString());
        telemetry.update();
    }

    @Override
    public void start() {
        robot.start();
    }

    public void commandLoop(Runnable command) {
        robot.clearCache();

        command.run();
        robot.periodic();

        telemetry.addData("Loop time (HZ) : ",robot.getFrequency());

        logger.update();
        telemetry.update();
    }

    @Override
    public void stop() {
        robot.savePose(robot.follower.pose());
        Scheduler.reset();
    }
}
