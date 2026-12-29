package org.firstinspires.ftc.teamcode.OpModes.auton;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.OpModes.CommandOpMode;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.waitMs;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

@Autonomous
public class Solo2Tips extends CommandOpMode {

    paths robotPaths = new paths();

    @Override
    public void init() {
        super.init();
        robot.follower.setPose(robotPaths.start);
    }

    @Override
    public void start() {
        super.start();
        robot.follower.setPose(robotPaths.start);
        robot.follower.update();
        schedule(autoRoutine());
    }

    @Override
    public void loop() {
        commandLoop(() -> {

        });
    }

    public Command autoRoutine() {
        return sequential(
                robot.scorer.shootCommand(),
                parallel(
                        follow(robot.follower, robotPaths.garden().with(Constants.foresightConfig.maxPathSpeed.at(0.3))),
                        robot.intake.intakeCommand(),
                        robot.transfer.intakeCommand()),
                waitMs(1000),
                robot.intake.stopCommand(),
                robot.transfer.disableTransferCommand(),
                follow(robot.follower, robotPaths.push()),
                follow(robot.follower, robotPaths.shoot()),
                robot.scorer.shootCommand(),
                waitMs(2000),
                robot.scorer.shootCommand(),
                robot.intake.intakeCommand(),
                robot.transfer.intakeCommand(),
                follow(robot.follower, robotPaths.flower()),
                waitMs(3500),
                robot.intake.lowerRampCommand(),
                robot.transfer.disableTransferCommand(),
                robot.intake.stopCommand(),
                follow(robot.follower, robotPaths.leave()),
                robot.scorer.shootCommand(),
                follow(robot.follower, robotPaths.park())
        );
    }

    static class paths {

        private final PoseFactory poseFactory = PoseFactory.degrees();

        private final Pose start = poseFactory.of(37.2594, 8.1719, 180);
        private final Pose garden = poseFactory.of(9.5, 8.2, 180);
        private final Pose push = poseFactory.of(9.1618, 87.6071, 270);
        private final Pose pushControl1 = poseFactory.of(21.9713, 48.6208, 0);
        private final Pose shoot = poseFactory.of(47.3356, 121.7214, 90);
        private final Pose flower = poseFactory.of(47.033, 125.5578, 90);
        private final Pose leave = poseFactory.of(47.1988, 121.9471, 91.2481);
        private final Pose flower_2Start = poseFactory.of(47.1988, 121.9471, 38.6855);
        private final Pose flower_2 = poseFactory.of(10.5755, 118.3497, 90);

        public Path garden() {
            return Paths.line(start, garden).linear(start, garden);
        }

        public Path push() {
            return Paths.curve(garden, pushControl1, push).constant(push);
        }

        public Path shoot() {
            return Paths.line(push, shoot).constant(shoot);
        }

        public Path flower() {
            return Paths.line(shoot, flower).constant(flower);
        }

        public Path leave() {
            return Paths.line(flower, leave).reverseTangent();
        }

        public Path park() {
            return Paths.line(leave, flower_2).linear(leave, flower_2);
        }
    }
}
