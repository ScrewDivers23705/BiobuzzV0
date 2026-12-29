package org.firstinspires.ftc.teamcode.OpModes.auton;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.OpModes.CommandOpMode;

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
    public void loop(){
    commandLoop(() -> {

    });
}
    public Command autoRoutine() {
        return sequential(
                robot.scorer.shootCommand(),
                parallel(
                    follow(robot.follower, robotPaths.garden()),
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
                waitMs(1000),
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
        private final Pose garden = poseFactory.of(8.2, 8.2, 180);
        private final Pose pushStart = poseFactory.of(8.2, 8.2, 180);
        private final Pose push = poseFactory.of(9.1618, 87.6071, 90);
        private final Pose pushControl1 = poseFactory.of(30.0521, 48.105, 0);
        private final Pose shoot = poseFactory.of(54.5567, 123.9565, 38.6855);
        private final Pose flowerStart = poseFactory.of(54.5567, 123.9565, 90);
        private final Pose flower = poseFactory.of(47.033, 129.5578, 90);
        private final Pose flowerControl1 = poseFactory.of(27.6022, 73.88, 0);
        private final Pose leave = poseFactory.of(47.5427, 121, 92.317);
        private final Pose parkStart = poseFactory.of(47.5427, 116.9611, 90);
        private final Pose park = poseFactory.of(13.1555, 118.0811, 0);
        public Path garden() {
            return Paths.line(start, garden).linear(start, garden);
        }

        public Path push() {
            return Paths.curve(pushStart, pushControl1, push).linear(pushStart, push);
        }
        public Path shoot() {
            return Paths.line(push, shoot).tangent();
        }

        public Path flower() {
            return Paths.curve(flowerStart, flowerControl1, flower).linear(flowerStart, flower);
        }
        public Path leave() {
            return Paths.line(flower, leave).reverseTangent();
        }

        public Path park() {
            return Paths.line(parkStart, park).linear(parkStart, park);
        }
    }
}
