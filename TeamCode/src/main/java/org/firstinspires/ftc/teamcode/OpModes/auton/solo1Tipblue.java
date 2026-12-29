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
public class solo1Tipblue extends CommandOpMode {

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
            telemetry.addData("Cur RPM", robot.shooter.getCurrentRPM());
            telemetry.addData("Target RPM", robot.shooter.getTargetRPM());
            telemetry.addData("X", robot.follower.pose().x());
            telemetry.addData("Y", robot.follower.pose().y());

        });
    }
    public Command autoRoutine() {
        return sequential(
                robot.scorer.shootCommand(),
                waitMs(5000),
                parallel(
                        follow(robot.follower, robotPaths.garden().with(Constants.foresightConfig.maxPathSpeed.at(0.3))),
                        robot.intake.intakeCommand(),
                        robot.transfer.intakeCommand()),
                waitMs(2000),
                robot.intake.stopCommand(),
                robot.transfer.disableTransferCommand(),
                follow(robot.follower, robotPaths.garden().with(Constants.foresightConfig.maxPathSpeed.at(0.5))),
                follow(robot.follower, robotPaths.backToStart()),
                robot.scorer.shootCommand(),
                follow(robot.follower, robotPaths.leavePath()),
                follow(robot.follower, robotPaths.push())
        );
    }
    static class paths {

        private final PoseFactory poseFactory = PoseFactory.degrees();
        private final Pose start = poseFactory.of(104.71, 131.79, 0);
        private final Pose garden = poseFactory.of(132, 131, 0);
        private final Pose pushStart = poseFactory.of(8.2, 8.2, 180);
        private final Pose push = poseFactory.of(130.58, 38.08, 90);
        private final Pose pushControl1 = poseFactory.of(21.9713, 48.6208, 0);        private final Pose shoot = poseFactory.of(54.5567, 123.9565, 38.6855);
        private final Pose flowerStart = poseFactory.of(54.5567, 123.9565, 90);
        private final Pose flower = poseFactory.of(47.033, 129.5578, 90);
        private final Pose flowerControl1 = poseFactory.of(27.6022, 73.88, 0);
        private final Pose leave = poseFactory.of(47.5427, 121, 92.317);
        private final Pose parkStart = poseFactory.of(47.5427, 116.9611, 90);
        private final Pose park = poseFactory.of(13.1555, 118.0811, 0);
        private final Pose leaveleave = poseFactory.of(108.22,104.35,0);
        public Path garden() {
            return Paths.line(start, garden).linear(start, garden);
        }

        public Path push() {
            return Paths.line(leaveleave, push).reverseTangent();
        }
        public Path backToStart() {return Paths.line(garden,start).linear(garden,start); }
        public Path leavePath() { return Paths.line(start, leaveleave).constant(start); }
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
