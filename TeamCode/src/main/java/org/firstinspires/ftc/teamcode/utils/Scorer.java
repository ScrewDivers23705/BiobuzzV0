package org.firstinspires.ftc.teamcode.utils;

import com.acmerobotics.dashboard.config.Config;
import com.pedropathing.ivy.Command;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector;
import org.firstinspires.ftc.teamcode.Robot;
import org.firstinspires.ftc.teamcode.subsystems.Turret;
import org.firstinspires.ftc.teamcode.utils.math.SOTM;

import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.*;

@Config
public class Scorer {
    private final Robot robot;

    // ========================== Hive Constants ==========================
    private final static Vector RED_AUDIENCE_HIVE_POSITION = new Vector(58,56);
    private final static Vector RED_OPPOSITE_HIVE_POSITION = new Vector(58, 86);
    private final static Vector BLUE_AUDIENCE_HIVE_POSITION = new Vector(83, 56);
    private final static Vector BLUE_OPPOSITE_HIVE_POSITION = new Vector(83, 86);
    private Vector currentHivePosition = RED_AUDIENCE_HIVE_POSITION;
    private double distanceCm = 0.0;
    private double turretDeg = 0.0;
    public static double aimShiftGain = 0.1;
    private Vector virtualPos = new Vector(0,0);
    private boolean aimReachable = false;

    // ========================== Commands ==========================
    private Command shoot;
    public Scorer(Robot robot) {
        this.robot = robot;
    }

    /** this method calculates the distance and angle to the target hive and sets the shooter and turret for it.
     * @param alliance the alliance of the robot, used to determine which hive to target
     */
    public void periodic(Alliance alliance) {
        // get current robot state
        Pose pose = robot.follower.pose();
        Vector robotVelocity = new Vector(robot.follower.velocity().vx, robot.follower.velocity().vy);

        // determine current target hive position based on alliance and robot position
        if (alliance == Alliance.RED) { currentHivePosition = ( pose.y() >= 70.75) ? RED_OPPOSITE_HIVE_POSITION : RED_AUDIENCE_HIVE_POSITION;}
        else { currentHivePosition = ( pose.y() >= 70.75) ? BLUE_OPPOSITE_HIVE_POSITION : BLUE_AUDIENCE_HIVE_POSITION;}

        // calculate virtual robot position based on current robot state and target hive position
        Vector virtualRobotPosition = SOTM.calculateVirtualRobotVector(new Vector(pose.x(), pose.y()), robotVelocity, currentHivePosition);

        // calculate distance and angle to target hive position from virtual robot position
        double distanceToHive = virtualRobotPosition.distance(currentHivePosition) * 2.54; // convert from inches to centimeters
        double relativeX = virtualRobotPosition.elements[0] - currentHivePosition.elements[0];

        // Shift the target opposite the robot's side
        double targetX = currentHivePosition.elements[0] - relativeX * aimShiftGain;

        double angleToHive = Math.toDegrees(Math.atan2(
                currentHivePosition.elements[1] - virtualRobotPosition.elements[1],
                targetX - virtualRobotPosition.elements[0]
        ));

        // calculate turret angle to target hive position based on robot heading and angle to hive
        double robotHeading = Math.toDegrees(pose.heading());
        double turretAngle = angleToHive - robotHeading;

        double target = findReachableAngle(turretAngle);

        aimReachable = !Double.isNaN(target);

        if (aimReachable) {
            robot.turret.setTargetAngleDegrees(target);
        }

        robot.shooter.setDistance(distanceToHive);

// Telemetry
        distanceCm = distanceToHive;
        turretDeg = aimReachable ? target : Double.NaN;
        virtualPos = virtualRobotPosition;    }

    /** Normalizes an anglee in degrees in the range [-180, 180].
     * @param degrees the angle in degrees to normalize
     * @return the normalized angle in degrees
     */
    private double normalizeAngle(double degrees) {
        double angle = degrees % 360.0;
        if (angle > Turret.maxAngleDegrees) {
            angle -= 360.0;
        }
        else if (angle < Turret.minAngleDegrees) {
            angle += 360.0;
        }
        return angle;
    }

    private boolean ready() {
        return aimReachable
                && robot.shooter.isReady()
                && robot.turret.isReady();
    }    /** creates a command that runs the whole shotting logic
     * @return a command that runs the shooting logic
     */
    public Command shootCommand() {
        if (shoot == null) {
            shoot = sequential(
                robot.shooter.spinUpCommand(), //start running flywheel
                sequential(
                    waitUntil(this::ready).raceWith(waitMs(4000)),

                    conditional(this::ready, // if is actually ready and not just 4 seconds have passed
                    parallel(
                        robot.intake.feedCommand(), // feed the balls into the transfer
                        robot.transfer.shootCommand()), // run the transfer to shoot the balls
                    instant(() -> {})
                    )
                )
            ).setPriority(1);
        }
        return shoot;
    }
    private double findReachableAngle(double degrees) {
        double angle = Math.IEEEremainder(degrees, 360.0);

        double[] options = {
                angle,
                angle - 360,
                angle + 360
        };

        for (double option : options) {
            if (option >= Turret.minAngleDegrees
                    && option <= Turret.maxAngleDegrees) {
                return option;
            }
        }

        return Double.NaN;
    }
    public boolean isReady() {
        return ready();
    }

    public double getDistanceCm() { return distanceCm; }
    public double getTurretAngleDeg() { return turretDeg; }
    public Vector getVirtualPosition() { return virtualPos; }
    public Vector getHivePosition() { return currentHivePosition; }


}
