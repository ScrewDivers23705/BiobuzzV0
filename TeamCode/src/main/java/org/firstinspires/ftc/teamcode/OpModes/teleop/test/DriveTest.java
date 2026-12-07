package org.firstinspires.ftc.teamcode.OpModes.teleop.test;

import android.sax.TextElementListener;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.utils.LazyMotor;

@TeleOp
public class DriveTest extends OpMode {
    private Follower follower;

    private final Timer loop = new Timer();
    public double loops = 0, lastLoop = 0, loopTime = 1;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
    }

    public void loop() {
        ManualDrive.driveOrHold(follower, -gamepad1.left_stick_y, -gamepad1.left_stick_x, -gamepad1.right_stick_x);
        follower.update();

        if (lastLoop == 0) {
            lastLoop = loop.milliseconds();
        }


        if (loops >= 25) { // only calculate looptime after 25 loops to avoid initial startup lag
            double curTime = loop.milliseconds(); // get the current time in milliseconds
            loopTime = (curTime - lastLoop) / loops; // calculate the average looptime in milliseconds
            lastLoop = curTime; // set lastLoop to the current time for the next calculation
            loops = 0; // reset loops for the next calculation
        }
        loops++;
        telemetry.addData("looptime (ms): ", loopTime);
        telemetry.addData("Forward: ", gamepad1.left_stick_y);
        telemetry.addData("strafe: ", gamepad1.left_stick_x);
        telemetry.addData("rotate: ", gamepad1.right_stick_x);
        telemetry.addData("X: ", follower.pose().x());
        telemetry.addData("Y: ", follower.pose().y());
        telemetry.addData("heading", follower.pose().heading());
        telemetry.update();

    }
}
