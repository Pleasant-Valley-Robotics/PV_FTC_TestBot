package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.Hardware.Drivebase;
import org.firstinspires.ftc.teamcode.Hardware.Odometry;

@TeleOp(name = "telemopTest")
public class ClawTestTeleOp extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        Drivebase drivebase = new Drivebase(hardwareMap, telemetry, this::opModeIsActive);
        Odometry odometry = new Odometry(hardwareMap, telemetry);

        waitForStart();

        while (opModeIsActive()) {
            odometry.update();
            drivebase.addTelemetry();
            telemetry.update();
        }
    }
}
