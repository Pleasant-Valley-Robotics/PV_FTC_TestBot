/* Copyright (c) 2022 FIRST. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that
 * the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this list
 * of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this
 * list of conditions and the following disclaimer in the documentation and/or
 * other materials provided with the distribution.
 *
 * Neither the name of FIRST nor the names of its contributors may be used to endorse or
 * promote products derived from this software without specific prior written permission.
 *
 * NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
 * LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

package org.firstinspires.ftc.teamcode.Autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Hardware.Drivebase;

import java.util.ArrayList;

/*
 *  This OpMode illustrates the concept of driving an autonomous path based on Gyro (IMU) heading and encoder counts.
 *  The code is structured as a LinearOpMode
 *
 *  The path to be followed by the robot is built from a series of drive, turn or pause steps.
 *  Each step on the path is defined by a single function call, and these can be strung together in any order.
 *
 *  The code REQUIRES that you have encoders on the drive motors, otherwise you should use: RobotAutoDriveByTime;
 *
 *  This code uses the Universal IMU interface so it will work with either the BNO055, or BHI260 IMU.
 *  To run as written, the Control/Expansion hub should be mounted horizontally on a flat part of the robot chassis.
 *  The REV Logo should be facing UP, and the USB port should be facing forward.
 *  If this is not the configuration of your REV Control Hub, then the code should be modified to reflect the correct orientation.
 *
 *  This sample requires that the drive Motors have been configured with names : left_drive and right_drive.
 *  It also requires that a positive power command moves both motors forward, and causes the encoders to count UP.
 *  So please verify that both of your motors move the robot forward on the first move.  If not, make the required correction.
 *  See the beginning of runOpMode() to set the FORWARD/REVERSE option for each motor.
 *
 *  This code uses RUN_TO_POSITION mode for driving straight, and RUN_USING_ENCODER mode for turning and holding.
 *  Note: This code implements the requirement of calling setTargetPosition() at least once before switching to RUN_TO_POSITION mode.
 *
 *  Notes:
 *
 *  All angles are referenced to the coordinate-frame that is set whenever resetHeading() is called.
 *  In this sample, the heading is reset when the Start button is touched on the Driver Station.
 *  Note: It would be possible to reset the heading after each move, but this would accumulate steering errors.
 *
 *  The angle of movement/rotation is assumed to be a standardized rotation around the robot Z axis,
 *  which means that a Positive rotation is Counter Clockwise, looking down on the field.
 *  This is consistent with the FTC field coordinate conventions set out in the document:
 *  https://ftc-docs.firstinspires.org/field-coordinate-system
 *
 *  Control Approach.
 *
 *  To reach, or maintain a required heading, this code implements a basic Proportional Controller where:
 *
 *      Steering power = Heading Error * Proportional Gain.
 *
 *      "Heading Error" is calculated by taking the difference between the desired heading and the actual heading,
 *      and then "normalizing" it by converting it to a value in the +/- 180 degree range.
 *
 *      "Proportional Gain" is a constant that YOU choose to set the "strength" of the steering response.
 *
 *  Use Android Studio to Copy this Class, and Paste it into your "TeamCode" folder with a new name.
 *  Remove or comment out the @Disabled line to add this OpMode to the Driver Station OpMode list
 */

@Autonomous(name = "Two Specimens, with distance sensor", group = "Robot")
public class TwoSpecimenDistSensor extends LinearOpMode {

    /* Declare OpMode members. */
    private DcMotor leftDrive = null;
    private DcMotor rightDrive = null;
    public DcMotor armMotor = null; //the arm motor
    private IMU imu = null; // Control/Expansion Hub IMU

    private double headingError = 0;

    // These variable are declared here (as class members) so they can be updated in various methods,
    // but still be displayed by sendTelemetry()
    private double targetHeading = 0;
    private double driveSpeed = 0;
    private double turnSpeed = 0;
    private double leftSpeed = 0;
    private double rightSpeed = 0;
    private int leftTarget = 0;
    private int rightTarget = 0;
    private int armTarget = 0;

    // Calculate the COUNTS_PER_INCH for your specific drive train.
    // Go to your motor vendor website to determine your motor's COUNTS_PER_MOTOR_REV
    // For external drive gearing, set DRIVE_GEAR_REDUCTION as needed.
    // For example, use a value of 2.0 for a 12-tooth spur gear driving a 24-tooth spur gear.
    // This is gearing DOWN for less speed and more torque.
    // For gearing UP, use a gear ratio less than 1.0. Note this will affect the direction of wheel rotation.
    static final double COUNTS_PER_MOTOR_REV = (((1.0 + (46.0 / 11.0))) * (1.0 + (46.0 / 11.0))) * 28.0; // eg: GoBILDA 223 RPM Yellow Jacket
    static final double ARM_COUNTS_PER_MOTOR_REV = (((1.0 + (46.0 / 17.0))) * (1.0 + (46.0 / 17.0))) * (1.0 + (46.0 / 17.0)) * 28.0;
    static final double DRIVE_GEAR_REDUCTION = 1.0; // No External Gearing.
    static final double ARM_GEAR_REDUCTION = 100.0 / 20.0;
    static final double WHEEL_DIAMETER_INCHES = 96.0 * (1.0 / 25.4); // For figuring circumference
    static final double ARM_REVS_PER_DEGREE = 1.0 / 360.0;
    static final double COUNTS_PER_INCH = (COUNTS_PER_MOTOR_REV * DRIVE_GEAR_REDUCTION) /
            (WHEEL_DIAMETER_INCHES * Math.PI);
    static final double ARM_COUNTS_PER_DEGREE = (ARM_COUNTS_PER_MOTOR_REV * ARM_GEAR_REDUCTION * ARM_REVS_PER_DEGREE);

    // These constants define the desired driving/control characteristics
    // They can/should be tweaked to suit the specific robot drive train.
    //Was .75
    static final double DRIVE_SPEED = .75; // Max driving speed for better distance accuracy.
    static final double TURN_SPEED = .75; // Max turn speed to limit turn rate.
    static final double HEADING_THRESHOLD = 1.0; // How close must the heading get to the target before moving to next step.
    // Requiring more accuracy (a smaller number) will often make the turn take longer to get into the final position.
    // Define the Proportional control coefficient (or GAIN) for "heading control".
    // We define one value when Turning (larger errors), and the other is used when Driving straight (smaller errors).
    // Increase these numbers if the heading does not correct strongly enough (eg: a heavy robot or using tracks)
    // Decrease these numbers if the heading does not settle on the correct value (eg: very agile robot with omni wheels)
    static final double P_TURN_GAIN = 0.02; // Larger is more responsive, but also less stable.
    static final double P_DRIVE_GAIN = 0.04; // Larger is more responsive, but also less stable.
    public Servo claw = null;
    public Servo wrist = null; //the wrist servo
    public DistanceSensor distanceSensor = null;
    private volatile ArrayList<Double> distanceAverages;
    double avg = 0.0;
    private double openClawPosition = .2;
    private double closeClawPosition = 0;
    private double newDist;

    @Override
    public void runOpMode() throws InterruptedException {
        Drivebase drivebase = new Drivebase(hardwareMap, telemetry, this::opModeIsActive);

        distanceSensor = hardwareMap.get(DistanceSensor.class, "distanceSensor");

        claw = hardwareMap.get(Servo.class, "claw");
        wrist = hardwareMap.get(Servo.class, "wrist");

        // Wait for the game to start (Display Gyro value while waiting)
        while (opModeInInit()) {
            telemetry.addData(">", "Robot Heading = %4.0f", drivebase.getYawDegrees());
            telemetry.update();
        }

        wrist.setPosition(0.5);
        claw.setPosition(closeClawPosition);

        distanceAverages = new ArrayList<>(10);

        //Score first specimen.
        //sleep(500);
        drivebase.autoArmRotate(1.0, 55.0); //was 49.0
        drivebase.driveStraight(DRIVE_SPEED, 29.0);
        drivebase.autoArmRotate(1.0, 30.0);
        claw.setPosition(openClawPosition);
        sleep(500);

        //Drive to second specimen(on the wall).
        drivebase.driveStraight(DRIVE_SPEED, -13.0);
        drivebase.turnToHeading(TURN_SPEED, -90.0);
        drivebase.driveStraight(DRIVE_SPEED, 46.0);
        drivebase.turnToHeading(TURN_SPEED, 180.0);

        //Pickup second specimen.
        claw.setPosition(openClawPosition);
        sleep(500);

        drivebase.autoArmRotate(1.0, 0.0);
        drivebase.driveStraight(DRIVE_SPEED, 1.5);
        drivebase.turnToHeading(TURN_SPEED, 180.0);
        drivebase.autoArmRotate(1.0, 0.0);
        for (int i = 0; i < 10; i++) {
            distanceAverages.add(distanceSensor.getDistance(DistanceUnit.INCH));
//            distanceAverages.add(0.0);
            if (i == 5) {
                drivebase.autoArmRotate(1.0, 0.0);
            }
        }

//        distanceAverages.remove(0);

        double sum = 0.0;
        for (int i = 0; i < distanceAverages.size(); i++) {
            sum += distanceAverages.get(i);

        }
        double avg = sum / (double) distanceAverages.size();

        telemetry.addData("distAvg: ", avg);
        telemetry.update();
        sleep(1000);

        double newDist = 0.584 * (avg) + 2.29 - 3.50;

        //drivebase.turnToHeading(TURN_SPEED, 180.0);
        drivebase.driveStraight(0.5, newDist);
        drivebase.autoArmRotate(1.0, 3.0);
        claw.setPosition(closeClawPosition);
        sleep(500);

        //Pick up specimen.
        drivebase.autoArmRotate(1.0, 55.0);

        //Take specimen away.
        drivebase.driveStraight(DRIVE_SPEED, -6.0); //Replace with distance sensor logic.
        drivebase.turnToHeading(TURN_SPEED, -90.0);

        //Drive over to rung.
        //1st specimen scored at -42.
        //Move the -offset to get where the 1st specimen was scored. +2.0 to be 2 inches to the right.
        drivebase.driveStraight(DRIVE_SPEED, -44.0);
        drivebase.turnToHeading(TURN_SPEED, 0.0);

        //Score second specimen.
        //sleep(500);
        drivebase.autoArmRotate(1.0, 55.0);
        claw.setPosition(closeClawPosition);
        sleep(500);
        drivebase.driveStraight(DRIVE_SPEED, 14.2);
        drivebase.autoArmRotate(1.0, 30.0);
        claw.setPosition(openClawPosition);
        sleep(500);

        //park
        drivebase.autoArmRotate(1.0, 30.0);
        drivebase.driveStraight(DRIVE_SPEED, -17.0);
        drivebase.turnToHeading(TURN_SPEED, -90.0);
        drivebase.driveStraight(DRIVE_SPEED, 36.0);
    }

    /*
     * ====================================================================================================
     * Driving "Helper" functions are below this line.
     * These provide the high and low level methods that handle driving straight and turning.
     * ====================================================================================================
     */

    // **********  HIGH Level driving functions.  ********************

    /*
    public void getSpecimenAndScore(double offset) {
        moveFromSubToObs(offset);
        moveFromObsToSub(offset);
    }

    public void moveFromSubToObs(double offset) {
        //Drive to second specimen(on the wall).
        driveStraight(DRIVE_SPEED, -13.0, 0.0);
        turnToHeading(TURN_SPEED, -90.0);
        driveStraight(DRIVE_SPEED, offset, -90.0);
        turnToHeading(TURN_SPEED, 180.0);

        //Pickup second specimen.
        autoArmRotate(1.0, 0.0);
        driveStraight(DRIVE_SPEED, 6.3, 180.0); //Replace with distance sensor logic.
        autoArmRotate(1.0, 0.0);
        claw.setPosition(closeClawPosition);
        sleep(500);
    }

    public void moveFromObsToSub(double offset) {
        //Pick up specimen.
        autoArmRotate(1.0, 49.0);

        //Take specimen away.
        driveStraight(DRIVE_SPEED, -6.0, 180.0);
        turnToHeading(TURN_SPEED, -90.0);

        //Drive over to rung.
        //Move the -offset to get where the 1st specimen was scored. +2.0 to be 2 inches to the right.
        driveStraight(DRIVE_SPEED, -offset + 2.0, -90.0);
        turnToHeading(TURN_SPEED, 0.0);

        //Score second specimen.
        autoArmRotate(1.0, 47.5);
        driveStraight(DRIVE_SPEED, 15.0, 0.0);
        autoArmRotate(1.0, 30.0);
        claw.setPosition(openClawPosition);
        sleep(500);
    }
     */
}
