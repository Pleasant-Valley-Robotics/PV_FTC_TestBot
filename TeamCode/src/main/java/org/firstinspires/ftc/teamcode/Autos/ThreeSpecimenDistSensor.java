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

@Autonomous(name="Three Specimens, with distance sensor", group="Robot")
public class ThreeSpecimenDistSensor extends LinearOpMode {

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
    static final double COUNTS_PER_MOTOR_REV = (((1.0+(46.0/11.0))) * (1.0+(46.0/11.0))) * 28.0; // eg: GoBILDA 223 RPM Yellow Jacket
    static final double ARM_COUNTS_PER_MOTOR_REV = (((1.0+(46.0/17.0))) * (1.0+(46.0/17.0))) * (1.0+(46.0/17.0)) * 28.0;
    static final double DRIVE_GEAR_REDUCTION = 1.0 ; // No External Gearing.
    static final double ARM_GEAR_REDUCTION = 100.0 / 20.0;
    static final double WHEEL_DIAMETER_INCHES = 96.0 * (1.0 / 25.4) ; // For figuring circumference
    static final double ARM_REVS_PER_DEGREE = 1.0/360.0;
    static final double COUNTS_PER_INCH = (COUNTS_PER_MOTOR_REV * DRIVE_GEAR_REDUCTION) /
                                                      (WHEEL_DIAMETER_INCHES * Math.PI);
    static final double ARM_COUNTS_PER_DEGREE = (ARM_COUNTS_PER_MOTOR_REV * ARM_GEAR_REDUCTION * ARM_REVS_PER_DEGREE);

    // These constants define the desired driving/control characteristics
    // They can/should be tweaked to suit the specific robot drive train.
    static final double DRIVE_SPEED = 1.0; // Max driving speed for better distance accuracy.
    static final double TURN_SPEED = 1.0; // Max turn speed to limit turn rate.
    static final double HEADING_THRESHOLD = 1.0 ; // How close must the heading get to the target before moving to next step.
                                                               // Requiring more accuracy (a smaller number) will often make the turn take longer to get into the final position.
    // Define the Proportional control coefficient (or GAIN) for "heading control".
    // We define one value when Turning (larger errors), and the other is used when Driving straight (smaller errors).
    // Increase these numbers if the heading does not correct strongly enough (eg: a heavy robot or using tracks)
    // Decrease these numbers if the heading does not settle on the correct value (eg: very agile robot with omni wheels)
    static final double P_TURN_GAIN = 0.05; // Larger is more responsive, but also less stable. Was 0.03
    static final double P_DRIVE_GAIN = 0.55; // Larger is more responsive, but also less stable. Was 0.5
    public Servo claw = null;
    public Servo wrist = null; //the wrist servo
    public DistanceSensor distanceSensor = null;
    private volatile ArrayList<Double> distanceAverages;
    private double openClawPosition = .40;
    private double closeClawPosition = 0;

    @Override
    public void runOpMode() throws InterruptedException {
        Drivebase drivebase = new Drivebase(hardwareMap, telemetry, this::opModeIsActive);

        distanceSensor = hardwareMap.get(DistanceSensor.class, "distanceSensor");

        claw = hardwareMap.get(Servo.class, "claw");
        wrist  = hardwareMap.get(Servo.class, "wrist");

        // Wait for the game to start (Display Gyro value while waiting)
        while (opModeInInit()) {
            telemetry.addData(">", "Robot Heading = %4.0f", drivebase.getYawDegrees());
            telemetry.update();
        }

        wrist.setPosition(0.5);
        claw.setPosition(closeClawPosition);

        distanceAverages = new ArrayList<>(10);

        // Step through each leg of the path,
        // Notes:   Reverse movement is obtained by setting a negative distance (not speed)
        //          holdHeading() is used after turns to let the heading stabilize
        //          Add a sleep(2000) after any step to keep the telemetry data visible for review

        //Score first specimen.
        //Was 47.5
        drivebase.autoArmRotate(1.0, 49.0);
        drivebase.driveStraight(DRIVE_SPEED, 29.0);
        drivebase.autoArmRotate(1.0, 30.0);
        claw.setPosition(openClawPosition);
        sleep(250);

        //drive to sample.
        drivebase.driveStraight(DRIVE_SPEED, -4.0);
        drivebase.turnToHeading(TURN_SPEED, -90.0);
        drivebase.driveStraight(DRIVE_SPEED, 30.0);
        drivebase.turnToHeading(TURN_SPEED, -45.0);
        drivebase.driveStraight(DRIVE_SPEED, 9.0);

        //drive into obs zone and position arm.
        drivebase.turnToHeading(TURN_SPEED, 180.0);
        claw.setPosition(openClawPosition);
        drivebase.autoArmRotate(1.0, 0.0);
        drivebase.driveStraight(DRIVE_SPEED, 14.0); //Was 18.5
        drivebase.turnToHeading(TURN_SPEED, 180.0);
        //Put arm up to make dist calc as precise as can be.
        drivebase.autoArmRotate(1.0, 0.0);

        //Drive the error. Put distance sensor logic here.
        //Add last 10 distance sensor readings to a list for calculation.
        for (int i = 0; i < 10; i++) {
            distanceAverages.add(distanceSensor.getDistance(DistanceUnit.INCH));
            if (i == 5) {
                drivebase.autoArmRotate(1.0, 0.0);
            }
        }

        double sum = 0.0;
        //Add every distance in the list together.
        for (int i = 0; i < distanceAverages.size(); i++) {
            sum += distanceAverages.get(i);

        }
        double avg = sum / (double) distanceAverages.size();

        sleep(500);

        double newDist = (0.584 * (avg) + 2.29) - 5.19;

        drivebase.driveStraight(DRIVE_SPEED, newDist);
        drivebase.autoArmRotate(1.0, 0.0);
        claw.setPosition(closeClawPosition);
        sleep(500);

        //Pick up second specimen.
        //Was 47.5
        drivebase.autoArmRotate(1.0, 49.0);

        //Take second specimen away.
        drivebase.driveStraight(DRIVE_SPEED, -7.0);
        drivebase.turnToHeading(TURN_SPEED, -90.0);

        //Drive over to rung.
        //Move the -39.0 to get where the 1st specimen was scored. Use offset to go further.
        //Was -39.0
        drivebase.driveStraight(DRIVE_SPEED, -40.0);
        drivebase.turnToHeading(TURN_SPEED, 0.0);

        //Score second specimen.
        drivebase.autoArmRotate(1.0, 49.0);
        drivebase.driveStraight(DRIVE_SPEED, 12.0); //Was 12.0
        drivebase.autoArmRotate(1.0, 30.0);
        claw.setPosition(openClawPosition);
        sleep(500);

        //Drive to third specimen(on the wall).
        drivebase.driveStraight(DRIVE_SPEED, -12.0);
        drivebase.turnToHeading(TURN_SPEED, 90.0);
        //Was 39.0.
        drivebase.driveStraight(DRIVE_SPEED, -46.0);
        drivebase.turnToHeading(TURN_SPEED, 180.0);

        //Pickup third specimen.
        //Was 0.5 speed
        drivebase.autoArmRotate(1.0, 0.0);
        drivebase.driveStraight(DRIVE_SPEED, 5.00);
        drivebase.autoArmRotate(1.0, 0.0);

        //Drive the error. Put distance sensor logic here.
        //Add last 10 distance sensor readings to a list for calculation.
        for (int i = 0; i < 10; i++) {
            distanceAverages.add(distanceSensor.getDistance(DistanceUnit.INCH));
            if (i == 5) {
                drivebase.autoArmRotate(1.0, 0.0);
            }
        }

        sum = 0.0;
        //Add every distance in the list together.
        for (int i = 0; i < distanceAverages.size(); i++) {
            sum += distanceAverages.get(i);

        }
        avg = sum / (double) distanceAverages.size();

        sleep(500);

        newDist = (0.584 * (avg) + 2.29) - 5.121;

        drivebase.driveStraight(DRIVE_SPEED, newDist);
        //Was 0.5 speed
        drivebase.autoArmRotate(1.0, 0.0);
        claw.setPosition(closeClawPosition);
        sleep(500);

        //Pick up specimen.
        //Was 47.5
        drivebase.autoArmRotate(1.0, 49.0);

        //Take specimen away.
        drivebase.driveStraight(DRIVE_SPEED, -7.0);
        drivebase.turnToHeading(TURN_SPEED, -90.0);

        //Drive over to rung.
        //Move the -39.0 to get where the 1st specimen was scored. Use offset to go further.
        //Was -39.0
        drivebase.driveStraight(DRIVE_SPEED, -38.0);
        drivebase.turnToHeading(TURN_SPEED, 0.0);

        //Score second specimen.
        drivebase.autoArmRotate(1.0, 47.5);
        drivebase.driveStraight(DRIVE_SPEED, 13.0);
        drivebase.autoArmRotate(1.0, 30.0);
        claw.setPosition(openClawPosition);
        sleep(500);

        //Was moveFromObsToSub(40);



        //Score third specimen.
        //getSpecimenAndScore(38);

    }

    /*
     * ====================================================================================================
     * Driving "Helper" functions are below this line.
     * These provide the high and low level methods that handle driving straight and turning.
     * ====================================================================================================
     */

    // **********  HIGH Level driving functions.  ********************

    public void getSpecimenAndScore(double offset) {
        //moveFromSubToObs(offset);
        //moveFromObsToSub(offset);
    }

    /*
    public void moveFromSubToObs(double offset) {
        //Drive to second specimen(on the wall).
        drivebase.driveStraight(DRIVE_SPEED, -13.0, 0.0);
        drivebase.turnToHeading(TURN_SPEED, -90.0);
        //Was 39.0.
        drivebase.driveStraight(DRIVE_SPEED, offset, -90.0);
        drivebase.turnToHeading(TURN_SPEED, 180.0);

        //Pickup second specimen.
        //Was 0.5 speed
        drivebase.autoArmRotate(1.0, 0.0);
        drivebase.driveStraight(DRIVE_SPEED, 7.00, 180.0);
        //Was 0.5 speed
        drivebase.autoArmRotate(1.0, 0.0);
        claw.setPosition(closeClawPosition);
        sleep(500);
    }

    public void moveFromObsToSub(double offset) {
        //Pick up specimen.
        //Was 47.5
        drivebase.autoArmRotate(1.0, 49.0);

        //Take specimen away.
        drivebase.driveStraight(DRIVE_SPEED, -7.0, 180.0);
        drivebase.turnToHeading(TURN_SPEED, -90.0);

        //Drive over to rung.
        //Move the -39.0 to get where the 1st specimen was scored. Use offset to go further.
        //Was -39.0
        drivebase.driveStraight(DRIVE_SPEED, -offset, -90.0);
        drivebase.turnToHeading(TURN_SPEED, 0.0);

        //Score second specimen.
        drivebase.autoArmRotate(1.0, 47.5);
        drivebase.driveStraight(DRIVE_SPEED, 13.0, 0.0);
        drivebase.autoArmRotate(1.0, 30.0);
        claw.setPosition(openClawPosition);
        sleep(500);
    }
     */
}
