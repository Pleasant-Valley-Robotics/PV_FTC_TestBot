package org.firstinspires.ftc.teamcode.Hardware;

import static java.lang.Thread.sleep;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot.LogoFacingDirection;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot.UsbFacingDirection;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotor.RunMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.util.function.Supplier;

public class Drivebase {
    private final DcMotorEx leftDrive;
    private final DcMotorEx rightDrive;
    public DcMotor armMotor; //the arm motor
    private final IMU imu;
    private static final IMU.Parameters imuConfig = new IMU.Parameters(new RevHubOrientationOnRobot(
            LogoFacingDirection.UP,
            UsbFacingDirection.RIGHT
    ));
    private final Odometry odometry;
    private final Telemetry telemetry;
    private final Supplier<Boolean> opModeIsActive;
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
    static final double COUNTS_PER_MOTOR_REV = (((1.0 + (46.0 / 11.0))) * (1.0 + (46.0 / 11.0))) * 28.0; // eg: GoBILDA 223 RPM Yellow Jacket
    static final double ARM_COUNTS_PER_MOTOR_REV = (((1.0 + (46.0 / 17.0))) * (1.0 + (46.0 / 17.0))) * (1.0 + (46.0 / 17.0)) * 28.0;
    static final double DRIVE_GEAR_REDUCTION = 1.0; // No External Gearing.
    static final double ARM_GEAR_REDUCTION = 100.0 / 20.0;
    static final double WHEEL_DIAMETER_INCHES = 96.0 * (1.0 / 25.4); // For figuring circumference
    static final double ARM_REVS_PER_DEGREE = 1.0 / 360.0;
    static final double COUNTS_PER_INCH = (COUNTS_PER_MOTOR_REV * DRIVE_GEAR_REDUCTION) / (WHEEL_DIAMETER_INCHES * Math.PI);
    static final double ARM_COUNTS_PER_DEGREE = (ARM_COUNTS_PER_MOTOR_REV * ARM_GEAR_REDUCTION * ARM_REVS_PER_DEGREE);
    static final double HEADING_THRESHOLD = 1.0;
    static final double P_TURN_GAIN = 0.02; // Larger is more responsive, but also less stable.
    static final double P_DRIVE_GAIN = 0.04; // Larger is more responsive, but also less stable.
    double odX;


    public Drivebase(HardwareMap hardwareMap, Telemetry telemetry, Supplier<Boolean> opModeIsActive) throws InterruptedException {
        leftDrive = hardwareMap.get(DcMotorEx.class, "leftDrive");
        rightDrive = hardwareMap.get(DcMotorEx.class, "rightDrive");
        armMotor = hardwareMap.get(DcMotor.class, "liftArm"); //the arm motor
        imu = hardwareMap.get(IMU.class, "imu");
        odometry = new Odometry(hardwareMap, telemetry);

        imu.initialize(imuConfig);
        imu.resetYaw();

        this.telemetry = telemetry;
        this.opModeIsActive = opModeIsActive;

        setMotorModes(RunMode.STOP_AND_RESET_ENCODER);
        setMotorModes(RunMode.RUN_USING_ENCODER);

        leftDrive.setDirection(DcMotor.Direction.FORWARD);
        rightDrive.setDirection(DcMotor.Direction.REVERSE);
        armMotor.setDirection(DcMotor.Direction.FORWARD);

        leftDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        armMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
    }

    private void setMotorModes(RunMode mode) {
        leftDrive.setMode(mode);
        rightDrive.setMode(mode);
        armMotor.setMode(mode);
    }

    public double getYawDegrees() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    public double wrapAngle(double n) {
        return ((n % 360) + 540) % 360 - 180;
    }

    //
    private void controlMotors(double driveInput, double turnInput) {
        double leftSpeed = driveInput - turnInput;
        double rightSpeed = driveInput + turnInput;

        double max = Math.max(Math.abs(leftSpeed), Math.abs(rightSpeed));
        if (max > 1.0) {
            leftSpeed /= max;
            rightSpeed /= max;
        }

        leftDrive.setPower(leftSpeed);
        rightDrive.setPower(rightSpeed);
    }

    //drive straight for y.
    //drive straight x
    public void driveStraightY(double distance) {

        double P_Gain = 0.05;
        double error = distance - odometry.getY();
        double power = P_Gain * error;

        leftDrive.setMode(RunMode.RUN_WITHOUT_ENCODER);
        rightDrive.setMode(RunMode.RUN_WITHOUT_ENCODER);

        do {
            odometry.update();
            error = odometry.getY() - distance;
            power = P_Gain * error;

            addTelemetry();
            telemetry.addData("Y error: ", error);
            telemetry.addData("Y target: ", distance);
            telemetry.addData("Power: ", power);
            telemetry.update();
            leftDrive.setPower(power);
            rightDrive.setPower(power);
        } while (Math.abs(error) > 0.1 && opModeIsActive.get());

        leftDrive.setPower(0.0);
        rightDrive.setPower(0.0);
    }

    //odometry turning.

    //drive straight x
    public void driveStraightX(double distance) {

        double P_Gain = 0.15; //Was .7
        double error;
        double power;

        do {
            error = distance - odometry.getX();
            power = Math.max(Math.min(P_Gain * error, 1.0), -1.0);

            addTelemetry();
            telemetry.addData("X error: ", error);
            telemetry.addData("X target: ", distance);
            telemetry.addData("power: ", power);
            telemetry.update();
            odometry.update();
            leftDrive.setPower(power);
            rightDrive.setPower(power);
        } while (Math.abs(error) > 0.1 && opModeIsActive.get()); //Was .1

        leftDrive.setPower(0.0);
        rightDrive.setPower(0.0);

        while(true) {
            telemetry.addData("X error: ", error);
            telemetry.addData("X target: ", distance);
            telemetry.addData("power: ", power);
        }
    }


    //drive straight y using get y. Odometry. 

    public void driveStraight(double maxSpeed, double distance) {
        int moveCounts = (int) (distance * COUNTS_PER_INCH);
        leftDrive.setTargetPosition(leftDrive.getCurrentPosition() + moveCounts);
        rightDrive.setTargetPosition(rightDrive.getCurrentPosition() + moveCounts);

        leftDrive.setMode(RunMode.RUN_TO_POSITION);
        rightDrive.setMode(RunMode.RUN_TO_POSITION);

        moveRobot(maxSpeed, 0.0);

        while (opModeIsActive.get() && leftDrive.isBusy() && rightDrive.isBusy()) {
            addTelemetry();
            telemetry.update();
        }

        //setMotorModes(RunMode.STOP_AND_RESET_ENCODER);
        moveRobot(0.0, 0.0);
        setMotorModes(RunMode.RUN_USING_ENCODER);
    }

    /**
     * Spin on the central axis to point in a new direction.
     * <p>
     * Move will stop if either of these conditions occur:
     * <p>
     * 1) Move gets to the heading (angle)
     * <p>
     * 2) Driver stops the OpMode running.
     *
     * @param maxTurnSpeed Desired MAX speed of turn. (range 0 to +1.0)
     * @param heading      Absolute Heading Angle (in Degrees) relative to last gyro reset.
     *                     0 = fwd. +ve is CCW from fwd. -ve is CW from forward.
     *                     If a relative angle is required, add/subtract from current heading.
     */
    public void turnToHeading(double maxTurnSpeed, double heading) {
        getSteeringCorrection(heading, P_DRIVE_GAIN);

        // keep looping while we are still active, and not on heading.
        while (opModeIsActive.get() && (Math.abs(headingError) > HEADING_THRESHOLD)) {

            // Determine required steering to keep on heading
            turnSpeed = getSteeringCorrection(heading, P_TURN_GAIN);

            //turnSpeed = 0.0;
            // Clip the speed to the maximum permitted value.
            turnSpeed = Range.clip(turnSpeed, -maxTurnSpeed, maxTurnSpeed);

            // Pivot in place by applying the turning correction
            moveRobot(0, turnSpeed);

            // Display drive status for the driver.
            addTelemetry();
        }

        // Stop all motion;
        moveRobot(0, 0);
    }

    // **********  LOW Level driving functions.  ********************

    /**
     * Use a Proportional Controller to determine how much steering correction is required.
     *
     * @param desiredHeading   The desired absolute heading (relative to last heading reset)
     * @param proportionalGain Gain factor applied to heading error to obtain turning power.
     * @return Turning power needed to get to required heading.
     */
    public double getSteeringCorrection(double desiredHeading, double proportionalGain) {
        targetHeading = desiredHeading;  // Save for telemetry

        // Determine the heading current error
        headingError = targetHeading - getYawDegrees();

        // Normalize the error to be within +/- 180 degrees
        while (headingError > 180) headingError -= 360;
        while (headingError <= -180) headingError += 360;

        // Multiply the error by the gain to determine the required steering correction/  Limit the result to +/- 1.0
        return Range.clip(headingError * proportionalGain, -1, 1);
    }

    /**
     * Take separate drive (fwd/rev) and turn (right/left) requests,
     * combines them, and applies the appropriate speed commands to the left and right wheel motors.
     *
     * @param drive forward motor speed
     * @param turn  clockwise turning motor speed.
     */
    public void moveRobot(double drive, double turn) {
        driveSpeed = drive;     // save this value as a class member so it can be used by telemetry.
        turnSpeed = turn;      // save this value as a class member so it can be used by telemetry.

        leftSpeed = drive - turn;
        rightSpeed = drive + turn;

        // Scale speeds down if either one exceeds +/- 1.0;
        double max = Math.max(Math.abs(leftSpeed), Math.abs(rightSpeed));
        if (max > 1.0) {
            leftSpeed /= max;
            rightSpeed /= max;
        }

        leftDrive.setPower(leftSpeed);
        rightDrive.setPower(rightSpeed);
    }

    public void autoArmRotate(double speed, double degrees) {
        if (opModeIsActive.get()) {
            armTarget = (int) ((degrees + 30.0) * ARM_COUNTS_PER_DEGREE);

            armMotor.setTargetPosition(armTarget);
            armMotor.setMode(DcMotor.RunMode.RUN_TO_POSITION);

            armMotor.setPower(Math.abs(speed));

            while (opModeIsActive.get() &&
                    (armMotor.isBusy())) {

                // Display it for the driver.
                telemetry.addData("Running to: ", armTarget);
                telemetry.addData("Currently at: ", armMotor.getCurrentPosition());
                telemetry.update();
            }

            armMotor.setPower(0);
        }
    }

    public void addTelemetry() {
        telemetry.addData("heading", getYawDegrees());
        telemetry.addData("odometry x: ", odometry.getX());
        telemetry.addData("odometry y: ", odometry.getY());
    }
}
