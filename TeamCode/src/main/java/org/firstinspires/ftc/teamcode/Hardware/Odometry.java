package org.firstinspires.ftc.teamcode.Hardware;

import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.GoBildaPinpointDriver;
import org.firstinspires.ftc.teamcode.GoBildaPinpointDriver.GoBildaOdometryPods;

public class Odometry {
    private final GoBildaPinpointDriver odometry;
    private final Telemetry telemetry;

    public Odometry(HardwareMap hardwareMap, Telemetry telemetry) throws InterruptedException {
        this.odometry = hardwareMap.get(GoBildaPinpointDriver.class, "odometry");
        this.odometry.setOffsets(-84.0, 168.0);
        this.odometry.setEncoderResolution(GoBildaOdometryPods.goBILDA_4_BAR_POD);
        this.odometry.setEncoderDirections(
                GoBildaPinpointDriver.EncoderDirection.FORWARD,
                GoBildaPinpointDriver.EncoderDirection.REVERSED //REVERSE
        );
        this.odometry.resetPosAndIMU();
        Thread.sleep(100L);
        while (this.odometry.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.CALIBRATING) {
            this.odometry.update();
        }

        this.telemetry = telemetry;
    }

    public double reset() {
        return this.odometry.resetPosAndIMU();
    }

    public double getX() {
        return odometry.getPosition().getX(DistanceUnit.INCH);
    }

    public double getY() {
        return odometry.getPosition().getY(DistanceUnit.INCH);
    }

    public double getAng() {
        return odometry.getPosition().getHeading(AngleUnit.DEGREES);
    }

    public void update() {
        odometry.update();
    }

    //drive on x


    //drive on y

    public void addTelemetry() {
        telemetry.addData("odometry x", getX());
        telemetry.addData("odometry y", getY());
        telemetry.addData("odometry heading", getAng());
    }
}
