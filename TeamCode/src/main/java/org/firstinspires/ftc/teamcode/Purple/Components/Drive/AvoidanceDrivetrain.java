package org.firstinspires.ftc.teamcode.Purple.Components.Drive;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.math.Pose;
import org.firstinspires.ftc.teamcode.Purple.Components.Drive.PurpleDrive;

import java.util.Map;
import java.util.function.Supplier;

public class AvoidanceDrivetrain implements Drivetrain {

    private final Drivetrain delegate;
    private final Supplier<Pose> poseSupplier;

    public AvoidanceDrivetrain(Drivetrain delegate, Supplier<Pose> poseSupplier) {
        this.delegate = delegate;
        this.poseSupplier = poseSupplier;
    }

    @Override
    public void drive(DrivePowers powers, boolean useBrakeMode) {
        // If avoidance is toggled off globally, bypass the math entirely.
        if (!PurpleDrive.AVOID_OBSTACLES) {
            delegate.drive(powers, useBrakeMode);
            return;
        }

        double forward = powers.forward();
        double strafe  = powers.strafe();
        double turn    = powers.turn();

        Pose pose = poseSupplier.get();
        if (pose != null) {
            double[] safe = PurpleDrive.applyObstacleAvoidanceStatic(
                    forward, strafe, pose, PurpleDrive.MAX_POWER);
            forward = safe[0];
            strafe  = safe[1];
        }

        DrivePowers adjusted = new DrivePowers(forward, strafe, turn);
        delegate.drive(adjusted, useBrakeMode);
    }

    @Override
    public double maxScaling(DrivePowers powers, DrivePowers current) {
        return delegate.maxScaling(powers, current);
    }

    @Override
    public void stop() {
        delegate.stop();
    }

    @Override
    public void stop(boolean useBrakeMode) {
        delegate.stop(useBrakeMode);
    }

    @Override
    public Map<String, Object> debug() {
        return delegate.debug();
    }

    @Override
    public double interpolateVelocity(double v, double v1, double v2) {
        return delegate.interpolateVelocity(v, v1, v2);
    }

    @Override
    public double interpolateAcceleration(double xRadius, double yRadius, double theta) {
        return delegate.interpolateAcceleration(xRadius, yRadius, theta);
    }
}