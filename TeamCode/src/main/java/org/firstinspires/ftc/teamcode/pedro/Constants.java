package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.PinpointConfig;
import com.pedropathing.revhub.localizers.PinpointLocalizer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.Purple.Components.Drive.AvoidanceDrivetrain;

public class Constants {

    public static Follower create(HardwareMap h) {
        Drivetrain base = new Mecanum(h, drivetrainConfig);
        final Follower[] holder = new Follower[1];
        Drivetrain avoided = new AvoidanceDrivetrain(base, () -> holder[0].pose());

        Follower follower = new Follower(
                new PinpointLocalizer(h, localizerConfig),
                avoided,
                new Foresight(foresightConfig)
        );
        holder[0] = follower;
        return follower;
    }

    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("FL");
        c.frontRightName.set("FR");
        c.backLeftName.set("BL");
        c.backRightName.set("BR");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("odo");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(-5.75);
        c.yPodOffset.set(-2.45);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    public static ForesightConfig foresightConfig = new ForesightConfig(c -> {
        Controller primaryTranslationalForward = Controller.proportional(0.2391979582276686);
        Controller secondaryTranslationalForward = Controller.proportional(0.088377254077966);
        Controller primaryTranslationalLateral = Controller.proportional(0.3274341306711003);
        Controller secondaryTranslationalLateral = Controller.proportional(0.12097816208186368);

        c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
        c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

        c.coast.set(Controller.proportionalFeedforward(0.016442202753072836));
        c.brake.set(Controller.proportionalFeedforward(0.013975872340111911));

        c.headingFeedback.set(Controller.proportional(4.249008340926336));
        c.headingBrakeCoefficients.set(Vector2D.cartesian(0.04486062243803318, 0.004247977238854454));

        c.linearBrakeCoefficients.set(Matrix.diag(0.0830214408499264, 0.04397322359751326));
        c.quadraticBrakeCoefficients.set(Matrix.diag(6.474193982704548E-4, 0.0017398776950432312));

        c.maxAchievableForwardVelocity.set(63.43686248089555);
        c.maxAchievableStrafeVelocity.set(50.83674207515986);
        c.naturalForwardDeceleration.set(32.951582153976);
        c.naturalStrafeDeceleration.set(57.278953861759234);
    });
}