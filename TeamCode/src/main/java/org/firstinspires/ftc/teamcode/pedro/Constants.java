package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.controllers.Controller;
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

/**
 * Pedro config, tuned on the robot. Retune order: MecanumTuner -> paste drivetrainConfig, PinpointTuner -> paste
 * localizerConfig, ForesightTuner -> paste foresightConfig.
 */
public class Constants {
    // Values from the last commit (before the metal robot): replace with the PinpointTuner result when Pedro is retuned
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("flwheel");
        c.frontRightName.set("frwheel");
        c.backLeftName.set("blwheel");
        c.backRightName.set("brwheel");
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(3.4256038515586558);
        c.yPodOffset.set(-8.376880555640994);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.REVERSED);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.3724936700327737);
                Controller secondaryTranslationalForward = Controller.proportional(0.13762645786293567);
                Controller primaryTranslationalLateral = Controller.proportional(0.5538137290191281);
                Controller secondaryTranslationalLateral = Controller.proportional(0.20461937469718655);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.013029807346829009));
                c.brake.set(Controller.proportionalFeedforward(0.011075336244804657));

                c.headingFeedback.set(Controller.proportional(5.833615125421522));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05451454169824567, 0.006042034401142249));

                c.linearBrakeCoefficients.set(Matrix.diag(0.12936226574925377, 0.08391542197748791));
                c.quadraticBrakeCoefficients.set(Matrix.diag(9.032748768369984E-4, 0.0014319475790918635));

                c.maxAchievableForwardVelocity.set(75.35289847396594);
                c.maxAchievableStrafeVelocity.set(59.09770405720734);
                c.naturalForwardDeceleration.set(34.13509525654808);
                c.naturalStrafeDeceleration.set(65.21768243146363);
            }
    );

    public static Follower create(HardwareMap h) {
        return new Follower(
                new PinpointLocalizer(h, localizerConfig),
                new Mecanum(h, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}
