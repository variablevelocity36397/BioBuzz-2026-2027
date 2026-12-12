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
                Controller primaryTranslationalForward = Controller.proportional(0.40964330879096045);
                Controller secondaryTranslationalForward = Controller.proportional(0.15135225672745597);
                Controller primaryTranslationalLateral = Controller.proportional(0.6072124791368636);
                Controller secondaryTranslationalLateral = Controller.proportional(0.22434878602480812);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.014223019498732462));
                c.brake.set(Controller.proportionalFeedforward(0.012089566573922591));

                c.headingFeedback.set(Controller.proportional(5.413196873479505));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.05322513994487805, 0.006562896080792348));

                c.linearBrakeCoefficients.set(Matrix.diag(0.10872976892887389, 0.0777878844371657));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.0015438176223090392, 0.0016821885115568488));

                c.maxAchievableForwardVelocity.set(70.368283586618);
                c.maxAchievableStrafeVelocity.set(57.67866853928926);
                c.naturalForwardDeceleration.set(27.482538405130963);
                c.naturalStrafeDeceleration.set(66.92624456394564);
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
