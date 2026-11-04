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

public class Constants {

    // 1) MECANUM -> AutoTune "Mecanum Procedure"
    public static MecanumConfig drivetrainConfig = new MecanumConfig(c -> {
        c.frontLeftName.set("FE");
        c.frontRightName.set("FD");
        c.backLeftName.set("TE");
        c.backRightName.set("TD");
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);

            }
    );

    // 2) PINPOINT -> AutoTune "Pinpoint Procedure"
    // Valores provisorios: cole aqui o PinpointConfig gerado (inclui tipo de pod).
    public static PinpointConfig localizerConfig = new PinpointConfig(c -> {
        c.name.set("pinpoint");
        c.podType.set(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        c.xPodOffset.set(4.724851593257874);
        c.yPodOffset.set(-121.22012641486222);
        c.xPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.yPodDirection.set(GoBildaPinpointDriver.EncoderDirection.FORWARD);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
    });

    // 3) FORESIGHT -> AutoTune "Foresight Procedure"
    // Placeholders: substitua o bloco inteiro pelo resultado do AutoTune.
    public static ForesightConfig foresightConfig = new ForesightConfig(
            c -> {
                Controller primaryTranslationalForward = Controller.proportional(0.14030056432392274);
                Controller secondaryTranslationalForward = Controller.proportional(0.05183730961756624);
                Controller primaryTranslationalLateral = Controller.proportional(0.22943396149535197);
                Controller secondaryTranslationalLateral = Controller.proportional(0.08476971818417274);

                c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
                c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

                c.coast.set(Controller.proportionalFeedforward(0.016083800638704102));
                c.brake.set(Controller.proportionalFeedforward(0.013671230542898486));

                c.headingFeedback.set(Controller.proportional(3.0153038859526506));
                c.headingBrakeCoefficients.set(Vector2D.cartesian(0.03884542648881648, 0.007375120900968887));

                c.linearBrakeCoefficients.set(Matrix.diag(0.045431981393002495, 0.028317895735996107));
                c.quadraticBrakeCoefficients.set(Matrix.diag(0.002067935711107025, 0.002278485083643862));

                c.maxAchievableForwardVelocity.set(64.48057708995073);
                c.maxAchievableStrafeVelocity.set(54.78877186525932);
                c.naturalForwardDeceleration.set(30.88957522476452);
                c.naturalStrafeDeceleration.set(62.56950137478448);
            }
    );

    public static Follower create(HardwareMap hardwareMap) {
        return new Follower(
                new PinpointLocalizer(hardwareMap, localizerConfig),
                new Mecanum(hardwareMap, drivetrainConfig),
                new Foresight(foresightConfig)
        );
    }
}