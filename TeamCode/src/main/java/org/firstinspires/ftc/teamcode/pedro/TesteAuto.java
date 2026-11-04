package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;

@Autonomous(name = "Teste Pedro 3 - Linha", group = "Teste")
public class TesteAuto extends OpMode {

    private Follower follower;

    // Poses em graus: p.of(x, y, heading)
    private final PoseFactory p = PoseFactory.degrees();
    private final Pose startPose = p.of(24, 24, 0);
    private final Pose endPose = p.of(48, 24, 0); // 24 pol. para frente

    private Path ida() {
        return line(startPose, endPose).linear(startPose, endPose);
    }

    private Path volta() {
        return line(endPose, startPose).linear(endPose, startPose);
    }

    // 0 = parado, 1 = indo, 2 = voltando, 3 = terminou
    private int state = 0;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);
        follower.update();

        telemetry.addLine("Pronto. Robo na pose inicial?");
        telemetry.update();
    }

    @Override
    public void start() {
        follower.follow(ida());
        state = 1;
    }

    @Override
    public void loop() {
        follower.update();

        switch (state) {
            case 1:
                if (!follower.isBusy()) {
                    follower.follow(volta());
                    state = 2;
                }
                break;
            case 2:
                if (!follower.isBusy()) {
                    state = 3;
                }
                break;
            default:
                break;
        }

        telemetry.addData("Estado", state);
        telemetry.addData("X", follower.pose().x());
        telemetry.addData("Y", follower.pose().y());
        telemetry.addData("Heading (graus)", Math.toDegrees(follower.pose().heading()));
        telemetry.addData("Modo do follower", follower.mode());
        telemetry.addData("Completo do path (0-1)", follower.completion());
        telemetry.addData("Distancia restante", follower.remainingDistance());
        telemetry.update();
    }
}