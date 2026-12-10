package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.MecanumDriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.OdometrySubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShootOnMoveController;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.util.PoseStorage;

/**
 * TeleOp dedicado para calibrar a LUT (Distância -> RPM) pelo FTC Dashboard.
 *
 * Como usar:
 * 1. Posicione o robô em uma distância conhecida (ex.: 24", 60", 108").
 * 2. A turret mira automaticamente no alvo (ou alterne para manual com B).
 * 3. Ajuste o RPM pelo Dashboard (TEST_RPM com USE_DASHBOARD_RPM = true) ou pelos botões R1/L1 e D-pad Cima/Baixo.
 * 4. Ligue o shooter com R2 e dispare com A. Quando acertar, anote a Distância Real e o RPM na telemetria.
 */
@Config
@TeleOp(name = "Calibracao LUT - Shooter", group = "Calibracao")
public class CalibracaoLUT extends OpMode {

    // Ative no Dashboard para digitar o RPM exato diretamente pelo navegador
    public static boolean USE_DASHBOARD_RPM = false;
    public static double TEST_RPM = 3200.0;

    public static double TEMPO_SEQUENCIA_SEG = 1.5;
    public static double TEMPO_ESPERA_TRAVA_SEG = 0.5;

    private MecanumDriveSubsystem drive;
    private OdometrySubsystem odometry;
    private TurretSubsystem turret;
    private ShooterSubsystem shooter;
    private IntakeSubsystem intake;
    private ShootOnMoveController shootOnMove;

    private boolean autoAimTurret = true;
    private boolean sequenciaAtiva = false;
    private final ElapsedTime sequenciaTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();

    private boolean prevR1, prevL1, prevUp, prevDown, prevRight, prevLeft;
    private boolean prevR2, prevA, prevB, prevX, prevL3, prevStart;

    @Override
    public void init() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        drive = new MecanumDriveSubsystem(hardwareMap);
        odometry = new OdometrySubsystem(hardwareMap);
        turret = new TurretSubsystem(hardwareMap);
        shooter = new ShooterSubsystem(hardwareMap);
        intake = new IntakeSubsystem(hardwareMap);
        shootOnMove = new ShootOnMoveController();
        shootOnMove.setAlliance(PoseStorage.alliance);

        shooter.setTargetRPM(TEST_RPM);

        telemetry.addLine("Calibracao LUT pronta! Ligue o shooter com R2 e ajuste o RPM.");
        telemetry.update();
    }

    @Override
    public void start() {
        loopTimer.reset();
    }

    @Override
    public void loop() {
        double dt = loopTimer.seconds();
        loopTimer.reset();
        if (dt <= 0 || dt > 0.5) dt = 0.02;

        // 1. Odometria e Tração
        odometry.update();
        if (risingEdge(gamepad1.start, prevStart)) {
            odometry.zeroFieldCentricHeading();
        }
        prevStart = gamepad1.start;

        drive.driveFieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                gamepad1.right_stick_x,
                odometry.getHeadingRad()
        );

        // 2. Alternar Aliança (L3) e Mira Automática da Turret (B)
        if (risingEdge(gamepad1.left_stick_button, prevL3)) {
            shootOnMove.toggleAlliance();
            PoseStorage.alliance = shootOnMove.getAlliance();
        }
        if (risingEdge(gamepad1.b, prevB)) {
            autoAimTurret = !autoAimTurret;
        }
        prevL3 = gamepad1.left_stick_button;
        prevB = gamepad1.b;

        ShootOnMoveController.ShootSolution solution = shootOnMove.calculate(odometry);

        if (autoAimTurret) {
            turret.setTargetAngle(solution.targetTurretAngleDeg, solution.turretFeedforwardDegPerSec);
        } else {
            if (risingEdge(gamepad1.dpad_right, prevRight)) turret.adjustTargetAngle(TurretSubsystem.TURRET_STEP_DEG);
            if (risingEdge(gamepad1.dpad_left, prevLeft)) turret.adjustTargetAngle(-TurretSubsystem.TURRET_STEP_DEG);
        }
        prevRight = gamepad1.dpad_right;
        prevLeft = gamepad1.dpad_left;

        // 3. Ajuste de RPM (Dashboard ou Controle)
        if (USE_DASHBOARD_RPM) {
            shooter.setTargetRPM(TEST_RPM);
        } else {
            if (risingEdge(gamepad1.right_bumper, prevR1)) shooter.adjustTargetRPM(ShooterSubsystem.RPM_STEP);
            if (risingEdge(gamepad1.left_bumper, prevL1)) shooter.adjustTargetRPM(-ShooterSubsystem.RPM_STEP);
            if (risingEdge(gamepad1.dpad_up, prevUp)) shooter.adjustTargetRPM(ShooterSubsystem.FINE_STEP);
            if (risingEdge(gamepad1.dpad_down, prevDown)) shooter.adjustTargetRPM(-ShooterSubsystem.FINE_STEP);
        }
        prevR1 = gamepad1.right_bumper;
        prevL1 = gamepad1.left_bumper;
        prevUp = gamepad1.dpad_up;
        prevDown = gamepad1.dpad_down;

        // R2: liga/desliga shooter | X: desliga tudo
        boolean r2 = gamepad1.right_trigger > 0.5;
        if (risingEdge(r2, prevR2)) shooter.toggle();
        if (risingEdge(gamepad1.x, prevX)) {
            shooter.setEnabled(false);
            sequenciaAtiva = false;
        }
        prevR2 = r2;
        prevX = gamepad1.x;

        // 4. Sequência de disparo (A) e Intake manual (L2 / Y)
        if (risingEdge(gamepad1.a, prevA) && !sequenciaAtiva) {
            sequenciaAtiva = true;
            sequenciaTimer.reset();
        }
        prevA = gamepad1.a;

        if (sequenciaAtiva) {
            if (sequenciaTimer.seconds() < TEMPO_SEQUENCIA_SEG) {
                shooter.unlock();
                if (sequenciaTimer.seconds() > TEMPO_ESPERA_TRAVA_SEG) {
                    intake.in();
                } else {
                    intake.stop();
                }
            } else {
                intake.stop();
                shooter.lock();
                sequenciaAtiva = false;
            }
        } else {
            shooter.lock();
            if (gamepad1.left_trigger > 0.5) intake.in();
            else if (gamepad1.y) intake.out();
            else intake.stop();
        }

        // 5. Atualiza Turret e Shooter
        turret.update(dt);
        shooter.update(dt);

        // 6. Telemetria focada em calibração da LUT (enviada para Driver Station e FTC Dashboard)
        telemetry.addData("DISTANCIA REAL (pol.)", solution.rawDistanceInches);
        telemetry.addData("Alianca / Alvo", "%s - Alvo %d (L3)", shootOnMove.getAlliance(), solution.activeTargetIndex);
        telemetry.addData("RPM ALVO", "%.0f (%s)", shooter.getTargetRPM(), USE_DASHBOARD_RPM ? "Dashboard" : "Controle");
        telemetry.addData("RPM ATUAL (M1 | M2)", "%.0f | %.0f", shooter.getFilteredRpm1(), shooter.getFilteredRpm2());
        telemetry.addData("Shooter (R2)", shooter.isEnabled() ? "LIGADO" : "DESLIGADO");
        telemetry.addData("Turret (B)", "%s | Alvo: %.1f° | Atual: %.1f°",
                autoAimTurret ? "AUTO" : "MANUAL", turret.getTargetAngleDeg(), turret.getCurrentAngleDeg());
        telemetry.update();
    }

    @Override
    public void stop() {
        drive.stop();
        shooter.stop();
        intake.stop();
        turret.stop();
    }

    private static boolean risingEdge(boolean current, boolean previous) {
        return current && !previous;
    }
}
