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
import org.firstinspires.ftc.teamcode.subsystems.PollenArmSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShootOnMoveController;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TurretSubsystem;
import org.firstinspires.ftc.teamcode.util.PoseStorage;

/**
 * TeleOp principal da temporada BIOBUZZ.
 *
 * Projetado para operação completa por 1 piloto (gamepad1), mantendo controles
 * espelhados no gamepad2 caso um segundo operador esteja auxiliando.
 *
 * Integra: Tração Mecanum, Odometria Pinpoint, Turret contínua com duplo feedback analógico,
 * Shooter duplo com trava + compensação de tensão, Intake, Braço de Pólen e Shoot-on-Move.
 */
@Config
@TeleOp(name = "TeleOp Principal - BIOBUZZ", group = "Competition")
public class TeleOpPrincipal extends OpMode {

    // Parâmetros de comportamento e temporização editáveis pelo FTC Dashboard
    public static double TEMPO_SEQUENCIA_SEG = 2;      // Duração total da sequência de disparo
    public static double TEMPO_ESPERA_TRAVA_SEG = 0.5;   // Atraso após abrir a trava antes de ligar o intake
    public static boolean AUTO_AIM_DEFAULT = true;       // Inicia com Shoot-on-Move ligado
    public static boolean FIELD_CENTRIC_DEFAULT = true;  // Inicia com condução Field-Centric
    public static boolean REQUIRE_READY_TO_SHOOT = true; // Só alimenta quando turret e RPM estiverem prontos
    public static double PRECISION_DRIVE_MULTIPLIER = 0.45; // Fator de velocidade no Modo Precisão (R3)

    // Subsistemas do robô
    private MecanumDriveSubsystem drive;
    private OdometrySubsystem odometry;
    private TurretSubsystem turret;
    private ShooterSubsystem shooter;
    private IntakeSubsystem intake;
    private PollenArmSubsystem pollenArm;
    private ShootOnMoveController shootOnMove;

    // Estados de modo de operação
    private boolean autoAimEnabled = AUTO_AIM_DEFAULT;
    private boolean fieldCentric = FIELD_CENTRIC_DEFAULT;
    private boolean precisionMode = false;

    // Controle da máquina de estados da sequência de disparo (trava -> espera -> intake -> trava)
    private boolean sequenciaAtiva = false;
    private final ElapsedTime sequenciaTimer = new ElapsedTime();
    private final ElapsedTime loopTimer = new ElapsedTime();

    // Estados anteriores dos botões para detecção de borda de subida (executa 1 vez por clique)
    private boolean prevR1, prevL1, prevUp, prevDown, prevRight, prevLeft;
    private boolean prevX, prevR2, prevA, prevB, prevBack, prevStart, prevL3, prevR3;
    private boolean prevG2A, prevG2B, prevG2X, prevG2Y;
    private boolean prevG2Up, prevG2Down, prevG2Left, prevG2Right;

    @Override
    public void init() {
        // Envia telemetria simultaneamente para a Driver Station e para o FTC Dashboard
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // Habilita Bulk Caching automático nos REV/Control Hubs para reduzir latência de leitura I2C/analógica
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
        }

        // Inicializa todos os subsistemas
        drive = new MecanumDriveSubsystem(hardwareMap);
        odometry = new OdometrySubsystem(hardwareMap);
        turret = new TurretSubsystem(hardwareMap);
        shooter = new ShooterSubsystem(hardwareMap);
        intake = new IntakeSubsystem(hardwareMap);
        pollenArm = new PollenArmSubsystem(hardwareMap);
        shootOnMove = new ShootOnMoveController();

        // Restaura aliança e modos padrão
        shootOnMove.setAlliance(PoseStorage.alliance);
        autoAimEnabled = AUTO_AIM_DEFAULT;
        fieldCentric = FIELD_CENTRIC_DEFAULT;

        telemetry.addLine("Subsistemas BIOBUZZ inicializados!");
        telemetry.addData("Turret Dual Analog", turret.hasDualSensors() ? "SIM (Portas 0 e 1)" : "NAO (Apenas Porta 0)");
        telemetry.update();
    }

    @Override
    public void start() {
        loopTimer.reset();
    }

    @Override
    public void loop() {
        // Calcula dt (tempo entre ciclos) com proteção contra valores extremos
        double dt = loopTimer.seconds();
        loopTimer.reset();
        if (dt <= 0 || dt > 0.5) dt = 0.02;

        // 1. Atualiza pose (X, Y, Heading) e velocidades (Vx, Vy, Omega) pela Pinpoint
        odometry.update();

        // 2. Controle da tração Mecanum (Field-Centric / Robot-Centric + Modo Precisão no R3)
        if (risingEdge(gamepad1.back, prevBack)) {
            fieldCentric = !fieldCentric;
        }
        if (risingEdge(gamepad1.start, prevStart)) {
            odometry.zeroFieldCentricHeading();
        }
        if (risingEdge(gamepad1.right_stick_button, prevR3)) {
            precisionMode = !precisionMode;
        }
        prevBack = gamepad1.back;
        prevStart = gamepad1.start;
        prevR3 = gamepad1.right_stick_button;

        double driveScale = precisionMode ? PRECISION_DRIVE_MULTIPLIER : 1.0;
        double forward = -gamepad1.left_stick_y * driveScale;
        double strafe = -gamepad1.left_stick_x * driveScale;
        double turn = gamepad1.right_stick_x * driveScale;

        if (fieldCentric) {
            drive.driveFieldCentric(forward, strafe, turn, odometry.getHeadingRad());
        } else {
            drive.driveRobotCentric(forward, strafe, turn);
        }

        // 3. Alternar Shoot-on-Move (B em ambos os gamepads) e Aliança (L3 no gamepad1 ou X no gamepad2)
        if (risingEdge(gamepad1.b, prevB) || risingEdge(gamepad2.b, prevG2B)) {
            autoAimEnabled = !autoAimEnabled;
        }
        if (risingEdge(gamepad1.left_stick_button, prevL3) || risingEdge(gamepad2.x, prevG2X)) {
            shootOnMove.toggleAlliance();
            PoseStorage.alliance = shootOnMove.getAlliance();
        }
        prevB = gamepad1.b;
        prevL3 = gamepad1.left_stick_button;
        prevG2B = gamepad2.b;
        prevG2X = gamepad2.x;

        // 4. Cálculo de Shoot-on-Move e controle de Turret, Shooter e Braço
        ShootOnMoveController.ShootSolution solution = shootOnMove.calculate(odometry);

        if (autoAimEnabled) {
            // Modo automático: Shoot-on-Move controla ângulo da turret e RPM do shooter
            turret.setTargetAngle(solution.targetTurretAngleDeg, solution.turretFeedforwardDegPerSec);
            shooter.setTargetRPM(solution.targetRPM);

            // Com Auto-Aim ativo, R1/L1 ficam livres no gamepad1 para operar o braço de pólen
            if (risingEdge(gamepad1.right_bumper, prevR1)) pollenArm.cycleState();
            if (risingEdge(gamepad1.left_bumper, prevL1)) pollenArm.stow();
        } else {
            // Modo manual: piloto ajusta RPM (R1/L1 e D-pad Cima/Baixo) e Turret (D-pad Esq/Dir)
            if (risingEdge(gamepad1.right_bumper, prevR1)) shooter.adjustTargetRPM(ShooterSubsystem.RPM_STEP);
            if (risingEdge(gamepad1.left_bumper, prevL1)) shooter.adjustTargetRPM(-ShooterSubsystem.RPM_STEP);
            if (risingEdge(gamepad1.dpad_up, prevUp)) shooter.adjustTargetRPM(ShooterSubsystem.FINE_STEP);
            if (risingEdge(gamepad1.dpad_down, prevDown)) shooter.adjustTargetRPM(-ShooterSubsystem.FINE_STEP);
            if (risingEdge(gamepad1.dpad_right, prevRight)) turret.adjustTargetAngle(TurretSubsystem.TURRET_STEP_DEG);
            if (risingEdge(gamepad1.dpad_left, prevLeft)) turret.adjustTargetAngle(-TurretSubsystem.TURRET_STEP_DEG);
        }

        prevR1 = gamepad1.right_bumper;
        prevL1 = gamepad1.left_bumper;
        prevUp = gamepad1.dpad_up;
        prevDown = gamepad1.dpad_down;
        prevRight = gamepad1.dpad_right;
        prevLeft = gamepad1.dpad_left;

        // R2 liga/desliga o shooter; X zera RPM e cancela qualquer disparo em andamento
        boolean r2 = gamepad1.right_trigger > 0.5;
        if (risingEdge(r2, prevR2)) {
            shooter.toggle();
        }
        if (risingEdge(gamepad1.x, prevX)) {
            shooter.setTargetRPM(0);
            shooter.setEnabled(false);
            sequenciaAtiva = false;
        }
        prevR2 = r2;
        prevX = gamepad1.x;

        // 5. Sequência de disparo (A) e controle manual do Intake (L2 / Y no gamepad1 ou L2 / R2 no gamepad2)
        boolean triggerSeq = risingEdge(gamepad1.a, prevA) || risingEdge(gamepad2.a, prevG2A);
        if (triggerSeq && !sequenciaAtiva) {
            sequenciaAtiva = true;
            sequenciaTimer.reset();
        }
        prevA = gamepad1.a;
        prevG2A = gamepad2.a;

        boolean manualIn = (gamepad1.left_trigger > 0.5) || (gamepad2.left_trigger > 0.5);
        boolean manualOut = gamepad1.y || (gamepad2.right_trigger > 0.5);

        // Tolerância angular dinâmica: mais permissiva de perto (< 100 pol.) e mais rígida de longe
        double aimToleranceDeg = (solution.effectiveDistanceInches < 100.0) ? 2.0 : 0.8;
        boolean readyToShoot = !REQUIRE_READY_TO_SHOOT
                || !autoAimEnabled
                || (shooter.isAtTargetRPM() && turret.isAligned(aimToleranceDeg));

        if (sequenciaAtiva) {
            if (sequenciaTimer.seconds() < TEMPO_SEQUENCIA_SEG) {
                shooter.unlock(); // Abre a trava imediatamente
                if (sequenciaTimer.seconds() > TEMPO_ESPERA_TRAVA_SEG && readyToShoot) {
                    intake.in();  // Alimenta o projétil apenas após abrir a trava e estabilizar mira/RPM
                } else {
                    intake.stop();
                }
            } else {
                intake.stop();
                shooter.lock();   // Fecha a trava ao terminar
                sequenciaAtiva = false;
            }
        } else {
            shooter.lock();
            if (manualIn) {
                intake.in();
            } else if (manualOut) {
                intake.out();
            } else {
                intake.stop();
            }
        }

        // 6. Controles dedicados do Braço de Pólen BIOBUZZ no Gamepad 2 (apoio/operador)
        if (risingEdge(gamepad2.y, prevG2Y)) {
            pollenArm.cycleState();
        }
        if (risingEdge(gamepad2.dpad_up, prevG2Up)) {
            pollenArm.releasePollen();
        }
        if (risingEdge(gamepad2.dpad_left, prevG2Left) || risingEdge(gamepad2.dpad_right, prevG2Right)) {
            pollenArm.ready();
        }
        if (risingEdge(gamepad2.dpad_down, prevG2Down)) {
            pollenArm.stow();
        }
        prevG2Y = gamepad2.y;
        prevG2Up = gamepad2.dpad_up;
        prevG2Down = gamepad2.dpad_down;
        prevG2Left = gamepad2.dpad_left;
        prevG2Right = gamepad2.dpad_right;

        // 7. Atualiza as malhas fechadas de controle da Turret e do Shooter
        turret.update(dt);
        shooter.update(dt);

        // 8. Telemetria para Driver Station e FTC Dashboard
        telemetry.addData("Modo Drive", "%s%s",
                fieldCentric ? "FIELD-CENTRIC" : "ROBOT-CENTRIC",
                precisionMode ? " [PRECISAO]" : "");
        telemetry.addData("Pose (X, Y, Deg)", "%.1f, %.1f, %.1f°",
                odometry.getX(), odometry.getY(), odometry.getHeadingDeg());
        telemetry.addData("Vel (Vx, Vy)", "%.1f, %.1f in/s", odometry.getVx(), odometry.getVy());
        telemetry.addLine("--- SHOOT ON MOVE ---");
        telemetry.addData("Auto-Aim (B)", autoAimEnabled ? "ATIVO" : "MANUAL");
        telemetry.addData("Alianca / Alvo", "%s - Alvo %d (L3 / G2 X)",
                shootOnMove.getAlliance(), solution.activeTargetIndex);
        telemetry.addData("Dist Real / Efetiva", "%.1f / %.1f in (Em alcance: %s)",
                solution.rawDistanceInches, solution.effectiveDistanceInches, solution.inRange ? "SIM" : "NAO");
        telemetry.addLine("--- SHOOTER & TRAVA ---");
        telemetry.addData("Shooter (R2)", shooter.isEnabled() ? "LIGADO" : "DESLIGADO");
        telemetry.addData("RPM Alvo / Atual", "%.0f / (%.0f | %.0f)",
                shooter.getTargetRPM(), shooter.getFilteredRpm1(), shooter.getFilteredRpm2());
        telemetry.addData("Pronto p/ Disparo", shooter.isAtTargetRPM() && turret.isAligned(aimToleranceDeg));
        telemetry.addData("Sequencia (A)", sequenciaAtiva ? "DISPARANDO" : "TRAVADA");
        telemetry.addLine("--- TURRET ---");
        telemetry.addData("Turret Alvo / Atual", "%.1f° / %.1f° (Erro: %.1f°)",
                turret.getTargetAngleDeg(), turret.getCurrentAngleDeg(), turret.getErrorDeg());
        telemetry.addData("Turret Power", "%.2f", turret.getPower());
        telemetry.addLine("--- BRACO BIOBUZZ ---");
        telemetry.addData("Estado Braco", "%s (Pos: %.2f)", pollenArm.getState(), pollenArm.getPosition());
        telemetry.update();
    }

    @Override
    public void stop() {
        // Salva a última pose conhecida e para todos os atuadores por segurança
        PoseStorage.save(odometry.getX(), odometry.getY(), odometry.getHeadingRad());
        drive.stop();
        shooter.stop();
        intake.stop();
        turret.stop();
    }

    /** Retorna true apenas no instante em que o botão passa de solto para pressionado. */
    private static boolean risingEdge(boolean current, boolean previous) {
        return current && !previous;
    }
}
