package org.firstinspires.ftc.teamcode.DragonsPathing.Tuning;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import org.firstinspires.ftc.teamcode.DragonsPathing.Config.FollowerConstants;
import org.firstinspires.ftc.teamcode.DragonsPathing.Controllers.PIDF;
import org.firstinspires.ftc.teamcode.DragonsPathing.Drive.MecanumDrive;
import org.firstinspires.ftc.teamcode.DragonsPathing.Localizer.Localizer;
import org.firstinspires.ftc.teamcode.DragonsPathing.Math.PathMath;

@TeleOp(name = "DP - Motion Characterization")
public class MotionCharacterization extends OpMode {

    // =========================================
    // CONFIGURATION
    // =========================================

    private static final double WINDOW_TIME = 0.20;
    private static final double STABLE_PERCENT = 0.03;
    private static final double STABLE_ABSOLUTE = 3.0;
    private static final int STABLE_WINDOWS = 2;

    private static final double MIN_CRUISE_SPEED = 10.0;

    private static final double STOP_SPEED = 3.0;
    private static final double SETTLE_TIME = 0.12;

    private static final double FILTER_TAU = 0.04;

    // =========================================
    // HEADING CORRECTION
    // =========================================

    private static final boolean ENABLE_HEADING_CORRECTION = true;

    private static final double MAX_HEADING_POWER = 0.25;
    private static final double HEADING_TOLERANCE = 1.0;

    private PIDF pidH;

    private double headingError;
    private double headingCorrection;

    private double effectivePower;
    private double minimumEffectivePower;

    // =========================================
    // SAFETY LIMITS
    // =========================================

    private static final double MAX_DRIVE_DISTANCE = 200;
    private static final double MAX_TOTAL_DISTANCE = 290;

    private static final double MAX_DRIVE_TIME = 3.0;
    private static final double MAX_BRAKE_TIME = 2.0;

    private static final double MAX_HEADING_ERROR = 30                                                                                                                                                              ;
    private static final double MAX_LATERAL_ERROR = 20;

    private static final int MAX_SAMPLES = 4096;

    // =========================================
    // STATES
    // =========================================

    private enum State {
        IDLE,
        ACCELERATING,
        CRUISING,
        BRAKING,
        FINISHED,
        ABORTED
    }

    private State state = State.IDLE;

    private MecanumDrive drive;
    private Localizer localizer;

    // =========================================
    // TEST CONFIGURATION
    // =========================================

    private boolean axisX = true;
    private int direction = 1;

    private double power = 0.4;
    private double testPower;

    private double bodyX;
    private double bodyY;

    private double tx;
    private double ty;

    private String testDirection = "";

    // =========================================
    // POSITION & VELOCITY
    // =========================================

    private double startX;
    private double startY;
    private double startHeading;

    private double distance;
    private double lateralError;

    private double velocity;
    private double filteredVelocity;
    private double peakVelocity;

    // =========================================
    // TIMING
    // =========================================

    private double startTime;
    private double previousTime;
    private double dt;

    private double windowStart;
    private double lastTelemetry;

    // =========================================
    // CRUISE DETECTION
    // =========================================

    private double windowSum;
    private int windowSamples;

    private double previousMean = Double.NaN;

    private double stableSum;
    private int stableCount;

    private boolean plateauDetected;

    // =========================================
    // BRAKING
    // =========================================

    private double brakeStartTime;
    private double brakeStartDistance;
    private double brakeStartVelocity;

    private double stopCandidateTime = Double.NaN;
    private double stopCandidateDistance;

    // =========================================
    // RESULTS
    // =========================================

    private double maxVelocity = Double.NaN;
    private double maxAcceleration = Double.NaN;
    private double maxDeceleration = Double.NaN;

    private double averageDeceleration = Double.NaN;

    private double brakingDistance;
    private double brakingTime;

    private String message = "Select direction";

    // =========================================
    // DATA BUFFER
    // =========================================

    private final double[] timeSamples =
            new double[MAX_SAMPLES];

    private final double[] velocitySamples =
            new double[MAX_SAMPLES];

    private int sampleCount;

    // =========================================
    // GAMEPAD
    // =========================================

    private boolean previousA;
    private boolean previousRB;
    private boolean previousLB;

    // =========================================
    // INITIALIZATION
    // =========================================

    @Override
    public void init() {

        drive = new MecanumDrive(hardwareMap);

        localizer = new Localizer(
                hardwareMap,
                0,
                0,
                0,
                1,
                1
        );

        pidH = new PIDF(
                FollowerConstants.kpH,
                FollowerConstants.kiH,
                FollowerConstants.kdH,
                FollowerConstants.ksH
        );

        pidH.setTolerance(HEADING_TOLERANCE);

        pidH.setOutputLimits(
                -MAX_HEADING_POWER,
                MAX_HEADING_POWER
        );

        String[] motors = {
                "lf",
                "lr",
                "rf",
                "rr"
        };

        for (String name : motors) {

            hardwareMap.get(DcMotorEx.class, name)
                    .setMode(
                            DcMotorEx.RunMode.RUN_WITHOUT_ENCODER
                    );
        }

        drive.stop();

        telemetry.addLine("DRAGONS PATHING V5");
        telemetry.addLine("Motion Characterization");
        telemetry.addLine("Initialization complete");

        telemetry.update();
    }

    @Override
    public void init_loop() {

        localizer.getPose();

        telemetry.addData(
                "Pinpoint",
                localizer.pinpoint.getDeviceStatus()
        );

        telemetry.addData(
                "Heading",
                localizer.getHeading()
        );

        telemetry.addData(
                "Heading correction",
                ENABLE_HEADING_CORRECTION
        );

        telemetry.update();
    }

    // =========================================
    // MAIN LOOP
    // =========================================

    @Override
    public void loop() {

        boolean pressedA =
                gamepad1.a && !previousA;

        boolean pressedRB =
                gamepad1.right_bumper && !previousRB;

        boolean pressedLB =
                gamepad1.left_bumper && !previousLB;

        previousA = gamepad1.a;
        previousRB = gamepad1.right_bumper;
        previousLB = gamepad1.left_bumper;

        // Interrupção manual.

        if (gamepad1.b && isRunning()) {

            abort("Manual interruption");
        }

        // Atualização da odometria.

        try {

            localizer.getPose();

        } catch (RuntimeException e) {

            abort("Localizer communication error");

            telemetry.addLine(message);
            telemetry.update();

            return;
        }

        double now = System.nanoTime() / 1e9;

        if (!isRunning()) {

            selectDirection();

            if (pressedRB) {

                power = Math.min(
                        1,
                        power + 0.1
                );
            }

            if (pressedLB) {

                power = Math.max(
                        0.1,
                        power - 0.1
                );
            }

            if (pressedA && !gamepad1.b) {

                startTest(now);
            }

        } else {

            updateMeasurements(now);

            if (isRunning()) {

                switch (state) {

                    case ACCELERATING:
                    case CRUISING:

                        updateAcceleration(now);

                        // Somente reaplica potência caso
                        // o robô ainda não esteja freando.

                        if (state == State.ACCELERATING
                                || state == State.CRUISING) {

                            applyTestPower();
                        }

                        break;

                    case BRAKING:

                        updateBraking(now);

                        break;
                }
            }
        }

        // Telemetria limitada a aproximadamente 10 Hz.

        if (now - lastTelemetry >= 0.1) {

            showTelemetry();

            lastTelemetry = now;
        }
    }

    // =========================================
    // DIRECTION SELECTION
    // =========================================

    private void selectDirection() {

        if (gamepad1.dpad_up) {

            axisX = true;
            direction = 1;

        } else if (gamepad1.dpad_down) {

            axisX = true;
            direction = -1;

        } else if (gamepad1.dpad_left) {

            axisX = false;
            direction = 1;

        } else if (gamepad1.dpad_right) {

            axisX = false;
            direction = -1;
        }
    }

    // =========================================
    // START EXPERIMENT
    // =========================================

    private void startTest(double now) {

        if (!validLocalizer()) {

            message = "Pinpoint not ready";

            return;
        }

        double currentSpeed = Math.hypot(
                localizer.getVelocityXVector(),
                localizer.getVelocityYVector()
        );

        if (currentSpeed > STOP_SPEED
                || Math.abs(localizer.getAngularVelocity()) > 3) {

            message = "Robot must be stationary";

            return;
        }

        startX = localizer.getX();
        startY = localizer.getY();

        // Heading que será mantido durante o teste.

        startHeading = localizer.getHeading();

        bodyX = axisX ? direction : 0;
        bodyY = axisX ? 0 : direction;

        testPower = power;

        testDirection = getSelectedDirection();

        // Direção inicial no referencial global.

        double rad = Math.toRadians(startHeading);

        double cos = Math.cos(rad);
        double sin = Math.sin(rad);

        tx = bodyX * cos - bodyY * sin;
        ty = bodyX * sin + bodyY * cos;

        // Reset do PIDF.

        pidH.reset();

        headingCorrection = 0;
        headingError = 0;

        effectivePower = testPower;
        minimumEffectivePower = testPower;

        // Reset dos dados experimentais.

        distance = 0;
        lateralError = 0;

        velocity = 0;
        filteredVelocity = 0;
        peakVelocity = 0;

        maxVelocity = Double.NaN;
        maxAcceleration = Double.NaN;
        maxDeceleration = Double.NaN;

        averageDeceleration = Double.NaN;

        brakingDistance = 0;
        brakingTime = 0;

        plateauDetected = false;

        previousMean = Double.NaN;

        stableCount = 0;
        stableSum = 0;

        windowSum = 0;
        windowSamples = 0;

        sampleCount = 0;

        dt = 0;

        startTime = now;
        previousTime = now;
        windowStart = now;

        stopCandidateTime = Double.NaN;

        recordSample(0, 0);

        state = State.ACCELERATING;

        message = "Accelerating";

        applyTestPower();
    }

    // =========================================
    // MEASUREMENTS
    // =========================================

    private void updateMeasurements(double now) {

        if (!validLocalizer()) {

            abort("Invalid Pinpoint data");

            return;
        }

        dt = now - previousTime;

        previousTime = now;

        if (dt <= 0 || dt > 0.20) {

            abort("Invalid loop interval");

            return;
        }

        double dx = localizer.getX() - startX;
        double dy = localizer.getY() - startY;

        // Projeção longitudinal da posição.

        distance = dx * tx + dy * ty;

        // Projeção normal da posição.

        lateralError = -dx * ty + dy * tx;

        double vx = localizer.getVelocityXVector();
        double vy = localizer.getVelocityYVector();

        // Projeção da velocidade na direção do teste.

        velocity = vx * tx + vy * ty;

        // Filtro passa-baixa.

        double alpha = dt / (FILTER_TAU + dt);

        filteredVelocity += alpha
                * (velocity - filteredVelocity);

        peakVelocity = Math.max(
                peakVelocity,
                filteredVelocity
        );

        // Erro angular.

        headingError = PathMath.normalizeAngle(
                startHeading - localizer.getHeading()
        );

        // Limites de segurança.

        if (Math.abs(headingError) > MAX_HEADING_ERROR) {

            abort("Excessive heading deviation");

            return;
        }

        if (Math.abs(lateralError) > MAX_LATERAL_ERROR) {

            abort("Excessive lateral deviation");

            return;
        }

        if (Math.hypot(dx, dy) >= MAX_TOTAL_DISTANCE) {

            abort("Maximum displacement exceeded");
        }
    }

    // =========================================
    // ACCELERATION & CRUISE
    // =========================================

    private void updateAcceleration(double now) {

        if (sampleCount >= MAX_SAMPLES) {

            abort("Sample buffer full");

            return;
        }

        recordSample(
                now - startTime,
                filteredVelocity
        );

        // Inicia a frenagem caso os limites
        // de deslocamento ou tempo sejam atingidos.

        if (distance >= MAX_DRIVE_DISTANCE
                || now - startTime >= MAX_DRIVE_TIME) {

            startBraking(
                    now,
                    "Drive limit reached before plateau"
            );

            return;
        }

        windowSum += filteredVelocity;

        windowSamples++;

        if (now - windowStart < WINDOW_TIME) {

            return;
        }

        double mean = windowSum / windowSamples;

        double tolerance = Math.max(
                STABLE_ABSOLUTE,
                Math.abs(previousMean) * STABLE_PERCENT
        );

        boolean stable =
                Double.isFinite(previousMean)
                        && mean >= MIN_CRUISE_SPEED
                        && Math.abs(mean - previousMean)
                        <= tolerance;

        if (stable) {

            if (stableCount == 0) {

                stableSum = previousMean + mean;

            } else {

                stableSum += mean;
            }

            stableCount++;

            state = State.CRUISING;

            message = "Confirming velocity plateau";

        } else {

            stableCount = 0;
            stableSum = 0;

            state = State.ACCELERATING;

            message = "Accelerating";
        }

        previousMean = mean;

        windowSum = 0;
        windowSamples = 0;

        windowStart = now;

        // Velocidade estabilizada identificada.

        if (stableCount >= STABLE_WINDOWS) {

            maxVelocity =
                    stableSum / (stableCount + 1);

            plateauDetected = true;

            startBraking(
                    now,
                    "Cruise speed detected"
            );
        }
    }

    // =========================================
    // BRAKING
    // =========================================

    private void startBraking(
            double now,
            String reason) {

        brakeStartTime = now;

        brakeStartDistance = distance;

        // Velocidade medida no instante
        // de início da frenagem.

        brakeStartVelocity = Math.max(
                0,
                velocity
        );

        stopCandidateTime = Double.NaN;

        state = State.BRAKING;

        message = reason;

        // Desativa a correção angular para não
        // interferir na frenagem passiva.

        pidH.reset();

        headingCorrection = 0;
        effectivePower = 0;

        drive.stop();
    }

    private void updateBraking(double now) {

        if (now - brakeStartTime >= MAX_BRAKE_TIME) {

            abort("Braking timeout");

            return;
        }

        double speed = Math.hypot(
                localizer.getVelocityXVector(),
                localizer.getVelocityYVector()
        );

        if (speed <= STOP_SPEED
                && Math.abs(localizer.getAngularVelocity()) <= 3) {

            if (!Double.isFinite(stopCandidateTime)) {

                stopCandidateTime = now;

                stopCandidateDistance = distance;
            }

            if (now - stopCandidateTime >= SETTLE_TIME) {

                finishTest();
            }

        } else {

            stopCandidateTime = Double.NaN;
        }
    }

    // =========================================
    // CALCULATE RESULTS
    // =========================================

    private void finishTest() {

        drive.stop();

        effectivePower = 0;
        headingCorrection = 0;

        brakingDistance = Math.max(
                0,
                stopCandidateDistance
                        - brakeStartDistance
        );

        brakingTime =
                stopCandidateTime - brakeStartTime;

        // Desaceleração equivalente baseada
        // na distância de frenagem.

        if (brakeStartVelocity >= MIN_CRUISE_SPEED
                && brakingDistance > 0.5) {

            maxDeceleration =
                    (brakeStartVelocity * brakeStartVelocity)
                            / (2 * brakingDistance);
        }

        // Desaceleração média temporal.

        if (brakeStartVelocity >= MIN_CRUISE_SPEED
                && brakingTime > 0) {

            averageDeceleration =
                    brakeStartVelocity / brakingTime;
        }

        // Aceleração efetiva entre 10% e 70%
        // da velocidade estabilizada.

        if (plateauDetected) {

            double v10 = maxVelocity * 0.10;
            double v70 = maxVelocity * 0.70;

            double t10 = getTimeAtVelocity(v10);
            double t70 = getTimeAtVelocity(v70);

            if (Double.isFinite(t10)
                    && Double.isFinite(t70)
                    && t70 > t10) {

                maxAcceleration =
                        (v70 - v10) / (t70 - t10);
            }
        }

        state = State.FINISHED;

        message = plateauDetected
                ? "Characterization complete"
                : "Partial result: plateau not reached";

        pidH.reset();
    }

    // =========================================
    // VELOCITY CROSSING
    // =========================================

    private double getTimeAtVelocity(double target) {

        for (int i = 1; i < sampleCount; i++) {

            double v0 = velocitySamples[i - 1];
            double v1 = velocitySamples[i];

            if (v0 < target && v1 >= target) {

                double t0 = timeSamples[i - 1];
                double t1 = timeSamples[i];

                double ratio =
                        (target - v0) / (v1 - v0);

                return t0 + ratio * (t1 - t0);
            }
        }

        return Double.NaN;
    }

    private void recordSample(
            double time,
            double v) {

        timeSamples[sampleCount] = time;

        velocitySamples[sampleCount] = v;

        sampleCount++;
    }

    // =========================================
    // MOTOR CONTROL & HEADING CORRECTION
    // =========================================

    private void applyTestPower() {

        double currentHeading =
                localizer.getHeading();

        headingError = PathMath.normalizeAngle(
                startHeading - currentHeading
        );

        if (ENABLE_HEADING_CORRECTION) {

            headingCorrection = pidH.calculateAngle(
                    startHeading,
                    currentHeading
            );

        } else {

            headingCorrection = 0;
        }

        if (!Double.isFinite(headingCorrection)) {

            abort("Invalid heading correction");

            return;
        }

        headingCorrection = Math.max(
                -MAX_HEADING_POWER,
                Math.min(
                        MAX_HEADING_POWER,
                        headingCorrection
                )
        );

        // Estimativa da potência translacional
        // após a prioridade angular do MecanumDrive.
        //
        // Válido para testes exclusivamente
        // frontais ou laterais.

        effectivePower = Math.min(
                testPower,
                1 - Math.abs(headingCorrection)
        );

        minimumEffectivePower = Math.min(
                minimumEffectivePower,
                effectivePower
        );

        // Heading zero intencionalmente:
        // os comandos são relativos aos eixos
        // físicos do chassi.

        drive.setPower(
                bodyX * testPower,
                bodyY * testPower,
                headingCorrection,
                0
        );
    }

    // =========================================
    // SAFETY
    // =========================================

    private boolean validLocalizer() {

        return localizer.pinpoint.getDeviceStatus()
                == GoBildaPinpointDriver.DeviceStatus.READY

                && Double.isFinite(
                localizer.getX()
        )

                && Double.isFinite(
                localizer.getY()
        )

                && Double.isFinite(
                localizer.getHeading()
        )

                && Double.isFinite(
                localizer.getVelocityXVector()
        )

                && Double.isFinite(
                localizer.getVelocityYVector()
        )

                && Double.isFinite(
                localizer.getAngularVelocity()
        );
    }

    private boolean isRunning() {

        return state == State.ACCELERATING
                || state == State.CRUISING
                || state == State.BRAKING;
    }

    private void abort(String reason) {

        drive.stop();

        pidH.reset();

        headingCorrection = 0;
        effectivePower = 0;

        state = State.ABORTED;

        message = reason;
    }

    private String getSelectedDirection() {

        return (axisX ? "X" : "Y")
                + (direction > 0 ? "+" : "-");
    }

    // =========================================
    // TELEMETRY
    // =========================================

    private void showTelemetry() {

        telemetry.addLine("DRAGONS PATHING V5");
        telemetry.addLine("MOTION CHARACTERIZATION");

        telemetry.addLine();

        telemetry.addData("STATE", state);
        telemetry.addData("STATUS", message);

        telemetry.addData(
                "SELECTED DIRECTION",
                getSelectedDirection()
        );

        telemetry.addData(
                "SELECTED POWER",
                power
        );

        telemetry.addData(
                "TEST DIRECTION",
                testDirection
        );

        telemetry.addData(
                "TEST POWER",
                testPower
        );

        telemetry.addLine();
        telemetry.addLine("====== HEADING ======");

        telemetry.addData(
                "HEADING CORRECTION ENABLED",
                ENABLE_HEADING_CORRECTION
        );

        telemetry.addData(
                "TARGET HEADING",
                startHeading
        );

        telemetry.addData(
                "CURRENT HEADING",
                localizer.getHeading()
        );

        telemetry.addData(
                "HEADING ERROR",
                headingError
        );

        telemetry.addData(
                "HEADING CORRECTION",
                headingCorrection
        );

        telemetry.addData(
                "ANGULAR VELOCITY",
                localizer.getAngularVelocity()
        );

        telemetry.addData(
                "LATERAL ERROR (cm)",
                lateralError
        );

        telemetry.addData(
                "EFFECTIVE POWER",
                effectivePower
        );

        telemetry.addData(
                "MINIMUM EFFECTIVE POWER",
                minimumEffectivePower
        );

        telemetry.addLine();
        telemetry.addLine("====== MOTION ======");

        telemetry.addData(
                "DISTANCE (cm)",
                distance
        );

        telemetry.addData(
                "VELOCITY (cm/s)",
                velocity
        );

        telemetry.addData(
                "FILTERED VELOCITY (cm/s)",
                filteredVelocity
        );

        telemetry.addData(
                "PEAK VELOCITY (cm/s)",
                peakVelocity
        );

        telemetry.addData(
                "LOOP TIME (ms)",
                dt * 1000
        );

        telemetry.addData(
                "STABLE WINDOWS",
                stableCount
        );

        telemetry.addData(
                "PLATEAU DETECTED",
                plateauDetected
        );

        telemetry.addLine();
        telemetry.addLine("====== RESULTS ======");

        telemetry.addData(
                "STEADY VELOCITY (cm/s)",
                maxVelocity
        );

        telemetry.addData(
                "EFFECTIVE ACCEL (cm/s²)",
                maxAcceleration
        );

        telemetry.addData(
                "EFFECTIVE DECEL (cm/s²)",
                maxDeceleration
        );

        telemetry.addData(
                "AVERAGE DECEL (cm/s²)",
                averageDeceleration
        );

        telemetry.addData(
                "BRAKE START VELOCITY (cm/s)",
                brakeStartVelocity
        );

        telemetry.addData(
                "BRAKING DISTANCE (cm)",
                brakingDistance
        );

        telemetry.addData(
                "BRAKING TIME (s)",
                brakingTime
        );

        telemetry.addData(
                "SAMPLES",
                sampleCount
        );

        boolean validResult =
                state == State.FINISHED
                        && plateauDetected
                        && Double.isFinite(maxVelocity)
                        && Double.isFinite(maxAcceleration)
                        && Double.isFinite(maxDeceleration);

        telemetry.addData(
                "VALID RESULT",
                validResult
        );

        telemetry.addData(
                "FULL POWER REQUEST",
                validResult && testPower >= 0.999
        );

        telemetry.addData(
                "FULL TRANSLATION POWER",
                validResult
                        && minimumEffectivePower >= 0.999
        );

        telemetry.update();
    }

    // =========================================
    // STOP
    // =========================================

    @Override
    public void stop() {

        if (drive != null) {

            drive.stop();
        }

        if (pidH != null) {

            pidH.reset();
        }

        headingCorrection = 0;
        effectivePower = 0;
    }
}