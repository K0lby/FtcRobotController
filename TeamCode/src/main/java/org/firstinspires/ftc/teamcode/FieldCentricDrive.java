package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

@TeleOp(name = "Field Centric", group = "Teamcode")
public class FieldCentricDrive extends LinearOpMode {

// ================= HARDWARE =================

    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;

    private DcMotor intake;
    private DcMotorEx launch;
    private DcMotorEx blocker;
    private Servo gate;
    private Servo flower;
    private GoBildaPinpointDriver pinpoint;
    private IMU chIMU;

// ================= TUNING =================

    private static final double LAUNCH_P = 7.3;
    private static final double LAUNCH_I = 0.14;
    private static final double LAUNCH_D = 0.0;
    private static final double LAUNCH_F = 12.0;

    private static final double LAUNCH_VELOCITY = 1500;

    private static final double GATE_OPEN_POS = 0.5;
    private static final double GATE_REST_POS = 0.0;
    private static final double FLOWER_UP_POS = 0.5;
    private static final double FLOWER_DOWN_POS = 0.4;

    private static final int BLOCKER_UP_TICKS = 4000;

// ================= ODOMETRY =================

    private static final double PERP_OFFSET = 1.0;

    private static final boolean REVERSE_PARALLEL = false;
    private static final boolean REVERSE_PERP = false;

    private double lastXPosition = 0.0;
    private double lastYPosition = 0.0;

    private double fieldX = 0.0;
    private double fieldY = 0.0;

    private double previousHeading = 0.0;

// ================= ROBOT STATES =================

    private boolean intakeOn = false;
    private boolean launcherOn = false;

// ================= BUTTON TRACKING =================

    private boolean prevA = false;
    private boolean prevY = false;

// ================= MAIN =================

    @Override
    public void runOpMode() {

        initializeHardware();

        telemetry.addLine("Initialized");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) {
            return;
        }

        while (opModeIsActive()) {

            updateOdometry();

            driveFieldCentric();

            updateIntake();

            updateLauncher();

            updateBlocker();

            updateGate();

            updateButtonStates();

            updateTelemetry();
        }
    }

// ================= INITIALIZATION =================

    private void initializeHardware() {

        frontLeft = hardwareMap.get(DcMotor.class, "frontLeft");
        frontRight = hardwareMap.get(DcMotor.class, "frontRight");
        backLeft = hardwareMap.get(DcMotor.class, "backLeft");
        backRight = hardwareMap.get(DcMotor.class, "backRight");

        intake = hardwareMap.get(DcMotor.class, "intake");

        launch = hardwareMap.get(DcMotorEx.class, "launch");
        blocker = hardwareMap.get(DcMotorEx.class, "blocker");

        gate = hardwareMap.get(Servo.class, "gate");

        pinpoint = hardwareMap.get(
                GoBildaPinpointDriver.class, "imu");

        chIMU = hardwareMap.get(IMU.class, "chIMU");
        flower = hardwareMap.get(Servo.class, "flower");

// Motor directions

        launch.setDirection(DcMotorSimple.Direction.REVERSE);
        blocker.setDirection(DcMotorSimple.Direction.REVERSE);
        intake.setDirection(DcMotorSimple.Direction.REVERSE);

        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);

// Drive motor modes

        frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

// Launcher mode

        launch.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

// Blocker setup

        blocker.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        blocker.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

// Hub IMU orientation

        IMU.Parameters parameters = new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.LEFT,
                        RevHubOrientationOnRobot.UsbFacingDirection.UP
                )
        );

        chIMU.initialize(parameters);

// Launcher PIDF

        launch.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(
                        LAUNCH_P,
                        LAUNCH_I,
                        LAUNCH_D,
                        LAUNCH_F
                )
        );

// Zero power behavior

        frontLeft.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        frontRight.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        backLeft.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        backRight.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

        launch.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT);

        blocker.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.BRAKE);

// Pinpoint setup

        pinpoint.setEncoderResolution(
                GoBildaPinpointDriver.GoBildaOdometryPods
                        .goBILDA_4_BAR_POD
        );

        gate.setPosition(GATE_REST_POS);
    }

// ================= FIELD CENTRIC DRIVE =================

    private void driveFieldCentric() {

        double heading = chIMU
                .getRobotYawPitchRollAngles()
                .getYaw(AngleUnit.RADIANS);

        double y = gamepad1.left_stick_y;
        double x = -gamepad1.left_stick_x;
        double rx = -gamepad1.right_stick_x;

        double cos = Math.cos(-heading);
        double sin = Math.sin(-heading);

        double fieldDriveX = x * cos - y * sin;
        double fieldDriveY = x * sin + y * cos;

        double fl = fieldDriveY + fieldDriveX + rx;
        double fr = fieldDriveY - fieldDriveX - rx;
        double bl = fieldDriveY - fieldDriveX + rx;
        double br = fieldDriveY + fieldDriveX - rx;

        double denominator = Math.max(
                1.0,
                Math.max(
                        Math.max(Math.abs(fl), Math.abs(fr)),
                        Math.max(Math.abs(bl), Math.abs(br))
                )
        );

        frontLeft.setPower(fl / denominator);
        frontRight.setPower(fr / denominator);
        backLeft.setPower(bl / denominator);
        backRight.setPower(br / denominator);
    }

// ================= ODOMETRY =================

    private void updateOdometry() {

// Pinpoint returns these positions in inches

        double xPosition = pinpoint.getPosX(DistanceUnit.INCH);
        double yPosition = pinpoint.getPosY(DistanceUnit.INCH);

        double heading = pinpoint.getHeading(AngleUnit.RADIANS);

        double parallelSign = REVERSE_PARALLEL ? -1.0 : 1.0;
        double perpSign = REVERSE_PERP ? -1.0 : 1.0;

// Position changes are already in inches

        double forwardInches =
                (xPosition - lastXPosition) * parallelSign;

        double lateralInches =
                (yPosition - lastYPosition) * perpSign;

        double headingDelta = heading - previousHeading;

        while (headingDelta > Math.PI) {
            headingDelta -= 2.0 * Math.PI;
        }

        while (headingDelta < -Math.PI) {
            headingDelta += 2.0 * Math.PI;
        }

        lateralInches -= PERP_OFFSET * headingDelta;

        double midHeading =
                previousHeading + headingDelta / 2.0;

        fieldX +=
                lateralInches * Math.cos(midHeading)
                        - forwardInches * Math.sin(midHeading);

        fieldY +=
                lateralInches * Math.sin(midHeading)
                        + forwardInches * Math.cos(midHeading);

        lastXPosition = xPosition;
        lastYPosition = yPosition;
        previousHeading = heading;
    }

// ================= INTAKE =================

    private void updateIntake() {

        if (gamepad1.y && !prevY) {

            intakeOn = !intakeOn;

            intake.setPower(intakeOn ? 0.75 : 0.0);
        }
    }

// ================= LAUNCHER =================

    private void updateLauncher() {

        if (gamepad1.a && !prevA) {
            launcherOn = !launcherOn;
        }

        if (launcherOn) {
            launch.setVelocity(LAUNCH_VELOCITY);
        } else {
            launch.setVelocity(0);
        }
    }

// ================= BLOCKER =================

    private void updateBlocker() {

        if (gamepad1.dpad_up) {

            blocker.setTargetPosition(BLOCKER_UP_TICKS);

            blocker.setMode(
                    DcMotor.RunMode.RUN_TO_POSITION);

            blocker.setPower(1.0);
        }

        if (gamepad1.dpad_down) {

            blocker.setTargetPosition(0);

            blocker.setMode(
                    DcMotor.RunMode.RUN_TO_POSITION);

            blocker.setPower(1.0);
        }
    }

// ================= GATE =================

    private void updateGate() {

        if (gamepad1.right_trigger > 0.5) {
            gate.setPosition(GATE_OPEN_POS);
        } else {
            gate.setPosition(GATE_REST_POS);
        }
    }

// ================= FLOWER =================

    private void updateFlower() {

        if (gamepad1.left_trigger > 0.5) {
            gate.setPosition(FLOWER_DOWN_POS);
        } else {
            gate.setPosition(FLOWER_UP_POS);
        }
    }

// ================= BUTTON TRACKING =================

    private void updateButtonStates() {

        prevA = gamepad1.a;
        prevY = gamepad1.y;
    }

// ================= TELEMETRY =================

    private void updateTelemetry() {

        telemetry.addData("Loop Time", getRuntime());

        telemetry.addLine();

        telemetry.addData("Launcher On", launcherOn);
        telemetry.addData("A Button", gamepad1.a);

        telemetry.addLine();

        telemetry.addLine("===== LAUNCHER =====");

        telemetry.addData(
                "Target Velocity",
                LAUNCH_VELOCITY
        );

        telemetry.addData(
                "Actual Velocity",
                launch.getVelocity()
        );

        telemetry.addLine();

        telemetry.addLine("===== POSITION =====");

        telemetry.addData("Field X", fieldX);
        telemetry.addData("Field Y", fieldY);

        telemetry.addLine();

        telemetry.addLine("===== PIDF =====");

        telemetry.addData("P", LAUNCH_P);
        telemetry.addData("I", LAUNCH_I);
        telemetry.addData("D", LAUNCH_D);
        telemetry.addData("F", LAUNCH_F);

        telemetry.addData("Gate Position", gate.getPosition());

        telemetry.addData("Launch Power", launch.getPower());

        telemetry.update();
    }
}