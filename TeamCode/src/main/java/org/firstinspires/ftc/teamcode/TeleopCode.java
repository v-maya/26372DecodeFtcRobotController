package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
//import com.qualcomm.robotcore.hardware.DcMotorControllerEx;
import com.qualcomm.robotcore.hardware.DcMotorEx;
//import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
//import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/*
 * This file includes a teleop (driver-controlled) file for the goBILDA® StarterBot for the
 * 2025-2026 FIRST® Tech Challenge season DECODE™. It leverages a differential/Skid-Steer
 * system for robot mobility, one high-speed motor driving two "launcher wheels", and two servos
 * which feed that launcher.
 *
 * Likely the most niche concept we'll use in this example is closed-loop motor velocity control.
 * This control method reads the current speed as reported by the motor's encoder and applies a varying
 * amount of power to reach, and then hold a target velocity. The FTC SDK calls this control method
 * "RUN_USING_ENCODER". This contrasts to the default "RUN_WITHOUT_ENCODER" where you control the power
 * applied to the motor directly.
 * Since the dynamics of a launcher wheel system varies greatly from those of most other FTC mechanisms,
 * we will also need to adjust the "PIDF" coefficients with some that are a better fit for our application.
 */
@TeleOp(name = "Teleop Code for Meet 3")
public class TeleopCode extends OpMode {
    // Values for setting the flywheel to consistent values:
    final double LAUNCHER_TARGET_VELOCITY = 1125;
    final double LAUNCHER_MIN_VELOCITY = 1075;

    //Outtake Strength Values
    private static final double OUTTAKE_NEAR = 0.7;
    private static final double OUTTAKE_FAR = 0.9;
    private static double OUTTAKE_STRENGTH = 0.7;

    private DcMotor leftFrontDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightBackDrive = null;
    private DcMotor intake = null;
    private DcMotorEx outtake = null;
    private DcMotor transitionOne = null;
    private DcMotor transitionTwo = null;

    // Setup a variable for each drive wheel to save power level for telemetry
    double leftFrontPower;
    double rightFrontPower;
    double leftBackPower;
    double rightBackPower;

    // Intake Variables
    boolean intakeOn = false;
    boolean lastIntakeToggleState = false;

    // Reverse Intake Variables
    boolean reverseIntakeOn = false;
    boolean lastReverseIntakeToggleState = false;

    // Outtake Variables
    boolean outtakeOn = false;
    boolean lastOuttakeToggleState = false;

    // Strength Variables
    boolean strengthChangeOn = false;
    boolean lastStrengthChangeToggleState = false;

    // Staging Variables
    boolean stagingOn = false;
    boolean lastStagingToggleState = false;

    // Initialize imu
    private IMU imu;

    @Override
    public void init() {
        leftFrontDrive = hardwareMap.get(DcMotor.class, "left_front_drive");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "right_front_drive");
        leftBackDrive = hardwareMap.get(DcMotor.class, "left_back_drive");
        rightBackDrive = hardwareMap.get(DcMotor.class, "right_back_drive");
        intake = hardwareMap.get(DcMotor.class, "intake");
        outtake = hardwareMap.get(DcMotorEx.class, "outtake");
        transitionOne = hardwareMap.get(DcMotor.class, "transitionOne");
        transitionTwo = hardwareMap.get(DcMotor.class, "transitionTwo");

        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        // Retrieve the IMU from the hardware map
        imu = hardwareMap.get(IMU.class, "imu");
        // Adjust the orientation parameters to match your robot
        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.UP,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD));
        // Without this, the REV Hub's orientation is assumed to be logo up / USB forward
        imu.initialize(parameters);

        intake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        outtake.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        transitionOne.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        transitionTwo.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        outtake.setZeroPowerBehavior(BRAKE);
        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);

        outtake.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(300, 0, 0, 10));


        telemetry.addData("Status", "Initialized");
    }
    @Override
    public void init_loop() {
    }
    @Override
    public void start() {
    }
    @Override
    public void loop() {
        mecanumDrive(gamepad1.left_stick_y, -gamepad1.left_stick_x, gamepad1.right_stick_x);
        // Automatic Intake Movement
        boolean intakeToggleState = gamepad1.right_bumper;

        if (intakeToggleState && !lastIntakeToggleState) {
            intakeOn = !intakeOn;
            if (intakeOn) {
                intake.setPower(0.1666);
                transitionOne.setPower(-0.1666);
            } else {
                transitionOne.setPower(0);
                intake.setPower(0);
            }
        }

        lastIntakeToggleState = intakeToggleState;
        // End Automatic Intake Movement

        // Automatic Reverse Intake Movement
        boolean reverseIntakeToggleState = gamepad1.circle;

        if (reverseIntakeToggleState && !lastReverseIntakeToggleState) {
            reverseIntakeOn = !reverseIntakeOn;
            if (reverseIntakeOn) {
                intake.setPower(-0.1666);
                transitionOne.setPower(0.1666);
            } else {
                intake.setPower(0);
                transitionOne.setPower(0);
            }
        }

        lastIntakeToggleState = intakeToggleState;
        // End Automatic Reverse Intake Movement

        // Change Outtake Strength
        boolean strengthChangeToggleState = gamepad1.triangle;

        if (strengthChangeToggleState && !lastStrengthChangeToggleState) {
            strengthChangeOn =! strengthChangeOn;
            if (strengthChangeOn) {
                OUTTAKE_STRENGTH = OUTTAKE_FAR;
            } else {
                OUTTAKE_STRENGTH = OUTTAKE_NEAR;
            }
        }
        telemetry.addData("Outtake Strength", OUTTAKE_STRENGTH);
        lastStrengthChangeToggleState = strengthChangeToggleState;
        // End Outtake Strength Change

        // Change values of outtake
        if (gamepad1.dpad_up) {
            if (OUTTAKE_STRENGTH <= 1) {
                OUTTAKE_STRENGTH += 0.1;
                outtake.setPower(OUTTAKE_STRENGTH);
            }
        } else if (gamepad1.dpad_down) {
            if (OUTTAKE_STRENGTH >= 0.5) {
                OUTTAKE_STRENGTH -= 0.1;
                outtake.setPower(OUTTAKE_STRENGTH);
            }
        }
        // End change values of outtake

        // Automatic Outtake Movement
        boolean outtakeToggleState = gamepad1.a; //a is cross

        if (outtakeToggleState && !lastOuttakeToggleState) {
            outtakeOn = !outtakeOn;
            if (outtakeOn) {
                outtake.setPower(-OUTTAKE_STRENGTH);
            } else {
                outtake.setPower(0);
            }
        }

        lastOuttakeToggleState = outtakeToggleState;
        // End Automatic Outtake Movement

        // Staging Movement
        boolean stagingToggleState = gamepad1.left_bumper;

        if (stagingToggleState && !lastStagingToggleState) {
            stagingOn = !stagingOn;
            if (stagingOn) {
                transitionTwo.setPower(-1);
            } else {
                transitionTwo.setPower(0);
            }
        }

        lastStagingToggleState = stagingToggleState;
        // End Staging Movement

    }
    @Override
    public void stop() {
    }

    void mecanumDrive(double y, double x, double rx){ // this drive has field centric code from GMZERO
        double botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

        // Rotate the movement direction counter to the bot's rotation
        double rotX = x * Math.cos(-botHeading) - y * Math.sin(-botHeading);
        double rotY = x * Math.sin(-botHeading) + y * Math.cos(-botHeading);

        rotX = rotX * 1.1;  // Counteract imperfect strafing

        // Denominator is the largest motor power (absolute value) or 1
        // This ensures all the powers maintain the same ratio,
        // but only if at least one is out of the range [-1, 1]
        double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rx), 1);
        double frontLeftPower = (rotY + rotX + rx) / denominator;
        double backLeftPower = (rotY - rotX + rx) / denominator;
        double frontRightPower = (rotY - rotX - rx) / denominator;
        double backRightPower = (rotY + rotX - rx) / denominator;

        leftFrontDrive.setPower(frontLeftPower);
        leftBackDrive.setPower(backLeftPower);
        rightFrontDrive.setPower(frontRightPower);
        rightBackDrive.setPower(backRightPower);
    }
}

