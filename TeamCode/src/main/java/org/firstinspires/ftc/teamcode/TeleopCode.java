package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
//import com.qualcomm.robotcore.hardware.DcMotorControllerEx;
import com.qualcomm.robotcore.hardware.DcMotorEx;
//import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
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

    // TOGGLE VARS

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

    // Increase Outtake Strength
    boolean increasing = false;
    boolean lastIncreasingPress = false;
    // Decrease Outtake Strength
    boolean decreasing = false;
    boolean lastDecreasingPress = false;

    // Field-centric front/side toggle
    boolean fieldSideFlipped = false;
    boolean lastFieldSideToggle = false;

    // Telemetry Vars
    String launcher = "";
    String stage = "Off";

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
                RevHubOrientationOnRobot.LogoFacingDirection.BACKWARD,
                RevHubOrientationOnRobot.UsbFacingDirection.UP));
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

        //outtake.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(300, 0, 0, 10));


        telemetry.addData("Status", "Initialized");
    }
    @Override
    public void init_loop() {
    }
    @Override
    public void start() {
        imu.resetYaw();
    }
    @Override
    public void loop() {
        // Setting up Drivetrain
        mecanumDrive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);

        // Automatic Intake Movement ---
        boolean intakeToggleState = gamepad1.right_bumper;

        if (intakeToggleState && !lastIntakeToggleState) {
            intakeOn = !intakeOn;
            if (intakeOn) {
                intake.setPower(1);
                transitionOne.setPower(-1);
            } else {
                transitionOne.setPower(0);
                intake.setPower(0);
            }
        }
        lastIntakeToggleState = intakeToggleState;
        // End Automatic Intake Movement ----

        // Automatic Reverse Intake Movement
        /*
        boolean reverseIntakeToggleState = gamepad1.circle;

        if (reverseIntakeToggleState && !lastReverseIntakeToggleState) {
            reverseIntakeOn = !reverseIntakeOn;
            if (reverseIntakeOn) {
                //intake.setPower(-1);
                //transitionOne.setPower(1);
                transitionTwo.setPower(1);
            } else {
                //intake.setPower(0);
                //transitionOne.setPower(0);
                transitionTwo.setPower(0);
            }
        }*/

        //if (gamepad1.circle) {
        //    transitionTwo.setPower(1);
        //}

        //lastReverseIntakeToggleState = reverseIntakeToggleState;
        // End Automatic Reverse Intake Movement

        // Change Outtake Strength ---
        boolean strengthChangeToggleState = gamepad1.triangle;
        if (strengthChangeToggleState && !lastStrengthChangeToggleState) {
            strengthChangeOn =! strengthChangeOn;
            if (strengthChangeOn) {
                OUTTAKE_STRENGTH = OUTTAKE_FAR;
            } else {
                OUTTAKE_STRENGTH = OUTTAKE_NEAR;
            }
        }
        lastStrengthChangeToggleState = strengthChangeToggleState;
        // End Outtake Strength Change ---


        // Change values of outtake ---

        boolean increasingPressState = gamepad1.dpad_up;
        boolean decreasingPressState = gamepad1.dpad_down;
        if (increasingPressState && !lastIncreasingPress) {
            //outtakeOn = !outtakeOn;
            if (OUTTAKE_STRENGTH < 1) {
                OUTTAKE_STRENGTH += 0.1;
                //outtake.setPower(-OUTTAKE_STRENGTH);
                launcher = "Increasing Speed";
            }
        } else if (decreasingPressState && !lastDecreasingPress) {
            if (OUTTAKE_STRENGTH > 0.6) {
                OUTTAKE_STRENGTH -= 0.1;
                //outtake.setPower(-OUTTAKE_STRENGTH);
                launcher = "Decreasing Speed";
            }
        }
        lastDecreasingPress = decreasingPressState;
        lastIncreasingPress = increasingPressState;
        // End change values of outtake ---


        // Automatic Outtake Movement ----
        boolean outtakeToggleState = gamepad1.a; //a is cross
        if (outtakeToggleState && !lastOuttakeToggleState) {
            outtakeOn = !outtakeOn;
            if (outtakeOn) {
                outtake.setPower(0);
                launcher = "NOT shooting";
            } else {
                outtake.setPower(-OUTTAKE_STRENGTH);
                launcher = "Shooting";
            }
        }
        lastOuttakeToggleState = outtakeToggleState;
        // End Automatic Outtake Movement ----


        // Staging Movement ----
        boolean stagingToggleState = gamepad1.left_bumper;
        if (stagingToggleState && !lastStagingToggleState) {
            stagingOn = !stagingOn;
            if (stagingOn) {
                stage = "Staging";
                transitionTwo.setPower(-1);
            } else {
                transitionTwo.setPower(0);
                stage = "Off";
            }
        }
        lastStagingToggleState = stagingToggleState;
        // End Staging Movement ----


        // Decide final power for transitionTwo based on staging + reverse hold
        boolean reverseIntakeHeld = gamepad1.circle;
        double transitionTwoPower = 0.0;                               // <<< CHANGED
        double outtakePower = 0.0;
        if (reverseIntakeHeld) {
            transitionTwoPower = 1;    // override to reverse when square held
            outtakePower = 0.7;
            launcher = "REVERSING";
            stage = "REVERSING";
        } else {
            if (stagingOn) {
                transitionTwoPower = -1;   // normal direction (left bumper toggle)
            }
            if (outtakeOn) {
                outtakePower = -OUTTAKE_STRENGTH;
                launcher = "Shooting";
            } else {
                outtakePower = 0.0;
                launcher = "Not Shooting";
            }
        }
        transitionTwo.setPower(transitionTwoPower);
        outtake.setPower(outtakePower);
        // --- End combined transitionTwo control ---

        // Swap Field Centric
        boolean fieldSideToggle = gamepad1.square;
        if (fieldSideToggle && !lastFieldSideToggle) {
            fieldSideFlipped = !fieldSideFlipped;
        }
        lastFieldSideToggle = fieldSideToggle;
        String fieldSide;
        if (fieldSideFlipped) {
            fieldSide = "RED";
        } else {
            fieldSide = "BLUE";
        }


        // Telemetry Statements
        telemetry.addData("Field Side", fieldSide);
        telemetry.addData("Shooting Status", launcher);
        telemetry.addData("Outtake Strength", OUTTAKE_STRENGTH);
        telemetry.addData("Staging", stage);


    }
    @Override
    public void stop() {
    }

    /*void mecanumDrive(double y, double x, double rx){ // this drive has field centric code from GMZERO
        double botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

        // If we flipped the field side, treat the robot as if it's rotated 180°
        if (fieldSideFlipped) {
            botHeading += Math.PI;
        }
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
    }*/
    void mecanumDrive(double forward, double strafe, double rotate){

        /* the denominator is the largest motor power (absolute value) or 1
         * This ensures all the powers maintain the same ratio,
         * but only if at least one is out of the range [-1, 1]
         */
        double denominator = Math.max(Math.abs(forward) + Math.abs(strafe) + Math.abs(rotate), 1);

        leftFrontPower = (forward + strafe + rotate) / denominator;
        rightFrontPower = (forward - strafe - rotate) / denominator;
        leftBackPower = (forward - strafe + rotate) / denominator;
        rightBackPower = (forward + strafe - rotate) / denominator;

        leftFrontDrive.setPower(leftFrontPower);
        rightFrontDrive.setPower(rightFrontPower);
        leftBackDrive.setPower(leftBackPower);
        rightBackDrive.setPower(rightBackPower);

    }
}

