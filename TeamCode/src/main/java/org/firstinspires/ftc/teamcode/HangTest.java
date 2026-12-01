package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.Servo;


@TeleOp(name="30hrtest", group="Linear OpMode")

public class HangTest extends LinearOpMode {
    private DcMotor leftFrontDrive   = null;  //  Used to control the left front drive wheel
    private DcMotor rightFrontDrive  = null;  //  Used to control the right front drive wheel
    private DcMotor leftBackDrive    = null;  //  Used to control the left back drive wheel
    private DcMotor rightBackDrive   = null;
    private DcMotor intake = null;
    private DcMotor outtake = null;
    private DcMotor t = null;

    private Servo oa = null;
    private Servo oa2 = null;
    private Servo l1 = null;
    private Servo l2 = null;



    private boolean a = false;
    private boolean b = false;



    @Override
    public void runOpMode() {
        double drive = 0;
        double strafe = 0;
        double turn = 0;
        leftFrontDrive  = hardwareMap.get(DcMotor.class, "lf");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "rf");
        leftBackDrive  = hardwareMap.get(DcMotor.class, "lb");
        rightBackDrive = hardwareMap.get(DcMotor.class, "rb");
        intake  = hardwareMap.get(DcMotor.class, "in");
        outtake = hardwareMap.get(DcMotor.class, "out");
        oa = hardwareMap.get(Servo.class, "oa");
        oa2 = hardwareMap.get(Servo.class, "oa2");
        t = hardwareMap.get(DcMotor.class, "t");
        l1 = hardwareMap.get(Servo.class, "l2");
        l2 = hardwareMap.get(Servo.class, "l2");




        leftFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.FORWARD);
        rightFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.REVERSE);
        leftFrontDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFrontDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        leftBackDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        rightFrontDrive.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        t.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);


        waitForStart();
        while (opModeIsActive()) {

            intake.setPower(gamepad2.left_stick_y);
            if(gamepad2.dpad_up){
              l1.setPosition(0.2);
              l2.setPosition(0.2);
            }
            if(gamepad2.dpad_down){
                l1.setPosition(0);
                l2.setPosition(0);
            }
            if(gamepad2.a){
                a = true;
            }
             if(gamepad2.b){
                 a = false;
             }
            if(gamepad2.x){
                b = true;
            }
            if(gamepad2.y){
                b = false;
            }


            if(b == true){
                oa.setPosition(0.05);
                oa2.setPosition(0);
            }else{
                oa.setPosition(0);
                oa2.setPosition(0.05);
            }

            if(a == true){
                outtake.setPower(0.75);
            }else{
                outtake.setPower(0);
            }
            t.setPower(gamepad2.left_trigger);


            drive  = -gamepad1.left_stick_x;
            strafe = -gamepad1.left_stick_y;
            turn   = gamepad1.right_stick_x/2;
            telemetry.addData("Manual","Drive %5.2f, Strafe %5.2f, Turn %5.2f ", drive, strafe, turn);
            moveRobot(drive, strafe, turn);
        }

    }
    public void moveRobot(double x, double y, double yaw) {
        // Calculate wheel powers.
        double leftFrontPower    =  x -y -yaw;
        double rightFrontPower   =  x +y +yaw;
        double leftBackPower     =  x +y -yaw;
        double rightBackPower    =  x -y +yaw;

        // Normalize wheel powers to be less than 1.0
        double max = Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower));
        max = Math.max(max, Math.abs(leftBackPower));
        max = Math.max(max, Math.abs(rightBackPower));

        if (max > 1.0) {
            leftFrontPower /= max;
            rightFrontPower /= max;
            leftBackPower /= max;
            rightBackPower /= max;
        }
        // Send powers to the wheels.
        leftFrontDrive.setPower(leftFrontPower);
        rightFrontDrive.setPower(rightFrontPower);
        leftBackDrive.setPower(leftBackPower);
        rightBackDrive.setPower(rightBackPower);}

}