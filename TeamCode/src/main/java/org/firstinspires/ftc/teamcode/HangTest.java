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
    private Servo l = null;
    private Servo l2 = null;
    private Servo oa = null;


    private boolean a = false;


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
        l = hardwareMap.get(Servo.class, "l");
        l2 = hardwareMap.get(Servo.class, "l2");
        oa = hardwareMap.get(Servo.class, "oa");


        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);



        waitForStart();
        while (opModeIsActive()) {

            intake.setPower(gamepad2.left_stick_y);

            if(gamepad2.a){
                a = true;
            }
             if(gamepad2.b){
                 a = false;
             }


            if(a == true){
                outtake.setPower(1);
            }else{
                outtake.setPower(0);
            }
            l.setPosition(150*Math.abs(gamepad2.left_stick_y));
            l2.setPosition(gamepad2.right_trigger*70);

            if(gamepad2.dpad_up){
                oa.setPosition(40);
            }
            if(gamepad2.dpad_down){
                oa.setPosition(0);
            }

            drive  = gamepad1.left_stick_y;
            strafe = -gamepad1.left_stick_x;
            turn   = -gamepad1.right_stick_x/2;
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
