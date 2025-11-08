/* Copyright (c) 2017 FIRST. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that
 * the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this list
 * of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this
 * list of conditions and the following disclaimer in the documentation and/or
 * other materials provided with the distribution.
 *
 * Neither the name of FIRST nor the names of its contributors may be used to endorse or
 * promote products derived from this software without specific prior written permission.
 *
 * NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
 * LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

package org.firstinspires.ftc.teamcode;

import android.util.Size;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.external.hardware.camera.BuiltinCameraDirection;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.hardware.Servo;
import java.util.List;

/*
 * This OpMode illustrates the concept of driving a path based on time.
 * The code is structured as a LinearOpMode
 *
 * The code assumes that you do NOT have encoders on the wheels,
 *   otherwise you would use: RobotAutoDriveByEncoder;
 *
 *   The desired path in this example is:
 *   - Drive forward for 3 seconds
 *   - Spin right for 1.3 seconds
 *   - Drive Backward for 1 Second
 *
 *  The code is written in a simple form with no optimizations.
 *  However, there are several ways that this type of sequence could be streamlined,
 *
 * Use Android Studio to Copy this Class, and Paste it into your team's code folder with a new name.
 * Remove or comment out the @Disabled line to add this OpMode to the Driver Station OpMode list
 */

@Autonomous

public class FarBlueAuto extends LinearOpMode {

 // Declare OpMode members for each of the 4 motors.
    private ElapsedTime runtime = new ElapsedTime();
    private DcMotor frontLeftDrive = null;
    private DcMotor backLeftDrive = null;
    private DcMotor frontRightDrive = null;
    private DcMotor backRightDrive = null;
    private DcMotor intake = null;
    private DcMotorEx shooter = null;
    private DcMotor lift = null;
    private Servo spindexer;
    private Servo blocker;
    
    private ElapsedTime timer = new ElapsedTime();
    
    private boolean passiveIntake = false;
    private static final boolean USE_WEBCAM = true;
    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;
    
    int detectedTag = 0;
    double spinDexerPositionX = 0.24;
    double spinDexerPositionA = 0.29;
    double spinDexerPositionB = 0.33;
    double blockerClosedPosition = 0.405;
    double blockerOpenPosition = 0.37;
    double shooterVelocity = 0;
    
    double SHOOTER_VELOCITY_HIGH_SPEED = 1500;
    double SHOOTER_VELOCITY_LOW_SPEED = 1350;
    boolean shooterHighSpeed = true;
    
    double spindexerPos = 0.51;
    double spindexerIterator = 0.0465;
    
    String pattern = "";
    @Override
    public void runOpMode() {
        initAprilTag();
        // Initialize the hardware variables. Note that the strings used here must correspond
        // to the names assigned during the robot configuration step on the DS or RC devices.
        frontLeftDrive = hardwareMap.get(DcMotor.class, "front_left_drive");
        backLeftDrive = hardwareMap.get(DcMotor.class, "back_left_drive");
        frontRightDrive = hardwareMap.get(DcMotor.class, "front_right_drive");
        backRightDrive = hardwareMap.get(DcMotor.class, "back_right_drive");
        intake = hardwareMap.get(DcMotor.class, "intake");
        shooter = hardwareMap.get(DcMotorEx.class, "shooter");
        lift = hardwareMap.get(DcMotor.class, "lift");
        spindexer = hardwareMap.get(Servo.class, "spindexer");
        blocker = hardwareMap.get(Servo.class, "blocker");

        // ########################################################################################
        // !!!            IMPORTANT Drive Information. Test your motor directions.            !!!!!
        // ########################################################################################
        // Most robots need the motors on one side to be reversed to drive forward.
        // The motor reversals shown here are for a "direct drive" robot (the wheels turn the same direction as the motor shaft)
        // If your robot has additional gear reductions or uses a right-angled drive, it's important to ensure
        // that your motors are turning in the correct direction.  So, start out with the reversals here, BUT
        // when you first test your robot, push the left joystick forward and observe the direction the wheels turn.
        // Reverse the direction (flip FORWARD <-> REVERSE ) of any wheel that runs backward
        // Keep testing until ALL the wheels move the robot forward when you push the left joystick forward.
        frontLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        backLeftDrive.setDirection(DcMotor.Direction.REVERSE);
        frontRightDrive.setDirection(DcMotor.Direction.FORWARD);
        backRightDrive.setDirection(DcMotor.Direction.FORWARD);
        intake.setDirection(DcMotor.Direction.FORWARD);
        shooter.setDirection(DcMotor.Direction.FORWARD);
        lift.setDirection(DcMotor.Direction.FORWARD);
        
        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Wait for the game to start (driver presses START)
        telemetry.addData("Status", "Initialized");
        telemetry.update();

        waitForStart();
        runtime.reset();
        telemetry.addData("Stage", "1");
        telemetry.update();
        while (opModeIsActive() && (runtime.seconds() < 3.0)) {
            if(shooterHighSpeed){
                shooterVelocity = SHOOTER_VELOCITY_HIGH_SPEED;
            }
            else{
                shooterVelocity = SHOOTER_VELOCITY_LOW_SPEED;
            }
            blocker.setPosition(blockerOpenPosition);
            passiveIntake = false;
            if(shooter.getVelocity() > shooterVelocity - 50){
                intake.setPower(1.0);
            }
            spindexer.setPosition(spindexerPos);
            shooter.setVelocity(shooterVelocity);

        }
        runtime.reset();
        spindexerPos = spindexerPos - spindexerIterator;
        telemetry.addData("Stage", "2");
         telemetry.update();
        while (opModeIsActive() && (runtime.seconds() < 3.0)) {
            
            if(shooterHighSpeed){
                shooterVelocity = SHOOTER_VELOCITY_HIGH_SPEED;
            }
            else{
                shooterVelocity = SHOOTER_VELOCITY_LOW_SPEED;
            }
            blocker.setPosition(blockerOpenPosition);
            passiveIntake = false;
            if(shooter.getVelocity() > shooterVelocity - 50){
                intake.setPower(1.0);
            }
            spindexer.setPosition(spindexerPos);
            shooter.setVelocity(shooterVelocity);

        }
        runtime.reset();
        spindexerPos = spindexerPos - spindexerIterator;
        telemetry.addData("Stage", "3");
        telemetry.update();
        while (opModeIsActive() && (runtime.seconds() < 3.0)) {
            
            if(shooterHighSpeed){
                shooterVelocity = SHOOTER_VELOCITY_HIGH_SPEED;
            }
            else{
                shooterVelocity = SHOOTER_VELOCITY_LOW_SPEED;
            }
            blocker.setPosition(blockerOpenPosition);
            passiveIntake = false;
            if(shooter.getVelocity() > shooterVelocity - 50){
                intake.setPower(1.0);
            }
            
            spindexer.setPosition(spindexerPos);
            shooter.setVelocity(shooterVelocity);

        }
        runtime.reset();
        telemetry.addData("Stage", "4");
        telemetry.update();
        shooter.setVelocity(0);
        while (opModeIsActive() && (runtime.seconds() < 1.2)) {
            easySetDrive(0.2, 0.275, -0.275);
        }
        runtime.reset();
        telemetry.addData("Stage", "5");
        telemetry.update();
        shooter.setVelocity(0);
        while (opModeIsActive() && (runtime.seconds() < 1.5)) {
            easySetDrive(0.22, 0.0, 0.0);
        }
        runtime.reset();
        telemetry.addData("Stage", "6");
        telemetry.update();
        while (opModeIsActive() && (runtime.seconds() < 2)) {
            intake.setPower(1.0);
            blocker.setPosition(blockerClosedPosition);
            easySetDrive(0.0, 0.2, 0.0);
        }
        
        runtime.reset();
        telemetry.addData("Stage", "7");
        telemetry.update();
        spindexerPos = spindexerPos + spindexerIterator;
        while (opModeIsActive() && (runtime.seconds() < 1.0)) {
            intake.setPower(1.0);
            blocker.setPosition(blockerClosedPosition);
            easySetDrive(0.0, 0.15, 0.0);
            spindexer.setPosition(spindexerPos);
        }
        
        runtime.reset();
        telemetry.addData("Stage", "8");
        telemetry.update();
        spindexerPos = spindexerPos + spindexerIterator;
        while (opModeIsActive() && (runtime.seconds() < 1.0)) {
            intake.setPower(1.0);
            blocker.setPosition(blockerClosedPosition);
            easySetDrive(0.0, 0.15, 0.0);
            spindexer.setPosition(spindexerPos);
        }
        
        runtime.reset();
        telemetry.addData("Stage", "9");
        telemetry.update();
        spindexerPos = spindexerPos + spindexerIterator;
        while (opModeIsActive() && (runtime.seconds() < 2.0)) {
            intake.setPower(1.0);
            blocker.setPosition(blockerClosedPosition);
            easySetDrive(-0.375, -0.35, 0.0);
            spindexer.setPosition(spindexerPos);
        }
        intake.setPower(0);
        
        runtime.reset();
        telemetry.addData("Stage", "10");
        telemetry.update();
        while (opModeIsActive() && (runtime.seconds() < 1.1)) {
            blocker.setPosition(blockerOpenPosition);
            easySetDrive(0.0, 0.0, 0.35);
        }
        easySetDrive(0.0, 0.0, 0.0);
        telemetry.addData("Stage", "11");
        telemetry.update();
        while (opModeIsActive() && (runtime.seconds() < 2.0)) {
            aimAprilTag();
        }
        telemetry.addData("Stage", "12");
        telemetry.update();
        while (opModeIsActive() && (runtime.seconds() < 3.0)) {
            if(shooterHighSpeed){
                shooterVelocity = SHOOTER_VELOCITY_HIGH_SPEED;
            }
            else{
                shooterVelocity = SHOOTER_VELOCITY_LOW_SPEED;
            }
            blocker.setPosition(blockerOpenPosition);
            passiveIntake = false;
            if(shooter.getVelocity() > shooterVelocity - 50){
                intake.setPower(1.0);
            }
            spindexer.setPosition(spindexerPos);
            shooter.setVelocity(shooterVelocity);

        }
        runtime.reset();
        spindexerPos = spindexerPos + spindexerIterator;
        telemetry.addData("Stage", "13");
         telemetry.update();
        while (opModeIsActive() && (runtime.seconds() < 3.0)) {
            
            if(shooterHighSpeed){
                shooterVelocity = SHOOTER_VELOCITY_HIGH_SPEED;
            }
            else{
                shooterVelocity = SHOOTER_VELOCITY_LOW_SPEED;
            }
            blocker.setPosition(blockerOpenPosition);
            passiveIntake = false;
            if(shooter.getVelocity() > shooterVelocity - 50){
                intake.setPower(1.0);
            }
            spindexer.setPosition(spindexerPos);
            shooter.setVelocity(shooterVelocity);

        }
        runtime.reset();
        spindexerPos = spindexerPos + spindexerIterator;
        telemetry.addData("Stage", "14");
        telemetry.update();
        while (opModeIsActive() && (runtime.seconds() < 3.0)) {
            
            if(shooterHighSpeed){
                shooterVelocity = SHOOTER_VELOCITY_HIGH_SPEED;
            }
            else{
                shooterVelocity = SHOOTER_VELOCITY_LOW_SPEED;
            }
            blocker.setPosition(blockerOpenPosition);
            passiveIntake = false;
            if(shooter.getVelocity() > shooterVelocity - 50){
                intake.setPower(1.0);
            }
            
            spindexer.setPosition(spindexerPos);
            shooter.setVelocity(shooterVelocity);

        }
        runtime.reset();
        spindexerPos = spindexerPos - spindexerIterator;
        telemetry.addData("Stage", "14");
        telemetry.update();
        while (opModeIsActive() && (runtime.seconds() < 0.5)) {
            easySetDrive(0.0, 0.5, 0.0);
            
        }

        // Step 4:  Stop
        frontLeftDrive.setPower(0);
        backLeftDrive.setPower(0);
        frontRightDrive.setPower(0);
        backRightDrive.setPower(0);

        telemetry.addData("Path", "Complete");
        telemetry.update();
        sleep(1000);
    }
    private void initAprilTag() {
        aprilTag = new AprilTagProcessor.Builder()
            
        .build();
            
            
        VisionPortal.Builder builder = new VisionPortal.Builder().setCameraResolution(new Size(1280, 800)).setStreamFormat(VisionPortal.StreamFormat.MJPEG);

        if (USE_WEBCAM) {
            builder.setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"));
        } else {
            builder.setCamera(BuiltinCameraDirection.BACK);
        }
        
        
        builder.addProcessor(aprilTag);
        
        visionPortal = builder.build();

    }
    
    private void easySetDrive(double x, double y, double r){
        double max;
        y = y * -1;
            // Combine the joystick requests for each axis-motion to determine each wheel's power.
            // Set up a variable for each drive wheel to save the power level for telemetry.
            double frontLeftPower  = y + x + r;
            double frontRightPower = y - x - r;
            double backLeftPower   = y - x + r;
            double backRightPower  = y + x - r;

            // Normalize the values so no wheel power exceeds 100%
            // This ensures that the robot maintains the desired motion.
            max = Math.max(Math.abs(frontLeftPower), Math.abs(frontRightPower));
            max = Math.max(max, Math.abs(backLeftPower));
            max = Math.max(max, Math.abs(backRightPower));

            if (max > 1.0) {
                frontLeftPower  /= max;
                frontRightPower /= max;
                backLeftPower   /= max;
                backRightPower  /= max;
            }
            
            frontLeftDrive.setPower(frontLeftPower);
            frontRightDrive.setPower(frontRightPower);
            backLeftDrive.setPower(backLeftPower);
            backRightDrive.setPower(backRightPower);
    }
    
    private void aimAprilTag(){
        double yaw = 0;
        for(AprilTagDetection detection: aprilTag.getDetections()){
            if(detection.id == 20){
                if(detection.center.x > 950){
                    yaw = 0.5;
                }
                else if(detection.center.x > 800){
                    yaw = 0.15;
                }
                else if(detection.center.x < 450){
                    yaw = -0.3;
                }
                else if(detection.center.x < 700){
                    yaw = -0.3;
                }

            }
            easySetDrive(0.0, 0.0, yaw);
        }
    }
}
    
    
