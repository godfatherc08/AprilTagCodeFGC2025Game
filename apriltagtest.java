/* Copyright (c) 2023 FIRST. All rights reserved.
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

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import java.util.ArrayList;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.robotcore.external.navigation.AngularVelocity;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import java.util.List;
import com.qualcomm.robotcore.util.Range;

import global.first.EcoEquilibriumGameDatabase;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

/**
 * This OpMode illustrates the basics of AprilTag recognition and pose estimation,
 * using the Eco Equilibrium tag library from EcoEquilibriumAprilTagLibrary.jar.
 */
@TeleOp(name = "April Tag Test")
//@Disabled
public class AprilTagTest extends LinearOpMode {
    
    static final double     COUNTS_PER_MOTOR_REV    = 28.0; //FIND THE VALUES FOR CORE HEX MOTOR
    static final double     DRIVE_GEAR_REDUCTION    = 20;   
    static final double     WHEEL_CIRCUMFERENCE_MM  = 90.0 * Math.PI;
    static final double     COUNTS_PER_WHEEL_REV    = COUNTS_PER_MOTOR_REV * DRIVE_GEAR_REDUCTION; 
    static final double     COUNTS_PER_CM = COUNTS_PER_WHEEL_REV / (WHEEL_CIRCUMFERENCE_MM); //should be counts per mm, but i don't want to change every variable distance
    int leftTarget;
    int rightTarget;
    double drive;
    double turn;
    boolean tagFound;
    final double DESIRED_DISTANCE = 12.0; 
    int cameraYaw;
    int targetYaw;
     final double SPEED_GAIN =   0.02 ;   //  Speed Control "Gain". e.g. Ramp up to 50% power at a 25 inch error.   (0.50 / 25.0)
    final double TURN_GAIN  =   0.01 ;   //  Turn Control "Gain".  e.g. Ramp up to 25% power at a 25 degree error. (0.25 / 25.0)

    //static final double angleForRotation = 14.0;
    double  rangeError;
    double  headingError;

    private List<Integer> cameraYawList = new ArrayList<>();
    private List<Double> currentYawList = new ArrayList<>();
    /**
     * {@link #aprilTag} is the variable to store our instance of the AprilTag processor.
     */
    private AprilTagProcessor aprilTag;
    private DcMotorEx left;
    private DcMotorEx right; 
    private IMU imu;

    /**
     * {@link #visionPortal} is the variable to store our instance of the vision portal.
     */
    private VisionPortal visionPortal;

    @Override
    public void runOpMode() {
        left = hardwareMap.get(DcMotorEx.class, "leftDrive");
        right = hardwareMap.get(DcMotorEx.class, "rightDrive");
        
        left.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        right.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        
        left.setDirection(DcMotorEx.Direction.FORWARD);
        right.setDirection(DcMotorEx.Direction.REVERSE); //

        initAprilTag();
        imu = hardwareMap.get(IMU.class, "imu");

        RevHubOrientationOnRobot RevOrientation = new RevHubOrientationOnRobot(RevHubOrientationOnRobot.LogoFacingDirection.UP,RevHubOrientationOnRobot.UsbFacingDirection.RIGHT);

        imu.initialize(new IMU.Parameters(RevOrientation));
 

        // Wait for the DS start button to be touched.
        telemetry.addData("DS preview on/off", "3 dots, Camera Stream");
        telemetry.addData(">", "Touch Play to start OpMode");
        telemetry.update();
        waitForStart();

        if (opModeIsActive()) {
            while (opModeIsActive()) {
                left.setPower(0);
                right.setPower(0);


                
                //driveToTag();

                // Push telemetry to the Driver Station.

                // Save CPU resources; can resume streaming when needed.
                if (gamepad1.dpad_down) {
                    visionPortal.stopStreaming();
                } else if (gamepad1.dpad_up) {
                    visionPortal.resumeStreaming();
                }

                telemetry.addData("tag",tagFound);
                telemetry.update();
                imuTurn();
                

                // Share the CPU.
                sleep(20);
            }
        }

        // Save more CPU resources when camera is no longer needed.
    

    }   // end method runOpMode()

    /**
     * Initialize the AprilTag processor.
     */
    private void initAprilTag() {

        // Create the AprilTag processor.
        aprilTag = new AprilTagProcessor.Builder()
            .setTagLibrary(EcoEquilibriumGameDatabase.getEcoEquilibriumTagLibrary())
            .setOutputUnits(DistanceUnit.MM, AngleUnit.DEGREES)
            .setDrawAxes(false)
            .setDrawCubeProjection(false)
            .setDrawTagOutline(true)
            //.setTagFamily(AprilTagProcessor.TagFamily.TAG_36h11)

            // == CAMERA CALIBRATION ==
            // If you do not manually specify calibration parameters, the SDK will attempt
            // to load a predefined calibration for your camera.
            //.setLensIntrinsics(578.272, 578.272, 402.145, 221.506)

            // ... these parameters are fx, fy, cx, cy.

            .build();

        // Create the vision portal by using a builder.
        VisionPortal.Builder builder = new VisionPortal.Builder();

        // Set the webcam (name is assumed to be "Webcam 1")
        builder.setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"));

        // Choose a camera resolution. Not all cameras support all resolutions.
        //builder.setCameraResolution(new Size(640, 480));

        // Enable the RC preview (LiveView).  Set "false" to omit camera monitoring.
        //builder.enableCameraMonitoring(true);

        // Set the stream format; MJPEG uses less bandwidth than default YUY2.
        //builder.setStreamFormat(VisionPortal.StreamFormat.YUY2);

        // Choose whether or not LiveView stops if no processors are enabled.
        // If set "true", monitor shows solid orange screen if no processors enabled.
        // If set "false", monitor shows camera view without annotations.
        //builder.setAutoStopLiveView(false);

        // Set and enable the processor.
        builder.addProcessor(aprilTag);

        // Build the Vision Portal, using the above settings.
        visionPortal = builder.build();

        // Disable or re-enable the aprilTag processor at any time.
        //visionPortal.setProcessorEnabled(aprilTag, true);

    }   // end method initAprilTag()


    /**
     * Function to add telemetry about AprilTag detections.
     */
    private void telemetryAprilTag() {

        List<AprilTagDetection> currentDetections = aprilTag.getDetections(); 
        telemetry.addData("# AprilTags Detected", currentDetections.size());
        
        if (currentDetections.size() > 0){
                AprilTagDetection detection = aprilTag.getDetections().get(0);
                telemetry.addLine(detection.metadata.name);
                telemetry.addLine(String.format("XYZ %6.1f %6.1f %6.1f  (cm)", detection.ftcPose.x, detection.ftcPose.y, detection.ftcPose.z));
                telemetry.addLine(String.format("PRY %6.1f %6.1f %6.1f  (deg)", detection.ftcPose.pitch, detection.ftcPose.roll, detection.ftcPose.yaw));
                leftTarget = (int)detection.ftcPose.y;
                rightTarget = (int) detection.ftcPose.y;
                tagFound = true;
                //cameraYawList.clear();
                cameraYaw = (int)detection.ftcPose.yaw;
                rangeError   = (detection.ftcPose.range - DESIRED_DISTANCE);
                headingError = detection.ftcPose.bearing;
                telemetry.addData("tag",tagFound);
                telemetry.addData("headingError",headingError);

                
                if (cameraYawList.isEmpty()) {
                    cameraYawList.add(cameraYaw);
                    left.setPower(0);
                     right.setPower(0);
}

        }

        // Step through the list of detections and display info for each one.
        // for (AprilTagDetection detection : currentDetections) {
        //     if (detection.metadata != null) {
        //         telemetry.addLine(String.format("\n==== (ID %d)", detection.id));
        //         telemetry.addLine(detection.metadata.name);
        //         telemetry.addLine(String.format("XYZ %6.1f %6.1f %6.1f  (cm)", detection.ftcPose.x, detection.ftcPose.y, detection.ftcPose.z));
        //         telemetry.addLine(String.format("PRY %6.1f %6.1f %6.1f  (deg)", detection.ftcPose.pitch, detection.ftcPose.roll, detection.ftcPose.yaw));
        //         leftTarget = (int)detection.ftcPose.y;
        //         rightTarget = (int) detection.ftcPose.y;
        //         cameraYaw = (int)detection.ftcPose.yaw;
        //         telemetry.addLine(String.format("RBE %6.1f %6.1f %6.1f  (cm, deg, deg)", detection.ftcPose.range, detection.ftcPose.bearing, detection.ftcPose.elevation));
        //     } else {
        //         telemetry.addLine(String.format("\n==== (ID %d) Unknown", detection.id));
        //         telemetry.addLine(String.format("Center %6.0f %6.0f   (pixels)", detection.center.x, detection.center.y));
                
        //     }
        //}   // end for() loop

        // Add "key" information to telemetry
        //telemetry.addLine("\nkey:\nXYZ = X (Right), Y (Forward), Z (Up) dist.");
        telemetry.addLine("PRY = Pitch, Roll & Yaw (XYZ Rotation)");
       // telemetry.addLine("RBE = Range, Bearing & Elevation");
        YawPitchRollAngles orientation = imu.getRobotYawPitchRollAngles();
        AngularVelocity angularVelocity = imu.getRobotAngularVelocity(AngleUnit.DEGREES);

                telemetry.addData("Yaw (robot)", "%.2f Deg. (Heading)", orientation.getYaw(AngleUnit.DEGREES));
                // telemetry.addData("Pitch (X)", "%.2f Deg.", orientation.getPitch(AngleUnit.DEGREES));
                // telemetry.addData("Roll (Y)", "%.2f Deg.\n", orientation.getRoll(AngleUnit.DEGREES));
                // telemetry.addData("Yaw (Z) velocity", "%.2f Deg/Sec", angularVelocity.zRotationRate);
                // telemetry.addData("Pitch (X) velocity", "%.2f Deg/Sec", angularVelocity.xRotationRate);
                // telemetry.addData("Roll (Y) velocity", "%.2f Deg/Sec", angularVelocity.yRotationRate);

    }   // end method telemetryAprilTag()
private void tagCodeAssembly(){
    
      tagLine2();
    
    //  if (leftTarget < 5000){
    //      tagLine2();
    //     //imuTurn();
    //  }
     //telemetry.addData("target left:", leftTarget);
     //telemetry.addData("Currentrightmotorposition:", right.getCurrentPosition());
     //telemetry.addData("COUNTSPERCM:", COUNTS_PER_CM);
     //telemetry.addData("COUNTSPERWHEELREV:", COUNTS_PER_WHEEL_REV);
}

private void robotMovement(double drive, double turn){
        double linear = Range.clip(drive + turn, -1.0, 1.0);
        double another = Range.clip(drive-turn,-1.0, 1.0);
        left.setPower(another);
        right.setPower(linear);
}

private void tagLine(){
    double horizontalDistance;
    double verticalDistance;
    
    double yaw = Math.toRadians(cameraYaw);
    
    horizontalDistance = leftTarget*Math.cos(yaw);
    verticalDistance = leftTarget*Math.sin(yaw);
    
    int horizontalDistanceTicks = (int)(horizontalDistance * COUNTS_PER_CM);
    telemetry.addData("horizontal(ticks)", horizontalDistanceTicks);
    
    int verticalDistanceTicks = (int)(verticalDistance * COUNTS_PER_CM);
    telemetry.addData("vertical(ticks)", verticalDistanceTicks);
    // right.setTargetPosition(horizontalDistanceTicks);
    // right.setMode(DcMotorEx.RunMode.RUN_TO_POSITION);
    // right.setVelocity((100/60)*COUNTS_PER_WHEEL_REV);
    // right.setPower(-0.5);
    
}

private void tagLine2(){
    if(gamepad1.left_bumper && tagFound){
        // drive = Range.clip(rangeError * 0.8, -1.0, 1.0);
        // turn  = Range.clip(headingError * TURN_GAIN, -1.0, 1.0) ; 
        // telemetry.addData("Auto","Drive %5.2f, Turn %5.2f", drive, turn);
        // Only correct range if outside tolerance
        drive = Range.clip(rangeError * SPEED_GAIN, -1.0, 1.0);
        turn = Range.clip(headingError * TURN_GAIN, -1.0, 1.0);

    robotMovement(drive, turn);

    }
    else{
        drive = -gamepad1.left_stick_y;
        turn = gamepad1.right_stick_x;
        telemetry.addData("Manual","Drive %5.2f, Turn %5.2f", drive, turn);
    }
       telemetryAprilTag();
       telemetry.update();
       robotMovement(drive, turn);
    //sleep(10);
    // double distanceRotation = (angleForRotation/360)*(2*Math.PI*20);// 12.5(center of robot)
    // telemetry.addData("drotation", distanceRotation);
    // int distanceTicks = (int)(distanceRotation * COUNTS_PER_CM);
    // int rightTarget = distanceTicks;
    // telemetry.addData("right Target", rightTarget);
    // //cameraYawList.clear();
    //telemetryAprilTag();
    // left.setTargetPosition(rightTarget);
    // left.setMode(DcMotorEx.RunMode.RUN_TO_POSITION); 
    // left.setVelocity((100/60)*COUNTS_PER_WHEEL_REV);
    // left.setPower(-0.5);
    // sleep(200);
    // double distanceHyp = 58.51;
    // int distanceTravel = (int)(distanceHyp * COUNTS_PER_CM);
    // int target = distanceTravel;
    // left.setTargetPosition(target);
    // right.setTargetPosition(target);
    // left.setMode(DcMotorEx.RunMode.RUN_TO_POSITION); 
    // right.setMode(DcMotorEx.RunMode.RUN_TO_POSITION); 
    // left.setVelocity((100/60)*COUNTS_PER_WHEEL_REV);
    // right.setVelocity((100/60)*COUNTS_PER_WHEEL_REV);
    // left.setPower(-0.5);
    // right.setPower(0.5);
    
}

private void imuTurn(){
    tagLine2();
    if(gamepad1.right_bumper){
        YawPitchRollAngles orientation = imu.getRobotYawPitchRollAngles();
        double currentYaw = orientation.getYaw(AngleUnit.DEGREES);
        double distanceRobot = (90.0/360)*(2* Math.PI *20);// 12.5(center of robot)
        int distanceTicks = (int)(distanceRobot * COUNTS_PER_CM);
        int rightTarget = distanceTicks;
        telemetry.addData("target(ticks)", distanceTicks);
        right.setTargetPosition(rightTarget);
        //right.setTargetPosition(610*rightTarget);
        right.setMode(DcMotorEx.RunMode.RUN_TO_POSITION); 
        //left.setVelocity((200/60)*COUNTS_PER_WHEEL_REV);
        right.setVelocity((100/60)*COUNTS_PER_WHEEL_REV);
        //left.setPower(0.5);
        right.setPower(-0.5);   
    }
    
}



}   // end class




