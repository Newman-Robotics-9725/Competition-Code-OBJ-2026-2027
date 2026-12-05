package org.firstinspires.ftc.teamcode;



import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import java.lang.Thread;
import java.util.Set;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.Pose2D;


/*
 * This file contains an minimal example of a Linear "OpMode". An OpMode is a 'program' that runs in either
 * the autonomous or the teleop period of an FTC match. The names of OpModes appear on the menu
 * of the FTC Driver Station. When a selection is made from the menu, the corresponding OpMode
 * class is instantiated on the Robot Controller and executed.
 *
 * This particular OpMode just executes a basic Tank Drive Teleop for a two wheeled robot
 * It includes all the skeletal structure that all linear OpModes contain.
 *
 * Use Android Studio to Copy this Class, and Paste it into your team's code folder with a new name.
 * Remove or comment out the @Disabled line to add this OpMode to the Driver Station OpMode list
 */

@TeleOp(name="Main Teleop With Odom", group="Linear OpMode")

public class MainCode extends LinearOpMode {
    private enum Mode{DONOTHING, MOVEXY, GOBACK}
    // Declare OpMode members.
    private ElapsedTime runtime = new ElapsedTime();
    private DcMotor leftFrontDrive   = null;
    private DcMotor rightFrontDrive  = null;
    private DcMotor leftBackDrive  = null;
    private DcMotor rightBackDrive  = null;
    private DcMotor inTake = null;
    private DcMotor launchMotorLeft = null; 
    private DcMotor launchMotorRight = null;
    private Servo servol = null;
    private Servo servor = null;
    private CRServo plateServoL = null;
    private CRServo plateServoR = null;

    Mode action = Mode.DONOTHINg;
    private GoBildaPinpointDriver odom;
    
    double slPos = 0;
    double srPos = 0;
    double slinPos = 0;
    double srinPos = 0;
    double maxPow = 1;
    int power = 0;
    int direction = 0; 
    private double xOdomOffset = 20.0;
    private double yOdomOffset = -174.0;

    private static final double KP_MOVE = 0.004;
    private static final double KP_TURN = 0.015;
    private double movementPower = 0.3;
    private static final double MAX_MOVE_POWER = 0.35;
    private static final double MIN_MOVE_POWER = 0.08;
    private static final double MAX_TURN_POWER = 0.20;
    private static final double MIN_TURN_POWER = 0.06;
    private static final double POSITION_TOLERANCE_MM = 3.0;
    private static final double HEADING_TOLERANCE_DEG = 1.0;
    
        public void setDrivePower(double leftFrontPower, double rightFrontPower, double rightBackPower, double leftBackPower) {
            // Output the values to the motor drives.
            leftFrontDrive.setPower(leftFrontPower);
            rightFrontDrive.setPower(rightFrontPower);
            rightBackDrive.setPower(rightBackPower);
            leftBackDrive.setPower(leftBackPower);
        }   
        
        public void driveRobot(double axial, double lateral, double yaw) {
            // Combine drive and turn for blended motion.
            // Combine the joystick requests for each axis-motion to determine each wheel's power.
            // Set up a variable for each drive wheel to save the power level for telemetry.
            double leftFrontPower  = axial - lateral + yaw;
            double rightFrontPower = axial + lateral - yaw;
            double leftBackPower   = axial + lateral + yaw;
            double rightBackPower  = axial - lateral - yaw;

            if (action == Mode.MOVEXY){
                telemetry.addLine("LF power: " + leftFrontPower + ", RF power: " + rightFrontPower + ", LB power: " + leftBackPower + ", RB power: " + rightBackPower);
        // Normalize all powers together so ratios are preserved and no value exceeds 1.
        double denominator = Math.max(1.0, Math.max(Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower)), Math.max(Math.abs(leftBackPower), Math.abs(rightBackPower))));
        setDrivePower(leftFrontPower / denominator, rightFrontPower / denominator, rightBackPower / denominator, leftBackPower / denominator);
            }
          else{  
        setDrivePower(leftFrontPower, rightFrontPower, rightBackPower, leftBackPower);
          }
          }

        private double angleError(double target, double current) {
        return ((target - current + 540.0) % 360.0) - 180.0;
        }

        private double clip(double value, double min, double max) {
        return Math.max(min, Math.min(max, value));
        }

        private void stopDrive() {
        setDrivePower(0, 0, 0, 0);
        }

        public void moveUsingOdom(double moveToX, double moveToY, double moveToAngle) {
        // Read the current field position from Pinpoint. X/Y and targets are in mm.
        double x = odom.getPosX(DistanceUnit.MM);
        double y = odom.getPosY(DistanceUnit.MM);

        // Pinpoint heading is positive counterclockwise; keep that convention here.
        double heading = odom.getHeading(AngleUnit.DEGREES);

        // Error vector from the robot's current location to the target location.
        double errorX = moveToX - x;
        double errorY = moveToY - y;
        double distance = Math.hypot(errorX, errorY);
        double headingError = angleError(moveToAngle, heading);

        // Stop only when both position and heading are within tolerance.

        double forwardMovement = 0.0;
        double straffMovement = 0.0;

        // If position is already close enough, rotate without translating.
        if (distance > POSITION_TOLERANCE_MM) {
            // Scale power with distance while preserving the vector's direction.
            double movementPower = clip(KP_MOVE * distance, MIN_MOVE_POWER, MAX_MOVE_POWER);

            // Normalize the field-space error vector to the requested movement power.
            double moveFieldX = (errorX / distance) * movementPower;
            double moveFieldY = (errorY / distance) * movementPower;

            // Rotate field-space movement into robot-space forward/left commands.
            double headingRad = Math.toRadians(heading);
            forwardMovement = moveFieldX * Math.cos(headingRad) + moveFieldY * Math.sin(headingRad);
            straffMovement = -moveFieldX * Math.sin(headingRad)+ moveFieldY * Math.cos(headingRad);
        }

        double turnMovement = 0.0;
        if (Math.abs(headingError) > HEADING_TOLERANCE_DEG) {
            double turnPower = clip(Math.abs(KP_TURN * headingError), MIN_TURN_POWER, MAX_TURN_POWER);
            turnMovement = Math.copySign(turnPower, -headingError);
                                        // mag         sign
        }

        telemetry.addData("Movement vector", "forward %.2f, strafe %.2f, turn %.2f", forwardMovement, straffMovement, turnMovement);
        telemetry.addData("Target error", "X %.1f mm, Y %.1f mm, distance %.1f mm", errorX, errorY, distance);
        telemetry.addLine("Heading error: " + headingError);

        if (action == Mode.MOVEXY){
            driveRobot(forwardMovement, straffMovement, turnMovement);
            if (distance <= POSITION_TOLERANCE_MM && Math.abs(headingError) <= HEADING_TOLERANCE_DEG) {
                action = Mode.DONOTHING;
                stopDrive();
                return;
        }
        }
        else if (action == Mode.GOBACK){
            driveRobot(forwardMovement, straffMovement, turnMovement);
            if (Math.abs(headingError) <= HEADING_TOLERANCE_DEG && distance <= POSITION_TOLERANCE_MM) {
                    action = Mode.DONOTHING;
                    stopDrive();
                    telemetry.addLine("Target reached");
                return;
                
        }
        
        }        /*
        else if (action == Mode.ROTATE){
            driveRobot(0, 0, turnMovement);
            if (Math.abs(headingError) <= HEADING_TOLERANCE_DEG){
                action = Mode.UPDATEXY;
                driveRobot(0, 0, 0);
                }
            }
        else if (action == Mode.UPDATEXY){
            odom.setPosition(new Pose2D(x,y,));
        }
           */ 
        }
    
        public void moveIntake(boolean move, boolean directiony){
            if (move){
                power = 1;
            }
            else{
                power = 0;
            }
            if (directiony){
                direction = -1;
                action = Mode.MOVEXY;
                moveUsingOdom(300, 6900 ,135);
            }
            else{
                direction = 0;
            }
            inTake.setPower(power + direction);
        }
        
        public void moveAdjusters (boolean posONE, boolean posTWO){
            if (posONE){
                //servol.setPosition(servol.getPosition()+0.1);
                //servor.setPosition(servor.getPosition()+0.1);
                servol.setPosition(0);
                servor.setPosition(1);
            }
            else if (posTWO){
                //servol.setPosition(servol.getPosition()-0.1);
                //servor.setPosition(servor.getPosition()-0.1);
                servol.setPosition(1);
                servor.setPosition(0);
            }
            else{
                telemetry.addLine("nothing new");
            }
            slPos = servol.getPosition();
            srPos = servor.getPosition();
            telemetry.addLine("SR Pos is: " + srPos + ". SL Pos is: " + slPos);
        }
        
        public void launchBall (double posPower, double negPower){
            if (maxPow < (posPower - negPower)){
                launchMotorRight.setPower(maxPow); 
                launchMotorLeft.setPower(maxPow);
            }
            else{
            launchMotorRight.setPower(posPower - negPower); 
            launchMotorLeft.setPower(posPower - negPower);
            }
        }
        
        public void adjustLaunch (boolean right, boolean left){
            if (right){
                maxPow += 0.01;
                sleep (100);
            }
            if (left){
                maxPow -=0.01;
                sleep (100);
            }
        }
        
        public void setLaunchPower (boolean pollen, boolean necter){
            if (pollen){
                maxPow = 0.52;
            }
            else if (necter){
                maxPow = 0.56;
            }
            sleep (10);
        }
        
        public void plateLift (boolean locOne, boolean locTwo){
            if (locOne == true){
                //servo encoded poorly
                plateServoL.setPower(1);
                plateServoR.setPower(1);
            }
            else if (locTwo == true){
                plateServoL.setPower(-1);
                plateServoR.setPower(-1);
            }
            else{
                telemetry.addLine("nothing new lift");
                plateServoL.setPower(0);
                plateServoR.setPower(0);
            }
            //srinPos = plateServoR.getPosition();
            //telemetry.addLine("SRin Power is: " + slinPos + ". SLin Pos is: " + srinPos);
        }

    @Override
    public void runOpMode() {
        telemetry.addData("Status", "Initialized");
        telemetry.update();

        // Initialize the hardware variables. Note that the strings used here as parameters
        // to 'get' must correspond to the names assigned during the robot configuration
        // step (using the FTC Robot Controller app on the phone).
        leftFrontDrive  = hardwareMap.get(DcMotor.class, "drivefl");//port 0
        rightFrontDrive = hardwareMap.get(DcMotor.class, "drivefr");//port 1
        leftBackDrive = hardwareMap.get(DcMotor.class, "drivebl");//port 2
        rightBackDrive = hardwareMap.get(DcMotor.class, "drivebr");//port 3
        inTake = hardwareMap.get(DcMotor.class, "intake");//port 1 ex
        launchMotorLeft = hardwareMap.get(DcMotor.class, "launchLeft");// port 0 ex
        launchMotorRight = hardwareMap.get(DcMotor.class, "launchRight");// port 2 ex
        servol = hardwareMap.get(Servo.class, "leftServo");// port 0
        servor = hardwareMap.get(Servo.class, "rightServo");// port 1
        plateServoL = hardwareMap.get(CRServo.class, "intakeLeft"); //2
        plateServoR = hardwareMap.get(CRServo.class, "intakeRight"); //3
        odom = hardwareMap.get(GoBildaPinpointDriver.class,"odom");

        odom.setOffsets(xOdomOffset,yOdomOffset,DistanceUnit.MM);
        odom.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        odom.setEncoderDirections(GoBildaPinpointDriver.EncoderDirection.FORWARD, GoBildaPinpointDriver.EncoderDirection.REVERSED);
        odom.resetPosAndIMU();
        telemetry.addLine("Odometry initialized, Keep robot still");
        telemetry.update();
        // Give the IMU time to calibrate
        sleep(500);
        odom.update();
        
        // To drive forward, most robots need the motor on one side to be reversed, because the axles point in opposite directions.
        // Pushing the left stick forward MUST make robot go forward. So adjust these two lines based on your first test drive.
        // Note: The settings here assume direct drive on left and right wheels.  Gear Reduction or 90 Deg drives may require direction flips
        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);//FORWARD
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);//REVERSE
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);//FORWARD
        inTake.setDirection(DcMotor.Direction.FORWARD);
        launchMotorLeft.setDirection(DcMotor.Direction.FORWARD);
        launchMotorRight.setDirection(DcMotor.Direction.REVERSE);
        servol.setDirection(Servo.Direction.REVERSE); //flips 1 and 0 position
        servor.setDirection(Servo.Direction.FORWARD);
        plateServoL.setDirection(CRServo.Direction.FORWARD);
        plateServoR.setDirection(CRServo.Direction.REVERSE);

        // Wait for the game to start (driver presses START)
        waitForStart();
        runtime.reset();

        // run until the end of the match (driver presses STOP)
        while (opModeIsActive()) {
            odom.update();
            driveRobot(gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);
            moveIntake(gamepad1.left_bumper, gamepad1.right_bumper);
            launchBall(gamepad2.right_trigger, gamepad2.left_trigger);
            moveAdjusters(gamepad2.dpad_up, gamepad2.dpad_down);
            adjustLaunch(gamepad2.dpad_right, gamepad2.dpad_left);
            plateLift(gamepad2.a, gamepad2.y);
            setLaunchPower(gamepad2.x, gamepad2.b);
            telemetry.addLine("launcher had a max power of " + maxPow);
            telemetry.addLine("CRservo power R: " + plateServoR.getPower() + " L: " + plateServoR.getPower());
            telemetry.update();
        }
    }
}
