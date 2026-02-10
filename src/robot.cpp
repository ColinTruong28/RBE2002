#include "robot.h"
#include <IRdecoder.h>
#include "serial_comm.h"

void Robot::InitializeRobot(void)
{
    chassis.InititalizeChassis();

    /**
     * Initialize the IR decoder. Declared extern in IRdecoder.h; see robot-remote.cpp
     * for instantiation and setting the pin.
     */
    decoder.init();

    /**
     * Put the lineSensor back in if you need is (say, for cliff detection)
     */
    // lineSensor.Initialize();

    /**
     * If using the Serial connection to the camera, initialize Serial1.
     * 
     * (TODO: Comment this out if using I2C)
     */
    Serial1.begin(115200);
}

void Robot::EnterIdleState(void)
{
    chassis.Stop();

    Serial.println("-> IDLE");
    robotState = ROBOT_IDLE;
    navGoal = NAV_NONE;
}

/**
 * The main loop for your robot. Process both synchronous events (motor control),
 * and asynchronous events (IR presses, distance readings, etc.).
*/
void Robot::RobotLoop(void) 
{
    /**
     * Handle any IR remote keypresses.
     */
    int16_t keyCode = decoder.getKeyCode();
    if(keyCode != -1) HandleKeyCode(keyCode);

    /**
     * Check if time to run the chassis loop, which handles low-level motion control.
     */
    if(chassis.CheckLoopFlag()) // 20 ms timer
    {
        /**
         * SpinOnce does a motor control update
         */
        chassis.SpinOnce();

        /**
         * You can put post motor update tasks here
         */

        // We do FK regardless of state
        Twist speedInLocalFrame = chassis.CalcMotionInLocalFrame();
        UpdatePose(speedInLocalFrame);

        /**
         * Here, we break with tradition and only call these functions if we're in the 
         * DRIVE_TO_POINT state. CheckReachedDestination() is expensive, so we don't want
         * to do all the maths when we don't need to.
         * 
         * While we're at it, we'll toss DriveToPoint() in, as well.
         */ 
        if(robotState == ROBOT_DRIVE_TO_POINT)
        {
            DriveToPoint();
            if(CheckReachedDestination()) HandleDestination();
        }
    }

    /**
     * Check the camera for april tags. Note that we _check_ regardless of state,
     * so that we don't end up with "stale" tag readings.
     * 
     * In the handler, we process tags, based on state
     */
    AprilTagDatum tag;
    if(camera.checkUART(tag)) HandleAprilTag(tag);

    /**
     * If you want to use the IMU for anything, you can do that here.
     */
    // TODO: IMU stuff, if needed

    /** 
     * The code below allows you to adjust gains using the Serial Monitor.
     * CheckSerialInput() returns true when it gets a complete string, which is
     * denoted by a newline character ('\n'). 
     * 
     * WARNING: Be sure to set your Serial Monitor to append a newline!!!!
     * 
     * When you're done tuning, you can comment out or just remove the line below 
     * to save ~1.5k of program memory.
     */
    if(CheckSerialInput()) ParseSerialInput();
}
