/**
 * robot-nav.cpp is where you should put navigation routines.
 */

#include "robot.h"
#include "utils.h"

void Robot::UpdatePose(const Twist& twist)
{
    /**
     * TODO: Add your FK algorithm to update currPose here.
     */

    float prevTheta = currPose.theta;
    currPose.theta += twist.omega * .02;
    float thetaStar = (prevTheta + currPose.theta) / 2.0;
    currPose.x += twist.u * cos(thetaStar) * .02;
    currPose.y += twist.u * sin(thetaStar) * .02;


#ifdef __NAV_DEBUG__
    TeleplotPrintXY("loc", currPose.x, currPose.y);
    TeleplotPrint("theta", currPose.theta);
#endif

}

/**
 * Sets a destination in the lab frame.
 */
void Robot::SetDestination(const Pose& dest)
{
    /**
     * TODO: Turn on LED, as well.
     */
    Serial.print("Setting dest to: ");
    Serial.print(dest.x);
    Serial.print(", ");
    Serial.print(dest.y);
    Serial.print('\n');

    destPose = dest;
    robotState = ROBOT_DRIVE_TO_POINT;
}

void Robot::DriveToPoint(void)
{
    if(robotState == ROBOT_DRIVE_TO_POINT)
    {
        /**
         * TODO: Add your IK algorithm here. It should culminate in a call to SetTwist()
         */
        float deltaX = destPose.x - currPose.x;
        float deltaY = destPose.y - currPose.y;
        float edist = sqrt((deltaX * deltaX) + (deltaY * deltaY));
        float etheta = (atan2(deltaY, deltaX)) - currPose.theta;
        
        if (etheta > PI){
            etheta -= 2.0 * PI;
        } else if (etheta < -PI){
            etheta += 2.0 * PI;
        } 

        

        chassis.SetTwist(kDist * edist, kTheta * etheta);
        

#ifdef __NAV_DEBUG__
        TeleplotPrint("edist", edist);
        TeleplotPrint("etheta", etheta);
        TeleplotPrint("curr_theta", currPose.theta);
#endif
    }
}

bool Robot::CheckReachedDestination(void)
{
    bool retVal = false;

    /**
     * TODO: Add code to check if you've reached destination here.
     */
    if (abs(destPose.x - currPose.x) <= 2.0 && abs(destPose.y - currPose.y) <= 2.0) {
        retVal = true;
    }
     

    return retVal;
}

void Robot::HandleDestination(void)
{
    /**
     * TODO: Changle call to idle to start searching.
     * 
     * We're at the commanded point, now turn slowly and look for an april tag.
     */
     EnterSearchingState();
    

     //EnterIdleState();
}