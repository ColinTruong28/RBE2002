#include "robot.h"

void Robot::HandleAprilTag(const AprilTagDatum& tag)
{
    Serial.print(F("Tag [cx="));
    Serial.print(tag.cx);
    Serial.print(F(", cy="));
    Serial.print(tag.cy);
    Serial.print(F(", w="));
    Serial.print(tag.w);
    Serial.print(F(", h="));
    Serial.print(tag.h);
    Serial.print(F(", id="));
    Serial.print(tag.id);
    Serial.print(F(", rot="));
    Serial.print(tag.rot);
    Serial.println(F("]"));

    

    TeleplotPrintXY("tag", tag.cx, 120 - tag.cy);
    
    if (tag.id == targetTagID) {
        EnterApproachingState();
    }
    
    if (robotState == ROBOT_APPROACHING) {
        if (tag.w >= 65)
        {
            EnterIdleState();
        }
        else if (tag.w < 65 || abs(((int16_t)tag.cx - 80)) > 3) {
            float cameraSpeed = (65.0 - tag.w) * .25;
            float cameraAngVel = (tag.cx - 80.0) * -.01;
            Serial.println("Ang Velocity:" + String(cameraAngVel));
            Serial.println("Velocity:" + String(cameraSpeed));


            chassis.SetTwist(cameraSpeed, cameraAngVel);
        }
    }

#ifdef __3D_CAMERA__
/**
 * This will show a tag in the field of view of the camera, though not particularly
 * well. You'll have to zoom out in Teleplot and the scaling won't be proper, but you
 * can see the tag moving.
 * 
 * Contain your excitement.
 */
    char tagStr[80];
    char rotStr[10];

    float r = tag.rot * 3.1416 / 180.0;

    dtostrf(r, 3, 2, rotStr);

    sprintf(tagStr, ">3D|tag3d:S:cube:P:%i:%i:1:R:0:0:%s:W:%i:H:1:D:%i:C:#2ecc71", (tag.cx - 80), (tag.cy - 60), rotStr, tag.w, tag.h);
    Serial.println(tagStr);
#endif

    /**
     * TODO: Handle tag readings. 
     * 
     * If in searching, switch to approaching.
     * 
     * If in approaching, use proportional control to line up with garbage
     */

     
}

void Robot::EnterSearchingState(void)
{
    /** TODO: Set Romi to slowly spin to look for tags. */
    robotState = ROBOT_LIGHTHOUSING;
    chassis.SetTwist(0, PI/4);
}

void Robot::EnterApproachingState(void)
{
/**
* TODO: Turn on the LED when the Romi begins approaching. For extra points,
* blink out a number that corresponds to the tag ID (must be non-blocking!).
* Be sure to add code (elsewhere) to turn the LED off when the Romi is
* done aligning.
*/

    robotState = ROBOT_APPROACHING;

}

/** Note that the tolerances are in integers, since the camera works
* in integer pixels. If you have another method for calculations,
* you may need floats.
*/
bool Robot::CheckApproachComplete(int headingTolerance, int distanceTolerance)
{
    bool retVal = false;
    /** TODO: Add code to determine if the robot is at the correct location. */

    return retVal;
}