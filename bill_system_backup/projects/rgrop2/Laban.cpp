#include "Laban.h"


namespace Laban
{


Position::Position(Direction directionIn, Level levelIn)
    :   direction(directionIn)
    ,   level(levelIn)
{ }




void Position::ToStr(std::string *pstrOut) const
{
    *pstrOut = ToStr(direction);
    pstrOut->append(" ");
    pstrOut->append(ToStr(level));
}



const char *Position::ToStr(Level level)
{
    switch (level)
        {
    default:
        return ("Unknown");

    case LOW:
        return ("low");

    case MIDDLE:
        return ("middle");

    case HIGH:
        return ("high");
        }
}



const char *Position::ToStr(Direction direction)
{
    switch (direction)
        {
    default:
        return ("Unknown");

    case RIGHT:
        return ("right");

    case RIGHT_FORWARD:
        return ("right forward");

    case FORWARD:
        return ("forward");

    case LEFT_FORWARD:
        return ("left forward");

    case LEFT:
        return ("left");

    case LEFT_BACKWARD:
        return ("left backward");

    case BACKWARD:
        return ("backward");

    case RIGHT_BACKWARD:
        return ("right backward");

    case PLACE:
        return ("place");
        } //switch (direction)
}



const char *ToStr(Part part)
{
    switch (part)
        {
    default:
        return ("Unknown");

    case ELBOW_LEFT:
        return ("left elbow");

    case ELBOW_RIGHT:
        return ("right elbow");

    case WRIST_LEFT:
        return ("left wrist");

    case WRIST_RIGHT:
        return ("right wrist");
        }
}



} //namespace Laban
