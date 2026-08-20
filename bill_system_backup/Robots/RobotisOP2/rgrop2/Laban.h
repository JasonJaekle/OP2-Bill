#pragma once
#include <string>



namespace Laban
{


enum Direction
{
    RIGHT = 0,
    RIGHT_FORWARD = 1,
    FORWARD = 2,
    LEFT_FORWARD = 3,
    LEFT = 4,
    LEFT_BACKWARD = 5,
    BACKWARD = 6,
    RIGHT_BACKWARD = 7,
    PLACE = 8,

    DIRECTION_MAX
};


enum Level
{
    LOW = 0,
    MIDDLE = 1,
    HIGH = 2,

    LEVEL_MAX
};



enum Part
{
    ELBOW_LEFT = 0,
    ELBOW_RIGHT = 1,
    WRIST_LEFT = 2,
    WRIST_RIGHT = 3,

    PART_MAX
};



struct Position
{
    Direction direction;
    Level level;

    Position(Direction directionIn = PLACE, Level levelIn = LOW);

    static const char *ToStr(Level level);
    static const char *ToStr(Direction direction);

    void ToStr(std::string *pstrOut) const;
}; //struct Position



const char *ToStr(Part part);



} //namespace Laban
