#include "course_project/types.h"

namespace course {

const char* modeName(Mode m) {
    switch (m) {
        case Mode::INIT: return "INIT";
        case Mode::FOLLOW_1: return "FOLLOW_1";
        case Mode::PASS_1: return "PASS_1";
        case Mode::APPROACH_TURN: return "APPROACH_TURN";
        case Mode::TURN_LEFT: return "TURN_LEFT";
        case Mode::FOLLOW_2: return "FOLLOW_2";
        case Mode::TURN_LEFT_2: return "TURN_LEFT_2";
        case Mode::FOLLOW_3: return "FOLLOW_3";
        case Mode::SEARCH: return "SEARCH";
        case Mode::TRACK: return "TRACK";
        case Mode::STOP: return "STOP";
    }
    return "UNKNOWN";
}

}  // namespace course
