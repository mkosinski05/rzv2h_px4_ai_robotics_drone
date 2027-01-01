// Observation id constants mirroring rzv2h_hri_msgs/GestureObservation.msg (OBS_*).
// Capability ABI: these are neutral BODY-POSE observations, NOT robot actions. The numeric values are
// identical to GestureObservation::OBS_* so a classified id maps 1:1 onto the published message.
// The drone-action mapping (ARMS_CROSSED_CHEST -> LAND, HANDS_ON_HEAD -> RTL, ...) lives in the drone
// gesture_controller (product), NOT here.
// Header-only — no ROS/rclcpp dependency so the rules + tests link into native unit tests.
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

namespace gesture_classifier {

// Body-pose observation ids (values == rzv2h_hri_msgs/GestureObservation OBS_*).
inline constexpr uint8_t O_NONE                       = 0;
inline constexpr uint8_t O_T_POSE                     = 1;
inline constexpr uint8_t O_RIGHT_ARM_RAISED           = 2;
inline constexpr uint8_t O_RIGHT_ARM_LOWERED          = 3;
inline constexpr uint8_t O_LEFT_ARM_EXTENDED          = 4;
inline constexpr uint8_t O_RIGHT_ARM_EXTENDED         = 5;
inline constexpr uint8_t O_BOTH_ARMS_FORWARD          = 6;
inline constexpr uint8_t O_BOTH_ARMS_BACK             = 7;
inline constexpr uint8_t O_OPEN_PALM                  = 8;
inline constexpr uint8_t O_FIST                       = 9;
inline constexpr uint8_t O_ARMS_CROSSED_CHEST         = 10;
inline constexpr uint8_t O_HANDS_ON_HEAD              = 11;
inline constexpr uint8_t O_RIGHT_FOREARM_UP           = 12;
inline constexpr uint8_t O_RIGHT_FOREARM_DOWN         = 13;
inline constexpr uint8_t O_RIGHT_FOREARM_ACROSS_CHEST = 14;
inline constexpr uint8_t O_RIGHT_FOREARM_OUT          = 15;

// Returns "NONE" for unknown ids so downstream logs cannot crash on a future observation value.
inline const char* observation_name(uint8_t oid) {
  switch (oid) {
    case O_NONE:                       return "NONE";
    case O_T_POSE:                     return "T_POSE";
    case O_RIGHT_ARM_RAISED:           return "RIGHT_ARM_RAISED";
    case O_RIGHT_ARM_LOWERED:          return "RIGHT_ARM_LOWERED";
    case O_LEFT_ARM_EXTENDED:          return "LEFT_ARM_EXTENDED";
    case O_RIGHT_ARM_EXTENDED:         return "RIGHT_ARM_EXTENDED";
    case O_BOTH_ARMS_FORWARD:          return "BOTH_ARMS_FORWARD";
    case O_BOTH_ARMS_BACK:             return "BOTH_ARMS_BACK";
    case O_OPEN_PALM:                  return "OPEN_PALM";
    case O_FIST:                       return "FIST";
    case O_ARMS_CROSSED_CHEST:         return "ARMS_CROSSED_CHEST";
    case O_HANDS_ON_HEAD:              return "HANDS_ON_HEAD";
    case O_RIGHT_FOREARM_UP:           return "RIGHT_FOREARM_UP";
    case O_RIGHT_FOREARM_DOWN:         return "RIGHT_FOREARM_DOWN";
    case O_RIGHT_FOREARM_ACROSS_CHEST: return "RIGHT_FOREARM_ACROSS_CHEST";
    case O_RIGHT_FOREARM_OUT:          return "RIGHT_FOREARM_OUT";
    default:                           return "NONE";
  }
}

// Returns 0 (O_NONE) if name is not recognised.
inline uint8_t observation_id_from_name(const std::string& name) {
  static const std::unordered_map<std::string, uint8_t> table = {
    {"NONE",                       O_NONE},
    {"T_POSE",                     O_T_POSE},
    {"RIGHT_ARM_RAISED",           O_RIGHT_ARM_RAISED},
    {"RIGHT_ARM_LOWERED",          O_RIGHT_ARM_LOWERED},
    {"LEFT_ARM_EXTENDED",          O_LEFT_ARM_EXTENDED},
    {"RIGHT_ARM_EXTENDED",         O_RIGHT_ARM_EXTENDED},
    {"BOTH_ARMS_FORWARD",          O_BOTH_ARMS_FORWARD},
    {"BOTH_ARMS_BACK",             O_BOTH_ARMS_BACK},
    {"OPEN_PALM",                  O_OPEN_PALM},
    {"FIST",                       O_FIST},
    {"ARMS_CROSSED_CHEST",         O_ARMS_CROSSED_CHEST},
    {"HANDS_ON_HEAD",              O_HANDS_ON_HEAD},
    {"RIGHT_FOREARM_UP",           O_RIGHT_FOREARM_UP},
    {"RIGHT_FOREARM_DOWN",         O_RIGHT_FOREARM_DOWN},
    {"RIGHT_FOREARM_ACROSS_CHEST", O_RIGHT_FOREARM_ACROSS_CHEST},
    {"RIGHT_FOREARM_OUT",          O_RIGHT_FOREARM_OUT},
  };
  const auto it = table.find(name);
  return it == table.end() ? O_NONE : it->second;
}

// All non-NONE observation ids in deterministic order (for params iteration).
inline const std::vector<std::pair<uint8_t, const char*>>& all_observations() {
  static const std::vector<std::pair<uint8_t, const char*>> v = {
    {O_T_POSE,                     "T_POSE"},
    {O_RIGHT_ARM_RAISED,           "RIGHT_ARM_RAISED"},
    {O_RIGHT_ARM_LOWERED,          "RIGHT_ARM_LOWERED"},
    {O_LEFT_ARM_EXTENDED,          "LEFT_ARM_EXTENDED"},
    {O_RIGHT_ARM_EXTENDED,         "RIGHT_ARM_EXTENDED"},
    {O_BOTH_ARMS_FORWARD,          "BOTH_ARMS_FORWARD"},
    {O_BOTH_ARMS_BACK,             "BOTH_ARMS_BACK"},
    {O_OPEN_PALM,                  "OPEN_PALM"},
    {O_FIST,                       "FIST"},
    {O_ARMS_CROSSED_CHEST,         "ARMS_CROSSED_CHEST"},
    {O_HANDS_ON_HEAD,              "HANDS_ON_HEAD"},
    {O_RIGHT_FOREARM_UP,           "RIGHT_FOREARM_UP"},
    {O_RIGHT_FOREARM_DOWN,         "RIGHT_FOREARM_DOWN"},
    {O_RIGHT_FOREARM_ACROSS_CHEST, "RIGHT_FOREARM_ACROSS_CHEST"},
    {O_RIGHT_FOREARM_OUT,          "RIGHT_FOREARM_OUT"},
  };
  return v;
}

// The four "forearm-at-shoulder-height" observations (a drone maps these to its ORBIT family).
inline bool is_forearm_family(uint8_t oid) {
  return oid == O_RIGHT_FOREARM_UP || oid == O_RIGHT_FOREARM_DOWN ||
         oid == O_RIGHT_FOREARM_ACROSS_CHEST || oid == O_RIGHT_FOREARM_OUT;
}

}  // namespace gesture_classifier
