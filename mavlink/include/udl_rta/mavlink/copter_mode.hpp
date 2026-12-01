// ArduCopter flight modes: number <-> name.
//
// Code flow:
//   HEARTBEAT.custom_mode (uint32) -> copter_mode_name() -> "GUIDED", ...
//   set_mode("GUIDED") (string)    -> copter_mode_from_name() -> CopterMode
//   CopterMode                     -> static_cast<uint32_t> -> MAV_CMD_DO_SET_MODE
//
// Numbers come from ArduCopter/mode.h (Mode::Number) for V4.7.0-dev; they are
// part of ArduPilot's MAVLink contract and stable across releases.
//
// Requirements: REC-001 (recovery uses autopilot modes), OWN-001 (mode
// ownership needs the current mode), STD-003 (no strings on the heap).
#pragma once

#include <cstdint>

namespace udl_rta::mavlink {

enum class CopterMode : std::uint32_t {
    Stabilize = 0U,
    Acro = 1U,
    AltHold = 2U,
    Auto = 3U,
    Guided = 4U,
    Loiter = 5U,
    Rtl = 6U,
    Circle = 7U,
    Land = 9U,
    Drift = 11U,
    Sport = 13U,
    Flip = 14U,
    AutoTune = 15U,
    PosHold = 16U,
    Brake = 17U,
    Throw = 18U,
    AvoidAdsb = 19U,
    GuidedNoGps = 20U,
    SmartRtl = 21U,
    FlowHold = 22U,
    Follow = 23U,
    ZigZag = 24U,
    SystemId = 25U,
    AutoRotate = 26U,
    AutoRtl = 27U,
    Turtle = 28U,
};

// Name as MAVROS / MAVProxy print it (e.g. "GUIDED", "SMART_RTL").
// Returns "UNKNOWN" for numbers not in the table. The pointer is to a string
// literal: valid for the life of the program, never freed.
[[nodiscard]] const char* copter_mode_name(std::uint32_t custom_mode) noexcept;

// Name -> mode, exact match on the same names (as MavrosAdapter.set_mode()
// passes them to MAVROS). Returns false, out unchanged, for unknown names
// or nullptr.
[[nodiscard]] bool copter_mode_from_name(const char* name, CopterMode& out) noexcept;

}  // namespace udl_rta::mavlink
