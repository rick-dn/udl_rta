// ArduCopter mode number -> name. See copter_mode.hpp.
//
// Code flow:
//   copter_mode_name(n): linear scan of a fixed table (bounded: kModes.size())
//   -> matching name, or "UNKNOWN" if n is not listed.
//   copter_mode_from_name(s): same scan, strcmp on the name -> mode.
//
// Requirements: REC-001, OWN-001, STD-003, STD-004.
#include "udl_rta/mavlink/copter_mode.hpp"

#include <array>
#include <cstddef>
#include <cstring>

namespace udl_rta::mavlink {

namespace {

struct ModeEntry {
    CopterMode mode;
    // False positive in cppcheck 2.7: it does not see reads through a
    // constexpr std::array, but copter_mode_name() returns this field.
    // cppcheck-suppress unusedStructMember
    const char* name;
};

// One row per ArduCopter mode. Names match MAVROS' /mavros/state.mode strings,
// so consumers ported from the MAVROS adapter keep working unchanged.
constexpr std::array<ModeEntry, 26> kModes{{
    {CopterMode::Stabilize, "STABILIZE"},
    {CopterMode::Acro, "ACRO"},
    {CopterMode::AltHold, "ALT_HOLD"},
    {CopterMode::Auto, "AUTO"},
    {CopterMode::Guided, "GUIDED"},
    {CopterMode::Loiter, "LOITER"},
    {CopterMode::Rtl, "RTL"},
    {CopterMode::Circle, "CIRCLE"},
    {CopterMode::Land, "LAND"},
    {CopterMode::Drift, "DRIFT"},
    {CopterMode::Sport, "SPORT"},
    {CopterMode::Flip, "FLIP"},
    {CopterMode::AutoTune, "AUTOTUNE"},
    {CopterMode::PosHold, "POSHOLD"},
    {CopterMode::Brake, "BRAKE"},
    {CopterMode::Throw, "THROW"},
    {CopterMode::AvoidAdsb, "AVOID_ADSB"},
    {CopterMode::GuidedNoGps, "GUIDED_NOGPS"},
    {CopterMode::SmartRtl, "SMART_RTL"},
    {CopterMode::FlowHold, "FLOWHOLD"},
    {CopterMode::Follow, "FOLLOW"},
    {CopterMode::ZigZag, "ZIGZAG"},
    {CopterMode::SystemId, "SYSTEMID"},
    {CopterMode::AutoRotate, "AUTOROTATE"},
    {CopterMode::AutoRtl, "AUTO_RTL"},
    {CopterMode::Turtle, "TURTLE"},
}};

}  // namespace

const char* copter_mode_name(std::uint32_t custom_mode) noexcept {
    // Fixed-bound loop over a 26-entry table (STD-004); no map, no heap.
    for (std::size_t i = 0U; i < kModes.size(); ++i) {
        if (static_cast<std::uint32_t>(kModes[i].mode) == custom_mode) {
            return kModes[i].name;
        }
    }
    return "UNKNOWN";
}

bool copter_mode_from_name(const char* name, CopterMode& out) noexcept {
    if (name == nullptr) {
        return false;
    }
    // Same bounded scan; table names are short literals, so strcmp is bounded too.
    for (std::size_t i = 0U; i < kModes.size(); ++i) {
        if (std::strcmp(kModes[i].name, name) == 0) {
            out = kModes[i].mode;
            return true;
        }
    }
    return false;
}

}  // namespace udl_rta::mavlink
