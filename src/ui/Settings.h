#pragma once
#include <string>

#include "ui/Strings.h"

// Per-person, per-device app preferences - language today, more later. Not
// part of an engine design (that's what presets are for) and not part of the
// control bindings (that's controls.json): its own small file, alongside them.
namespace ui {

struct Settings {
    Lang language = Lang::English;
};

// "settings.json" next to the presets directory, wherever that turns out to
// be - the same rule bindingsPath() uses, for the same reason.
std::string settingsPath();

bool saveSettings(const Settings& s, const std::string& path);
bool loadSettings(Settings& s, const std::string& path);

} // namespace ui
