#include "ui/Settings.h"

#include <filesystem>
#include <fstream>
#include <system_error>

namespace ui {

std::string settingsPath() {
    namespace fs = std::filesystem;
    std::error_code ec;
    if (fs::is_directory("presets", ec)) return "settings.json";
    if (fs::is_directory("../presets", ec)) return "../settings.json";
    return "settings.json";
}

bool saveSettings(const Settings& s, const std::string& path) {
    std::ofstream out(path, std::ios::trunc);
    if (!out) return false;
    out << "{\n";
    out << "  \"language\": \"" << (s.language == Lang::Italian ? "it" : "en") << "\"\n";
    out << "}\n";
    return static_cast<bool>(out);
}

bool loadSettings(Settings& s, const std::string& path) {
    std::ifstream in(path);
    if (!in) return false;
    const std::string text((std::istreambuf_iterator<char>(in)),
                           std::istreambuf_iterator<char>());

    const std::size_t at = text.find("\"language\"");
    if (at == std::string::npos) return false;
    const std::size_t colon = text.find(':', at);
    const std::size_t q1 = colon == std::string::npos ? colon : text.find('"', colon);
    const std::size_t q2 = q1 == std::string::npos ? q1 : text.find('"', q1 + 1);
    if (q1 == std::string::npos || q2 == std::string::npos) return false;
    s.language = text.substr(q1 + 1, q2 - q1 - 1) == "it" ? Lang::Italian : Lang::English;
    return true;
}

} // namespace ui
