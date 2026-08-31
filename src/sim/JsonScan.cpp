#include "sim/JsonScan.h"

namespace sim {

void jsonKey(std::ofstream& out, const char* key) {
    out << "  \"" << key << "\": ";
}

std::string jsonEscape(const std::string& s) {
    std::string out;
    for (char ch : s) {
        if (ch == '"' || ch == '\\') { out += '\\'; out += ch; }
        else if (ch == '\n') out += "\\n";
        else out += ch;
    }
    return out;
}

bool jsonValue(const std::string& src, const std::string& key, std::string& out) {
    const std::string needle = "\"" + key + "\"";
    std::size_t at = 0;
    for (;;) {
        at = src.find(needle, at);
        if (at == std::string::npos) return false;
        const std::size_t colon = src.find_first_not_of(" \t\r\n", at + needle.size());
        if (colon == std::string::npos) return false;
        if (src[colon] != ':') { at += needle.size(); continue; }
        const std::size_t v = src.find_first_not_of(" \t\r\n", colon + 1);
        if (v == std::string::npos) return false;
        int depth = 0;
        bool inStr = src[v] == '"';
        std::size_t end = v;
        for (; end < src.size(); ++end) {
            const char ch = src[end];
            if (inStr) {
                if (ch == '\\') { ++end; continue; }
                if (ch == '"' && end > v) { ++end; break; }
            } else if (ch == '[' || ch == '{') ++depth;
            else if (ch == ']' || ch == '}') {
                if (depth == 0) break;
                --depth;
            } else if (ch == ',' && depth == 0) break;
        }
        out = src.substr(v, end - v);
        while (!out.empty() && (out.back() == ' ' || out.back() == '\n' ||
                                out.back() == '\r' || out.back() == '\t')) out.pop_back();
        if (out.size() >= 2 && out.front() == '"' && out.back() == '"')
            out = out.substr(1, out.size() - 2);
        return true;
    }
}

} // namespace sim
