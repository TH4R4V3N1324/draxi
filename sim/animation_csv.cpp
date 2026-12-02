#include "animation_csv.hpp"

#include <algorithm>
#include <cctype>
#include <cstdlib>
#include <fstream>
#include <sstream>

#include "draxi/eye_command.hpp"

namespace draxi {

namespace {

constexpr const char* kBodyColumns[6] = {"body_roll", "body_pitch", "body_yaw", "body_x", "body_y", "body_z"};

// The eyes' columns, all optional: eye_expression and eye_mode take a name (or are empty to leave the
// eyes alone), eye_gaze_x and eye_gaze_y a number (empty: leave the gaze), eye_blink 1 on a frame
// that starts a blink
enum EyeColumn { kEyeExpression, kEyeMode, kEyeGazeX, kEyeGazeY, kEyeBlink, kEyeColumns };
constexpr const char* kEyeColumnNames[kEyeColumns] = {"eye_expression", "eye_mode", "eye_gaze_x", "eye_gaze_y", "eye_blink"};

// A name from the list, as its number; -1 for empty; -2 if it isn't one
template <size_t N>
int lookup(const std::string& cell, const char* const (&names)[N]) {
    if (cell.empty() || cell == "-") return -1;
    std::string lower = cell;
    std::transform(lower.begin(), lower.end(), lower.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    for (size_t i = 0; i < N; ++i) {
        if (lower == names[i]) return static_cast<int>(i);
    }
    return -2;
}

bool fail(std::string* error, const std::string& why) {
    if (error) *error = why;
    return false;
}

std::vector<std::string> split(const std::string& line) {
    std::vector<std::string> out;
    std::string cell;
    std::istringstream in(line);
    while (std::getline(in, cell, ',')) {
        const size_t a = cell.find_first_not_of(" \t\r"), b = cell.find_last_not_of(" \t\r");
        out.push_back(a == std::string::npos ? "" : cell.substr(a, b - a + 1));
    }
    return out;
}

}  // namespace

bool LoadedAnimation::load(const std::string& path, std::string* error) {
    std::ifstream file(path);
    if (!file) return fail(error, "can't open " + path);
    frames.clear();
    animation = Animation{};
    std::vector<int> jointColumn(kNumJoints, -1), bodyColumn(6, -1), eyeColumn(kEyeColumns, -1);
    bool header = false;
    std::string line;
    int lineNumber = 0;
    while (std::getline(file, line)) {
        ++lineNumber;
        if (line.empty() || line == "\r") continue;
        if (line[0] == '#') {
            // "# key=value, key=value": name, mode (layered or full) and fps
            for (const std::string& kv : split(line.substr(1))) {
                const size_t eq = kv.find('=');
                if (eq == std::string::npos) continue;
                const std::string key = kv.substr(0, eq), value = kv.substr(eq + 1);
                if (key == "name") name = value;
                if (key == "fps") animation.fps = static_cast<float>(std::atof(value.c_str()));
                if (key == "mode") {
                    if (value == "layered") animation.mode = Animation::Mode::Layered;
                    else if (value == "full") animation.mode = Animation::Mode::FullBody;
                    else return fail(error, "unknown mode '" + value + "'");
                }
            }
            continue;
        }
        const std::vector<std::string> cells = split(line);
        if (!header) {
            for (size_t c = 0; c < cells.size(); ++c) {
                for (size_t j = 0; j < kNumJoints; ++j) {
                    if (cells[c] == kJoints[j].name) jointColumn[j] = static_cast<int>(c);
                }
                for (size_t j = 0; j < 6; ++j) {
                    if (cells[c] == kBodyColumns[j]) bodyColumn[j] = static_cast<int>(c);
                }
                for (size_t j = 0; j < kEyeColumns; ++j) {
                    if (cells[c] == kEyeColumnNames[j]) eyeColumn[j] = static_cast<int>(c);
                }
            }
            for (size_t j = 0; j < kNumJoints; ++j) {
                if (jointColumn[j] < 0) return fail(error, std::string("no column for joint ") + kJoints[j].name);
            }
            header = true;
            continue;
        }
        AnimationFrame f{};
        for (size_t j = 0; j < kNumJoints; ++j) {
            const size_t c = static_cast<size_t>(jointColumn[j]);
            if (c >= cells.size()) return fail(error, "line " + std::to_string(lineNumber) + " is short");
            f.joints[j] = std::clamp(static_cast<float>(std::atof(cells[c].c_str())), kJoints[j].minRad, kJoints[j].maxRad);
        }
        for (size_t j = 0; j < 6; ++j) {
            const int c = bodyColumn[j];
            f.body[j] = c >= 0 && static_cast<size_t>(c) < cells.size()
                            ? static_cast<float>(std::atof(cells[static_cast<size_t>(c)].c_str())) : 0.0f;
        }
        auto eyeCell = [&](EyeColumn which) -> std::string {
            const int c = eyeColumn[which];
            return c >= 0 && static_cast<size_t>(c) < cells.size() ? cells[static_cast<size_t>(c)] : std::string();
        };
        const int expression = lookup(eyeCell(kEyeExpression), eyes::kExpressionNames);
        const int mode = lookup(eyeCell(kEyeMode), eyes::kModeNames);
        if (expression < -1) return fail(error, "line " + std::to_string(lineNumber) + ": no expression called '" + eyeCell(kEyeExpression) + "'");
        if (mode < -1) return fail(error, "line " + std::to_string(lineNumber) + ": no eye mode called '" + eyeCell(kEyeMode) + "'");
        f.eyes.expression = static_cast<int8_t>(expression);
        f.eyes.mode = static_cast<int8_t>(mode);
        const std::string gx = eyeCell(kEyeGazeX), gy = eyeCell(kEyeGazeY);
        if (!gx.empty() || !gy.empty()) {
            f.eyes.gaze = 1;
            f.eyes.gazeX = std::clamp(static_cast<float>(std::atof(gx.c_str())), -1.0f, 1.0f);
            f.eyes.gazeY = std::clamp(static_cast<float>(std::atof(gy.c_str())), -1.0f, 1.0f);
        }
        f.eyes.blink = std::atoi(eyeCell(kEyeBlink).c_str()) != 0 ? 1 : 0;
        frames.push_back(f);
    }
    if (!header) return fail(error, "no header line in " + path);
    if (frames.size() < 2) return fail(error, "fewer than two frames in " + path);
    if (!(animation.fps > 0)) return fail(error, "fps must be positive");
    animation.name = name.c_str();
    animation.frames = frames.data();
    animation.frameCount = frames.size();
    return true;
}

} // namespace draxi
