#include "sim/Exercise.h"

#include "sim/JsonScan.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iterator>

namespace sim {
namespace {

// lockedFields is a flat array of quoted strings: ["bore", "stroke"].
std::vector<std::string> extractStringArray(const std::string& arrText) {
    std::vector<std::string> out;
    std::size_t i = 0;
    while (i < arrText.size()) {
        if (arrText[i] == '"') {
            std::size_t j = i + 1;
            std::string s;
            while (j < arrText.size() && arrText[j] != '"') {
                if (arrText[j] == '\\' && j + 1 < arrText.size()) { s += arrText[j + 1]; j += 2; continue; }
                s += arrText[j]; ++j;
            }
            out.push_back(s);
            i = j + 1;
        } else {
            ++i;
        }
    }
    return out;
}

// objectives is an array of small flat objects: splits out each top-level
// {...} chunk so jsonValue() can be used on each one individually.
std::vector<std::string> extractObjectArray(const std::string& arrText) {
    std::vector<std::string> out;
    int depth = 0;
    std::size_t start = std::string::npos;
    for (std::size_t i = 0; i < arrText.size(); ++i) {
        const char ch = arrText[i];
        if (ch == '{') {
            if (depth == 0) start = i;
            ++depth;
        } else if (ch == '}') {
            --depth;
            if (depth == 0 && start != std::string::npos) {
                out.push_back(arrText.substr(start, i - start + 1));
                start = std::string::npos;
            }
        }
    }
    return out;
}

// Objective metrics that aren't a raw EngineDesign field: dyno results and
// the design summary's derived numbers. Anything not listed here falls back
// to designFieldValue(), so a raw field (bore, compression, redline, ...)
// works as a metric without being listed twice.
bool metricValue(const std::string& metric, const EngineDesign& d,
                 const DesignSummary& s, const Dyno& dyno, double& out) {
    if (metric == "peakPowerKw")    { out = dyno.peakPowerKw();  return true; }
    if (metric == "peakPowerRpm")   { out = dyno.peakPowerRpm(); return true; }
    if (metric == "peakTorqueNm")   { out = dyno.peakTorqueNm(); return true; }
    if (metric == "peakTorqueRpm")  { out = dyno.peakTorqueRpm(); return true; }
    if (metric == "specificOutput") {
        out = s.displacementL > 0.01 ? dyno.peakPowerKw() / s.displacementL : 0.0;
        return true;
    }
    if (metric == "displacementL")  { out = s.displacementL;  return true; }
    if (metric == "boreStroke")     { out = s.boreStroke;     return true; }
    if (metric == "rodLengthMm")    { out = s.rodLengthMm;    return true; }
    if (metric == "intakeValveMm")  { out = s.intakeValveMm;  return true; }
    if (metric == "exhaustValveMm") { out = s.exhaustValveMm; return true; }
    if (metric == "intakeLiftMm")   { out = s.intakeLiftMm;   return true; }
    if (metric == "exhaustLiftMm")  { out = s.exhaustLiftMm;  return true; }
    if (metric == "lsa")            { out = s.lsa;            return true; }
    if (metric == "overlap")        { out = s.overlap;        return true; }
    if (metric == "ivo")            { out = s.ivo;            return true; }
    if (metric == "ivc")            { out = s.ivc;            return true; }
    if (metric == "evo")            { out = s.evo;            return true; }
    if (metric == "evc")            { out = s.evc;            return true; }
    if (metric == "firingInterval") { out = s.firingInterval; return true; }
    if (metric == "valveFloatRpm")  { out = s.valveFloatRpm;  return true; }
    if (metric == "stoichAfr")      { out = s.stoichAfr;      return true; }
    if (metric == "fuelLhvMJ")      { out = s.fuelLhvMJ;      return true; }
    return designFieldValue(d, metric, out);
}

bool compareOp(double actual, const std::string& op, double target) {
    // A little slack on the boundary comparisons, so a target hit dead on
    // isn't failed by float rounding from the sim.
    const double eps = std::max(1e-9, std::abs(target) * 1e-6);
    if (op == ">=") return actual >= target - eps;
    if (op == "<=") return actual <= target + eps;
    if (op == "==") return std::abs(actual - target) <= std::max(eps, std::abs(target) * 0.01);
    if (op == ">")  return actual > target;
    if (op == "<")  return actual < target;
    return false;
}

} // namespace

bool loadExercise(Exercise& e, const std::string& path) {
    std::ifstream in(path);
    if (!in) return false;
    const std::string src((std::istreambuf_iterator<char>(in)),
                          std::istreambuf_iterator<char>());
    if (src.find("enginio2d-exercise") == std::string::npos) return false;

    Exercise fresh;
    std::string v;
    if (jsonValue(src, "title", v))        fresh.title = v;
    if (jsonValue(src, "instructions", v)) fresh.instructions = v;
    if (jsonValue(src, "startPreset", v))  fresh.startPreset = v;

    if (jsonValue(src, "lockedFields", v)) fresh.lockedFields = extractStringArray(v);

    if (jsonValue(src, "objectives", v)) {
        for (const std::string& objText : extractObjectArray(v)) {
            Objective o;
            std::string field;
            if (jsonValue(objText, "metric", field)) o.metric = field;
            if (jsonValue(objText, "op", field))     o.op = field;
            if (jsonValue(objText, "value", field))  o.value = std::atof(field.c_str());
            fresh.objectives.push_back(o);
        }
    }

    e = fresh;
    return true;
}

ExerciseResult evaluateExercise(const Exercise& e, const EngineDesign& current,
                                const EngineDesign& start, const DesignSummary& summary,
                                const Dyno& dyno) {
    ExerciseResult r;

    for (const std::string& field : e.lockedFields) {
        double a = 0.0, b = 0.0;
        if (designFieldValue(current, field, a) && designFieldValue(start, field, b)) {
            if (std::abs(a - b) > std::max(1e-9, std::abs(b) * 1e-6)) {
                r.violatedLocks.push_back(field);
                r.allLocksOk = false;
            }
        }
    }

    for (const Objective& o : e.objectives) {
        ObjectiveResult res;
        res.metric = o.metric;
        res.op     = o.op;
        res.target = o.value;
        metricValue(o.metric, current, summary, dyno, res.actual);
        res.met = compareOp(res.actual, o.op, o.value);
        r.objectives.push_back(res);
    }

    r.allPassed = r.allLocksOk;
    for (const ObjectiveResult& res : r.objectives)
        if (!res.met) r.allPassed = false;

    return r;
}

} // namespace sim
