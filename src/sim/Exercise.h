#pragma once
#include "sim/Dyno.h"
#include "sim/EngineDesign.h"

#include <string>
#include <vector>

// Graded assignments: a starting engine, a set of fields the student may not
// touch, and objectives checked against real dyno/design numbers rather than
// a free-form sandbox. Built for offline classroom use - there is no server,
// so grading happens locally and a report is exported for an instructor to
// collect (see Editor's ASSIGNMENTS panel).
namespace sim {

struct Objective {
    std::string metric;   // e.g. "peakTorqueNm", or any name designFieldValue() knows
    std::string op;       // ">=", "<=", "==", ">", "<"
    double      value = 0.0;
};

struct Exercise {
    std::string title;
    std::string instructions;
    std::string startPreset;             // name of an existing preset to start from
    std::vector<std::string> lockedFields;   // names from EngineDesign's field list
    std::vector<Objective> objectives;
};

// exercises/*.json, the same flat-JSON convention presets and designs use.
bool loadExercise(Exercise& e, const std::string& path);

struct ObjectiveResult {
    std::string metric, op;
    double actual = 0.0, target = 0.0;
    bool   met = false;
};

struct ExerciseResult {
    bool allLocksOk = true;
    std::vector<std::string> violatedLocks;   // field names the student changed
    std::vector<ObjectiveResult> objectives;
    bool allPassed = false;   // locks ok and every objective met
};

// `current` is the design as the student has it now; `start` is the snapshot
// taken when the exercise was loaded, for detecting locked-field changes.
// `dyno` must already hold a completed sweep (dyno.hasResult()) if any
// objective asks for a peak power/torque metric - the caller owns triggering
// and waiting on that sweep, since it runs asynchronously.
ExerciseResult evaluateExercise(const Exercise& e, const EngineDesign& current,
                                const EngineDesign& start, const DesignSummary& summary,
                                const Dyno& dyno);

} // namespace sim
