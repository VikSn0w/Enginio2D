#include "ui/Editor.h"

#include "ui/Strings.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cctype>
#include <ctime>
#include <filesystem>
#include <fstream>

namespace ui {
namespace {

constexpr float kPanelX = 20.0f, kPanelY = 14.0f, kPanelW = 1400.0f, kPanelH = 784.0f;
constexpr float kBodyY  = 112.0f, kBodyH = 654.0f;
constexpr float kTabX   = 38.0f, kTabW = 176.0f;
constexpr float kColA   = 244.0f, kColB = 584.0f, kColW = 312.0f;
const sf::FloatRect kBody({228.0f, kBodyY}, {700.0f, kBodyH});
const sf::FloatRect kSide({944.0f, kBodyY}, {456.0f, kBodyH});

const Str kTabIds[] = {Str::TabLayout, Str::TabBottomEnd, Str::TabHeadValves,
                       Str::TabFuelSpark, Str::TabOilFriction, Str::TabInduction,
                       Str::TabExhaust, Str::TabDrivetrain, Str::TabControls,
                       Str::TabAppearance};
constexpr int kTabCount = 10;
// Controls sit between the drivetrain and the appearance, because binding a
// clutch pedal belongs next to specifying the clutch and nowhere near choosing
// a colour scheme.
constexpr int kControlsTab = 8;

std::string fmt(const char* spec, double v) {
    char buf[96];
    std::snprintf(buf, sizeof(buf), spec, v);
    return buf;
}


std::string sanitise(const std::string& s) {
    std::string out;
    for (char c : s) {
        if (std::isalnum(static_cast<unsigned char>(c))) out.push_back(c);
        else if (c == ' ' || c == '-' || c == '.') out.push_back('-');
    }
    if (out.empty()) out = "engine";
    return out;
}

std::string timestamp() {
    const std::time_t t = std::time(nullptr);
    std::tm tm{};
#ifdef _WIN32
    localtime_s(&tm, &t);
#else
    localtime_r(&t, &tm);
#endif
    char buf[32];
    std::strftime(buf, sizeof(buf), "%Y%m%d-%H%M%S", &tm);
    return buf;
}

} // namespace

void Editor::status(const std::string& s, float seconds) {
    m_status = s;
    m_statusTimer = seconds;
}


// ---------------------------------------------------------------------------
void Editor::tab(Ui& ui, int index, const char* name, float x, float& y) {
    const bool active = m_tab == index;
    if (ui.button(name, x, y, kTabW, 34.0f, active)) m_tab = index;
    y += 38.0f;
}

EditorResult Editor::draw(Ui& ui, sim::EngineDesign& d, sim::Dyno& dyno,
                          input::Gamepad& pad, bool dirty, float dt) {
    EditorResult r;
    if (m_statusTimer > 0.0f) m_statusTimer -= dt;
    if (m_padSaveFlash > 0.0f) m_padSaveFlash -= dt;
    // Leaving the controls tab with a rebind still armed would swallow the next
    // button press somewhere else entirely.
    if (m_tab != kControlsTab && pad.learning()) pad.cancelLearn();

    const Palette& pal = ui.pal();
    const sim::DesignSummary sum = sim::summarise(d);

    // Scrim, so the running engine behind stays visible but does not compete.
    ui.rect(0.0f, 0.0f, 1440.0f, 812.0f, sf::Color(0, 0, 0, 175));
    ui.rect(kPanelX, kPanelY, kPanelW, kPanelH, pal.panel, pal.line, 1.0f);

    // ---- Title bar ---------------------------------------------------------
    ui.text(tr(Str::EngineEditor), 38.0f, 26.0f, 15, pal.accent);
    ui.column(200.0f, 22.0f, 330.0f);
    if (ui.textField(tr(Str::Name), d.name, 40)) r.changed = true;
    ui.column(556.0f, 26.0f, 150.0f);
    ui.toggle(tr(Str::LiveApply), liveApply);

    // Starting a sweep joins any run already in flight, which would stall the
    // interface for as long as that sweep had left to go.
    {
        const bool hasRef = !m_ref.empty();
        if (ui.button(hasRef ? tr(Str::ClearReference) : tr(Str::SetReference),
                      774.0f, 22.0f, 84.0f, 28.0f, hasRef)) {
            if (hasRef) {
                m_ref.clear();
            } else if (dyno.hasResult() && !dyno.running() && !dyno.hasMap()) {
                for (int i = 0; i < dyno.count(); ++i) m_ref.push_back(dyno.point(i));
                m_refLabel = dyno.label();
                m_refKw = dyno.peakPowerKw();
                m_refNm = dyno.peakTorqueNm();
                status(tr(Str::ReferenceKept) + m_refLabel);
            } else {
                status(tr(Str::RunDynoFirst));
            }
        }
    }
    if (ui.button(tr(Str::PartLoad), 866.0f, 22.0f, 84.0f, 28.0f, dyno.running()) &&
        !dyno.running()) {
        dyno.startMap(sim::paramsFromDesign(d));
        dyno.setLabel(d.name);
        status(tr(Str::PartLoadMapStarted));
    }
    if (ui.button(tr(Str::DynoPull), 958.0f, 22.0f, 84.0f, 28.0f, dyno.running()) &&
        !dyno.running()) {
        dyno.start(sim::paramsFromDesign(d));
        dyno.setLabel(d.name);
        status(tr(Str::DynoSweepStarted));
    }
    if (ui.button(tr(Str::Files), 1050.0f, 22.0f, 74.0f, 28.0f, m_files.visible())) {
        if (m_files.visible()) {
            m_files.close();
        } else {
            m_filesForExercise = false;
            m_files.open("designs", sanitise(d.name) + ".json");
        }
    }
    if (ui.button(tr(Str::Apply), 1132.0f, 22.0f, 96.0f, 28.0f, dirty)) r.apply = true;
    if (ui.button(tr(Str::Revert), 1236.0f, 22.0f, 86.0f, 28.0f)) r.revert = true;
    if (ui.button(tr(Str::Close), 1330.0f, 22.0f, 74.0f, 28.0f)) visible = false;

    // ---- Which engine is on the bench --------------------------------------
    // The preset dropdown used to live here. It was a second way of opening the
    // same files the browser opens, kept in a different order and needing its
    // own list, so all that is left is the one thing it was really telling you:
    // which engine this is.
    ui.text(tr(Str::Engine), 38.0f, 66.0f, 12, pal.dim);
    ui.text(d.name, 38.0f, 82.0f, 20, pal.text);
    if (ui.button(tr(Str::Presets), 600.0f, 70.0f, 100.0f, 26.0f)) {
        m_filesForExercise = false;
        m_files.open("presets", sanitise(d.name) + ".json");
    }
    if (ui.button(tr(Str::Designs), 708.0f, 70.0f, 100.0f, 26.0f)) {
        m_filesForExercise = false;
        m_files.open("designs", sanitise(d.name) + ".json");
    }
    if (ui.button(tr(Str::Assignments), 816.0f, 70.0f, 108.0f, 26.0f)) {
        m_filesForExercise = true;
        m_files.open("exercises", "");
    }
    if (m_hasExercise) {
        // A loaded exercise stays reachable without reopening the file
        // browser: this reopens the same overlay assignmentPanel() draws.
        const sf::Color badgeTint = !m_exerciseChecked ? sf::Color::Transparent
                                    : m_exerciseResult.allPassed ? pal.good : pal.alert;
        if (ui.button(m_exercise.title, 930.0f, 70.0f, 220.0f, 26.0f,
                      m_showAssignmentPanel, badgeTint))
            m_showAssignmentPanel = !m_showAssignmentPanel;
    }
    ui.text(sim::presetsAreFiles() ? tr(Str::PresetsAreFiles) : tr(Str::PresetsCompiledIn),
            m_hasExercise ? 1160.0f : 934.0f, 76.0f, 12, pal.dim);

    // ---- Tab rail ----------------------------------------------------------
    float ty = kBodyY;
    for (int i = 0; i < kTabCount; ++i) tab(ui, i, tr(kTabIds[i]), kTabX, ty);

    ui.rect(kTabX, ty + 12.0f, kTabW, 1.0f, pal.line);
    ui.text(tr(Str::Specification), kTabX, ty + 26.0f, 11, pal.dim);
    ui.text(fmt("%.2f litre", sum.displacementL), kTabX, ty + 44.0f, 18, pal.text);
    ui.text(std::string(sim::layoutNames()[d.layout]) + "-" +
            std::to_string(d.cylinders), kTabX, ty + 70.0f, 13, pal.dim);
    ui.text(std::string(sim::fuelNames()[d.fuel]), kTabX, ty + 90.0f, 13, pal.dim);
    if (dirty)
        ui.text(tr(Str::EditsNotApplied), kTabX, ty + 116.0f, 12, pal.alert);

    // ---- Body --------------------------------------------------------------
    ui.rect(kBody.position.x, kBody.position.y, kBody.size.x, kBody.size.y,
            pal.bg, pal.line, 1.0f);
    const int t = std::clamp(m_tab, 0, kTabCount - 1);
    ui.beginScroll(kBody, m_scroll[t], m_contentH[t]);
    body(ui, d, r, sum, dyno, pad);
    ui.endScroll();

    // ---- Sidebar -----------------------------------------------------------
    ui.rect(kSide.position.x, kSide.position.y, kSide.size.x, kSide.size.y,
            pal.bg, pal.line, 1.0f);
    sidebar(ui, d, sum, dyno);

    // ---- Assignment panel ---------------------------------------------------
    assignmentPanel(ui, d, sum, dyno);

    // ---- File browser ------------------------------------------------------
    // Drawn last so it sits over everything, which is what makes it modal
    // enough: the controls beneath it are still there but nobody can reach past
    // the dimmed backdrop to hit them by accident.
    if (m_files.visible()) {
        const FileBrowser::Result fr = m_files.draw(ui, 360.0f, 120.0f, 700.0f, 520.0f);
        if (fr.action == FileBrowser::Action::Open) {
            if (m_filesForExercise) {
                sim::Exercise ex;
                if (sim::loadExercise(ex, fr.path)) {
                    // The exercise names its starting preset rather than
                    // embedding a full design, so the same preset can be
                    // reused across exercises without duplicating it.
                    for (int i = 0; i < sim::presetCount(); ++i) {
                        if (ex.startPreset == sim::presetName(i)) { d = sim::preset(i); break; }
                    }
                    m_exercise = ex;
                    m_exerciseStart = d;
                    m_hasExercise = true;
                    m_exerciseChecked = false;
                    r.changed = true;
                    r.apply = true;
                    status(tr(Str::Opened) + fr.path);
                } else {
                    status(tr(Str::CouldNotRead) + fr.path);
                }
            } else if (sim::loadDesign(d, fr.path)) {
                r.changed = true;
                r.apply = true;
                status(tr(Str::Opened) + fr.path);
            } else {
                status(tr(Str::CouldNotRead) + fr.path);
            }
        } else if (fr.action == FileBrowser::Action::Save) {
            if (sim::saveDesign(d, fr.path)) status(tr(Str::Saved) + fr.path);
            else status(tr(Str::CouldNotWrite) + fr.path);
        }
    }

    // ---- Status ------------------------------------------------------------
    if (m_statusTimer > 0.0f) ui.text(m_status, 38.0f, 772.0f, 12, pal.good);
    else ui.text(tr(Str::DragSliderHint), 38.0f, 772.0f, 12, pal.dim);

    if (r.changed) sim::clampDesign(d);
    return r;
}

// ---------------------------------------------------------------------------
void Editor::body(Ui& ui, sim::EngineDesign& d, EditorResult& r,
                  const sim::DesignSummary& sum, const sim::Dyno& dyno,
                  input::Gamepad& pad) {
    const Palette& pal = ui.pal();
    const float top = kBodyY + 6.0f;
    auto touch = [&](bool c) { if (c) r.changed = true; };
    float endA = top, endB = top;

    switch (m_tab) {
    case 0: {   // ---------------------------------------------- LAYOUT
        ui.column(kColA, top, kColW);
        ui.heading(tr(Str::Arrangement));
        touch(ui.choice(tr(Str::CylinderLayout), d.layout, sim::layoutNames(),
                        static_cast<int>(sim::Layout::Count)));
        touch(ui.sliderInt(tr(Str::Cylinders), d.cylinders, 1, 16, ""));
        if (d.layout == static_cast<int>(sim::Layout::Vee) ||
            d.layout == static_cast<int>(sim::Layout::W))
            touch(ui.slider(tr(Str::BankAngle), d.bankAngle, 10.0, 120.0, "%.0f deg", 5.0));
        else
            ui.readout(tr(Str::BankAngle), fmt("%.0f deg", d.bankAngle), pal.dim);
        touch(ui.choice(tr(Str::Crank), d.crankType, sim::crankNames(),
                        static_cast<int>(sim::CrankType::Count)));
        ui.note(tr(Str::NoteCrossplane));
        ui.note(tr(Str::NoteOddFire));

        ui.heading(tr(Str::WhatThatGives));
        ui.readout(tr(Str::Banks), std::to_string(sum.banks));
        ui.readout(tr(Str::MeanFiringInterval), fmt("%.0f deg", sum.firingInterval));
        std::string fo;
        for (std::size_t i = 0; i < sum.firingOrder.size(); ++i)
            fo += (i ? "-" : "") + std::to_string(sum.firingOrder[i]);
        ui.readout(tr(Str::FiringOrder), fo, pal.accent);
        endA = ui.cursorY();

        ui.column(kColB, top, kColW);
        ui.heading(tr(Str::WhenEachCylinderFires));
        firingChart(ui, sum, kColB, ui.cursorY(), kColW, 190.0f);
        ui.skip(200.0f);
        ui.note(tr(Str::NoteBarsColoured));
        ui.note(tr(Str::NoteUnevenSpacing));
        endB = ui.cursorY();
        break;
    }
    case 1: {   // ---------------------------------------------- BOTTOM END
        ui.column(kColA, top, kColW);
        ui.heading(tr(Str::Cylinder));
        touch(ui.slider(tr(Str::Bore), d.bore, 40.0, 145.0, "%.1f mm", 0.5));
        touch(ui.slider(tr(Str::Stroke), d.stroke, 30.0, 145.0, "%.1f mm", 0.5));
        touch(ui.slider(tr(Str::RodRatio), d.rodRatio, 1.20, 2.40, "%.2f", 0.01));
        touch(ui.slider(tr(Str::CompressionRatio), d.compression, 5.0, 26.0, "%.2f : 1", 0.1));
        ui.note(tr(Str::NoteShortStroke));
        endA = ui.cursorY();

        ui.column(kColB, top, kColW);
        ui.heading(tr(Str::MovingMass));
        touch(ui.slider(tr(Str::ReciprocatingMass), d.recipMass, 0.08, 3.00, "%.2f kg", 0.01));
        touch(ui.slider(tr(Str::FlywheelInertia), d.flywheel, 0.03, 1.20, "%.3f kg m2", 0.005));
        ui.heading(tr(Str::Result));
        ui.readout(tr(Str::Displacement), fmt("%.3f litre", sum.displacementL), pal.accent);
        ui.readout(tr(Str::PerCylinder), fmt("%.0f cc", sum.displacementL * 1000.0 / d.cylinders));
        ui.readout(tr(Str::BoreOverStroke), fmt("%.2f", sum.boreStroke),
                   sum.boreStroke >= 1.0 ? pal.good : pal.text);
        ui.readout(tr(Str::RodLength), fmt("%.1f mm", sum.rodLengthMm));
        const double sp = 2.0 * d.stroke * 1e-3 * d.redline / 60.0;
        ui.readout(tr(Str::PistonSpeedAtRedline), fmt("%.1f m/s", sp),
                   sp > 25.0 ? pal.alert : (sp > 21.0 ? pal.accent : pal.good));
        ui.note(sp > 25.0 ? tr(Str::NoteAbove25)
                          : tr(Str::NoteProductionEngines));
        endB = ui.cursorY();
        break;
    }
    case 2: {   // ---------------------------------------------- HEAD & VALVES
        ui.column(kColA, top, kColW);
        ui.heading(tr(Str::Valvetrain));
        touch(ui.choice(tr(Str::Type), d.valvetrain, sim::valvetrainNames(),
                        static_cast<int>(sim::Valvetrain::Count)));
        touch(ui.choice(tr(Str::ValveMaterial), d.valveMaterial, sim::valveMetalNames(),
                        static_cast<int>(sim::ValveMetal::Count)));
        touch(ui.sliderInt(tr(Str::IntakeValves), d.intakeValves, 1, 3, " per cyl"));
        touch(ui.sliderInt(tr(Str::ExhaustValves), d.exhaustValves, 1, 3, " per cyl"));
        const double vmax = sim::maxValveFraction(d.intakeValves, d.exhaustValves);
        touch(ui.slider(tr(Str::IntakeValveSize), d.intakeValveFrac, 0.15, vmax,
                        "%.3f x bore", 0.005));
        touch(ui.slider(tr(Str::ExhaustValveSize), d.exhaustValveFrac, 0.13, vmax,
                        "%.3f x bore", 0.005));
        touch(ui.slider(tr(Str::LiftRatio), d.liftRatio, 0.10, 0.42, "%.3f x dia", 0.005));
        ui.note(fmt(tr(Str::NoteMoreValves), vmax));
        touch(ui.choice(tr(Str::PortWork), d.portWork, sim::portNames(),
                        static_cast<int>(sim::PortWork::Count)));
        endA = ui.cursorY();

        ui.column(kColB, top, kColW);
        ui.heading(tr(Str::Camshaft));
        touch(ui.choice(tr(Str::Profile), d.camProfile, sim::camNames(),
                        static_cast<int>(sim::CamGrind::Count)));
        touch(ui.slider(tr(Str::IntakeDuration), d.intakeDuration, 140.0, 330.0, "%.0f deg", 2.0));
        touch(ui.slider(tr(Str::IntakeCentreline), d.intakeCentre, 80.0, 135.0,
                        "%.1f deg ATDC", 0.5));
        touch(ui.slider(tr(Str::ExhaustDuration), d.exhaustDuration, 140.0, 330.0, "%.0f deg", 2.0));
        touch(ui.slider(tr(Str::ExhaustCentreline), d.exhaustCentre, 80.0, 135.0,
                        "%.1f deg BTDC", 0.5));
        touch(ui.toggle(tr(Str::VariableCamTiming), d.vvt));
        if (d.vvt) {
            touch(ui.slider(tr(Str::PhaserRange), d.vvtRange, 0.0, 45.0, "%.0f deg", 1.0));
            touch(ui.choice(tr(Str::PhaserLock), d.vvtLock, sim::phaserLockNames(), 3));
        }

        ui.heading(tr(Str::Result));
        ui.readout(tr(Str::ValveHeads), fmt("%.1f", sum.intakeValveMm) +
                                  fmt(" / %.1f mm", sum.exhaustValveMm));
        ui.readout(tr(Str::MaxLift), fmt("%.2f", sum.intakeLiftMm) +
                               fmt(" / %.2f mm", sum.exhaustLiftMm));
        ui.readout(tr(Str::LobeSeparation), fmt("%.1f deg", sum.lsa));
        ui.readout(tr(Str::Overlap), fmt("%.1f deg", sum.overlap),
                   sum.overlap > 60.0 ? pal.accent : pal.text);
        ui.readout(tr(Str::IvoIvc), fmt("%.0f BTDC", sum.ivo) + fmt(" / %.0f ABDC", sum.ivc));
        ui.readout(tr(Str::EvoEvc), fmt("%.0f BBDC", sum.evo) + fmt(" / %.0f ATDC", sum.evc));
        ui.readout(tr(Str::ValveFloat), fmt("%.0f rpm", sum.valveFloatRpm),
                   sum.valveFloatRpm < d.redline ? pal.alert : pal.good);
        if (sum.valveFloatRpm < d.redline)
            ui.note(tr(Str::NoteValvesStopFollowing));
        endB = ui.cursorY();
        break;
    }
    case 3: {   // ---------------------------------------------- FUEL & SPARK
        ui.column(kColA, top, kColW);
        ui.heading(tr(Str::Fuel));
        touch(ui.choice(tr(Str::System), d.fuelSystem, sim::fuelSystemNames(),
                        static_cast<int>(sim::FuelSystem::Count)));
        touch(ui.choice(tr(Str::Type), d.fuel, sim::fuelNames(),
                        static_cast<int>(sim::FuelKind::Count)));
        ui.readout(tr(Str::StoichiometricAfr), fmt("%.2f : 1", sum.stoichAfr));
        ui.readout(tr(Str::Energy), fmt("%.1f MJ/kg", sum.fuelLhvMJ));
        const bool ci = d.fuel == static_cast<int>(sim::FuelKind::Diesel);
        if (ci) {
            ui.note(tr(Str::NoteCompressionIgnition));
            ui.note(tr(Str::NotePedalMeters));
        }
        ui.heading(tr(Str::Mixture));
        touch(ui.slider(tr(Str::LambdaLightLoad), d.lambdaCruise, 0.65, 1.60, "%.2f", 0.01));
        touch(ui.slider(tr(Str::LambdaFullLoad), d.lambdaPower, 0.60, 1.40, "%.2f", 0.01));
        ui.readout(tr(Str::AfrLightFull), fmt("%.1f", d.lambdaCruise * sum.stoichAfr) +
                                       fmt(" / %.1f : 1", d.lambdaPower * sum.stoichAfr));
        ui.note(tr(Str::NoteBelow1));
        ui.note(tr(Str::NoteEnrichment));
        endA = ui.cursorY();

        ui.column(kColB, top, kColW);
        ui.heading(ci ? tr(Str::Injection) : tr(Str::Ignition));
        touch(ui.slider(ci ? tr(Str::InjectionAtIdle) : tr(Str::AdvanceAtIdle),
                        d.sparkIdle, -5.0, 50.0, "%.1f deg BTDC", 0.5));
        touch(ui.slider(ci ? tr(Str::InjectionAtSpeed) : tr(Str::AdvanceAtSpeed),
                        d.sparkPeak, -5.0, 60.0, "%.1f deg BTDC", 0.5));
        touch(ui.slider(tr(Str::ExtraOnLightLoad), d.sparkPartLoad, 0.0, 30.0, "%.1f deg", 0.5));
        touch(ui.slider(tr(Str::BurnDuration), d.burnDuration, 15.0, 120.0, "%.0f deg", 1.0));
        touch(ui.slider(tr(Str::IgnitionDelay), d.ignitionDelay, 0.0, 30.0, "%.1f deg", 0.5));
        touch(ui.slider(tr(Str::CombustionEfficiency), d.combustionEff, 0.60, 1.00, "%.2f", 0.01));
        if (!ci) {
            touch(ui.toggle(tr(Str::KnockControl), d.knockControl));
            ui.note(d.knockControl ? tr(Str::NoteEcuPulls)
                                   : tr(Str::NoteNoKnockSensor));
        }
        ui.heading(tr(Str::Limits));
        touch(ui.slider(tr(Str::Redline), d.redline, 1500.0, 22000.0, "%.0f rpm", 100.0));
        touch(ui.slider(tr(Str::IdleSpeed), d.idleRpm, 350.0, 3000.0, "%.0f rpm", 25.0));
        endB = ui.cursorY();
        break;
    }
    case 4: {   // ------------------------------------ COOLING, OIL & FRICTION
        ui.column(kColA, top, kColW);
        ui.heading(tr(Str::Cooling));
        touch(ui.choice(tr(Str::System), d.cooling, sim::coolingNames(),
                        static_cast<int>(sim::Cooling::Count)));
        ui.note(tr(Str::NoteAirCooling));
        ui.note(tr(Str::NoteCostsChargeDensity));
        ui.heading(tr(Str::Oil));
        touch(ui.choice(tr(Str::Grade), d.oilGrade, sim::oilNames(),
                        static_cast<int>(sim::OilGrade::Count)));
        touch(ui.slider(tr(Str::RunningTemperature), d.oilTempTarget, 60.0, 150.0, "%.0f C", 1.0));
        touch(ui.slider(tr(Str::TemperatureAtStart), d.oilStartTemp, -30.0, 120.0, "%.0f C", 1.0));
        ui.note(tr(Str::NoteThickOil));
        ui.note(tr(Str::NoteThinOil));
        ui.note(tr(Str::NoteStartCold));
        endA = ui.cursorY();

        ui.column(kColB, top, kColW);
        ui.heading(tr(Str::MechanicalLosses));
        touch(ui.slider(tr(Str::FrictionScale), d.frictionScale, 0.40, 2.50, "%.2f x", 0.05));
        touch(ui.slider(tr(Str::AccessoryDrag), d.accessoryLoad, 0.0, 60.0, "%.1f N m", 0.5));
        ui.note(tr(Str::NoteAlternator));
        ui.heading(tr(Str::ValvetrainDrag));
        ui.readout(tr(Str::From), sim::valvetrainNames()[d.valvetrain], pal.text);
        ui.note(tr(Str::NotePushrodHead));
        ui.note(tr(Str::NoteDesmoDrags));
        endB = ui.cursorY();
        break;
    }
    case 5: {   // ---------------------------------------------- INDUCTION
        ui.column(kColA, top, kColW);
        ui.heading(tr(Str::Manifold));
        touch(ui.slider(tr(Str::ThrottleBore), d.throttleBore, 20.0, 140.0, "%.0f mm", 1.0));
        touch(ui.slider(tr(Str::PlenumVolume), d.plenumVolume, 0.15, 20.0, "%.2f litre", 0.05));
        touch(ui.slider(tr(Str::RunnerLength), d.runnerLength, 60.0, 900.0, "%.0f mm", 5.0));
        touch(ui.slider(tr(Str::RunnerDiameter), d.runnerDia, 15.0, 90.0, "%.1f mm", 0.5));
        ui.readout(tr(Str::WaveReturnsAfter), fmt("%.2f ms", sum.intakeEchoMs) +
                                         fmt(", %.0f deg at redline", sum.intakeEchoDeg),
                   pal.accent);
        ui.note(tr(Str::NoteRunnerHelps));
        ui.note(tr(Str::NoteInletDuration));
        ui.note(tr(Str::NoteLongFills));
        endA = ui.cursorY();

        ui.column(kColB, top, kColW);
        ui.heading(tr(Str::ForcedInduction));
        touch(ui.choice(tr(Str::Type), d.charger, sim::chargerNames(),
                        static_cast<int>(sim::ChargerKind::Count)));
        if (d.charger != static_cast<int>(sim::ChargerKind::None)) {
            touch(ui.slider(tr(Str::Boost), d.boost, 0.05, 4.0, "%.2f bar", 0.05));
            touch(ui.slider(tr(Str::OnSongFrom), d.spoolRpm, 800.0, 9000.0, "%.0f rpm", 100.0));
            if (d.charger == static_cast<int>(sim::ChargerKind::Turbo))
                touch(ui.slider(tr(Str::SpoolTime), d.turboLag, 0.05, 4.0, "%.2f s", 0.05));
            touch(ui.slider(tr(Str::Intercooler), d.intercooler, 0.0, 0.95, "%.2f", 0.05));
            ui.note(d.charger == static_cast<int>(sim::ChargerKind::Turbo)
                    ? tr(Str::NoteTurbineFree)
                    : tr(Str::NoteBlowerInstant));
            if (d.boost > 1.0 && d.compression > 11.0)
                ui.note(tr(Str::NoteBoostDetonate));
        } else {
            ui.note(tr(Str::NoteNaturallyAspirated1));
            ui.note(tr(Str::NoteNaturallyAspirated2));
        }
        endB = ui.cursorY();
        break;
    }
    case 6: {   // ---------------------------------------------- EXHAUST
        ui.column(kColA, top, kColW);
        ui.heading(tr(Str::Header));
        touch(ui.choice(tr(Str::Style), d.header, sim::headerNames(),
                        static_cast<int>(sim::HeaderStyle::Count)));
        touch(ui.slider(tr(Str::PrimaryLength), d.primaryLength, 80.0, 1200.0, "%.0f mm", 10.0));
        touch(ui.slider(tr(Str::PrimaryDiameter), d.primaryDia, 15.0, 90.0, "%.1f mm", 0.5));
        touch(ui.slider(tr(Str::CollectorVolume), d.collectorVol, 0.2, 25.0, "%.2f litre", 0.1));
        ui.readout(tr(Str::WaveReturnsAfter), fmt("%.2f ms", sum.exhaustEchoMs) +
                                         fmt(", %.0f deg at redline", sum.exhaustEchoDeg),
                   pal.accent);
        ui.note(tr(Str::NotePrimaryScavenges));
        ui.note(fmt(tr(Str::NoteOverlapHere), sum.overlap));
        endA = ui.cursorY();

        ui.column(kColB, top, kColW);
        ui.heading(tr(Str::Silencing));
        touch(ui.choice(tr(Str::Muffler), d.muffler, sim::mufflerNames(),
                        static_cast<int>(sim::MufflerKind::Count)));
        ui.note(tr(Str::NoteMufflerRestricts));
        ui.note(tr(Str::NoteMufflerRestricts2));
        ui.heading(tr(Str::HowThisIsHeard));
        ui.note(tr(Str::NoteEachCylinder));
        ui.note(tr(Str::NoteSummedPerBank));
        ui.note(tr(Str::NoteHeaderAudible));
        endB = ui.cursorY();
        break;
    }
    case 7: {   // ---------------------------------------------- DRIVETRAIN
        ui.column(kColA, top, kColW);
        ui.heading(tr(Str::Gearbox));
        touch(ui.sliderInt(tr(Str::Gears), d.gearCount, 1, 8, ""));
        for (int i = 0; i < d.gearCount; ++i) {
            const std::string label = std::string(tr(Str::GearWord)) + " " + std::to_string(i + 1);
            touch(ui.slider(label, d.gears[static_cast<std::size_t>(i)], 0.30, 6.50,
                            "%.3f : 1", 0.01));
        }
        touch(ui.slider(tr(Str::FinalDrive), d.finalDrive, 1.50, 7.00, "%.2f : 1", 0.05));
        touch(ui.toggle(tr(Str::ReverseGear), d.reverseGear));
        endA = ui.cursorY();

        ui.column(kColB, top, kColW);
        ui.heading(tr(Str::Vehicle));
        touch(ui.slider(tr(Str::Mass), d.vehicleMass, 120.0, 8000.0, "%.0f kg", 10.0));
        touch(ui.slider(tr(Str::DragAreaLabel), d.dragArea, 0.10, 3.00, "%.2f m2", 0.01));
        touch(ui.slider(tr(Str::WheelRadius), d.wheelRadius, 0.15, 0.75, "%.3f m", 0.005));
        touch(ui.slider(tr(Str::TyreGrip), d.tyreGrip, 0.30, 2.20, "%.2f", 0.01));
        touch(ui.slider(tr(Str::WeightOnDrivenWheels), d.driveShare, 0.15, 1.00, "%.0f %%", 0.01));
        touch(ui.toggle(tr(Str::RearWheelDrive), d.driveRear));
        touch(ui.toggle(tr(Str::WheelieControl), d.wheelieControl));
        touch(ui.slider(tr(Str::CgHeightWheelbase), d.cgHeightRatio, 0.0, 0.60, "%.2f", 0.01));
        ui.note(tr(Str::NoteHowMuchWeight));
        ui.note(tr(Str::NoteZeroDisables));
        touch(ui.slider(tr(Str::WheelInertia), d.wheelInertia, 0.15, 30.0, "%.2f kg m2", 0.05));
        touch(ui.slider(tr(Str::TransmissionEfficiency), d.transmissionEff, 0.60, 1.00, "%.0f %%", 0.01));
        touch(ui.slider(tr(Str::BrakeTorque), d.brakeTorque, 200.0, 12000.0, "%.0f N m", 50.0));

        ui.heading(tr(Str::Clutch));
        touch(ui.slider(tr(Str::ClutchCapacity), d.clutchCapacity, 40.0, 3000.0, "%.0f N m", 10.0));
        touch(ui.slider(tr(Str::FullyHomeBelow), d.clutchFreePlay, 0.0, 0.80, "%.2f pedal", 0.01));
        touch(ui.slider(tr(Str::LetsGoAbove), d.clutchBite, 0.10, 0.95, "%.2f pedal", 0.01));
        ui.note(tr(Str::NoteTravelBetween));
        ui.note(tr(Str::NoteWiderBand));
        ui.readout(tr(Str::WillShiftAbove),
                   fmt("%.2f pedal", std::clamp(d.clutchBite * 0.9, 0.15, 0.9)));
        ui.heading(tr(Str::AtTheLimiter));
        for (int i = 0; i < d.gearCount; ++i) {
            const double ratio = d.gears[static_cast<std::size_t>(i)] * d.finalDrive;
            const double kph = d.redline * 2.0 * 3.14159265 / 60.0 * d.wheelRadius /
                               std::max(ratio, 1e-6) * 3.6;
            ui.readout(std::string(tr(Str::GearWord)) + " " + std::to_string(i + 1),
                      fmt("%.0f km/h", kph));
        }
        // A gear can be as tall as you like; what the car will actually do is
        // set by power against drag. Without this the top-gear figure reads as
        // a top speed, which it is not.
        {
            const double kw = dyno.peakPowerKw();
            double v = 0.0;
            if (kw > 1.0) {
                // Solve P*eta = 0.5 rho Cd A v^3 + Crr m g v by bisection.
                double lo = 1.0, hi = 200.0;
                for (int it = 0; it < 60; ++it) {
                    v = 0.5 * (lo + hi);
                    const double need = 0.5 * 1.2 * d.dragArea * v * v * v +
                                        0.013 * d.vehicleMass * 9.81 * v;
                    (need > kw * 1000.0 * 0.85 ? hi : lo) = v;
                }
            }
            ui.readout(tr(Str::TopSpeedDragLimited),
                       kw > 1.0 ? fmt("%.0f km/h", v * 3.6)
                                : std::string(tr(Str::RunTheDyno)), pal.accent);
            ui.note(tr(Str::NoteTallerTopGear));
            ui.note(tr(Str::NoteMoreSpeed));
        }
        endB = ui.cursorY();
        break;
    }
    case kControlsTab: {   // ------------------------------------------ CONTROLS
        controlsTab(ui, pad, top);
        endA = ui.cursorY();
        endB = top;
        break;
    }
    default: {  // ---------------------------------------------- APPEARANCE
        ui.column(kColA, top, kColW);
        ui.heading(tr(Str::Interface));
        ui.choice(tr(Str::Theme), d.theme, sim::themeNames(),
                  static_cast<int>(sim::ThemeKind::Count));
        ui.slider(tr(Str::AccentHue), d.accentHue, 0.0, 360.0, "%.0f deg", 1.0);
        ui.rect(kColA, ui.cursorY(), kColW, 14.0f, hsl(d.accentHue, 0.90, 0.590));
        ui.skip(24.0f);
        ui.slider(tr(Str::BlockShade), d.blockShade, 5.0, 90.0, "%.0f %%", 1.0);
        ui.rect(kColA, ui.cursorY(), kColW, 14.0f,
                hsl(220.0, 0.10, std::clamp(d.blockShade * 0.005, 0.03, 0.45)));
        ui.skip(24.0f);
        // Not part of the design: which language the interface itself reads
        // in is a per-person preference, saved to settings.json rather than
        // into whatever engine happens to be open.
        const char* const kLangNames[] = {tr(Str::LanguageEnglish), tr(Str::LanguageItalian)};
        if (ui.choice(tr(Str::Language), languageIndex, kLangNames, 2)) {
            setLanguage(languageIndex == 1 ? Lang::Italian : Lang::English);
            wantsSaveSettings = true;
        }
        endA = ui.cursorY();

        ui.column(kColB, top, kColW);
        ui.heading(tr(Str::EngineFinish));
        ui.slider(tr(Str::CamCoverHue), d.coverHue, 0.0, 360.0, "%.0f deg", 1.0);
        ui.slider(tr(Str::CamCoverSaturation), d.coverSat, 0.0, 100.0, "%.0f %%", 1.0);
        ui.rect(kColB, ui.cursorY(), kColW, 20.0f, hsl(d.coverHue, d.coverSat * 0.01, 0.42));
        ui.skip(30.0f);
        ui.heading(tr(Str::Views));
        ui.toggle(tr(Str::CylinderCutaway), d.showCutaway);
        ui.toggle(tr(Str::EngineFromAbove), d.showTopView);
        ui.note(tr(Str::NoteAppearanceApplies));
        endB = ui.cursorY();
        break;
    }
    }

    m_contentH[std::clamp(m_tab, 0, kTabCount - 1)] =
        std::max(endA, endB) - kBodyY + 24.0f;
}

// ---------------------------------------------------------------------------
// Controls.
//
// Nothing here can be assumed. SFML hands over numbered axes and buttons with
// no indication of what they are, and the same physical trigger is a different
// axis on a different pad - so the only honest interface is one that shows what
// the device is actually reporting and lets each function be pointed at the
// right control by moving it.
// ---------------------------------------------------------------------------
void Editor::controlsTab(Ui& ui, input::Gamepad& pad, float top) {
    const Palette& pal = ui.pal();

    ui.column(kColA, top, 640.0f);
    ui.heading(tr(Str::Device));

    // Every device that is plugged in, so the one being driven with is a
    // choice rather than whichever slot Windows happened to hand out first.
    const std::vector<input::Gamepad::DeviceInfo> devs = input::Gamepad::devices();
    if (devs.empty()) {
        ui.readout(tr(Str::Connected), tr(Str::NothingPluggedIn), pal.dim);
        ui.note(tr(Str::NoteKeyboardDrives));
        ui.note(tr(Str::NoteWThrottle));
    } else {
        const float x = ui.columnX();
        const float w = ui.columnW();
        for (const input::Gamepad::DeviceInfo& d : devs) {
            const float y = ui.cursorY();
            const bool active = pad.connected() && d.index == pad.device();
            if (ui.button(active ? tr(Str::Driving) : tr(Str::UseThis), x, y, 92.0f, 24.0f, active) &&
                !active) {
                pad.selectDevice(d.index);
                // Written out straight away: choosing a device is a decision
                // about this machine, and having it revert to whatever was on
                // slot 0 at the next launch is the whole problem being fixed.
                const bool wrote = input::saveBindings(pad.bindings(),
                                                       input::bindingsPath());
                padLoaded = wrote;
                m_padSaveFlash = wrote ? 2.5f : 0.0f;
                status(tr(Str::NowDrivingWith) +
                       (d.name.empty() ? tr(Str::Pad) + std::to_string(d.index + 1) : d.name) +
                       (wrote ? tr(Str::SavedDash) : tr(Str::CouldNotSaveControls)));
            }
            ui.text(d.name.empty() ? tr(Str::Pad) + std::to_string(d.index + 1) : d.name,
                    x + 102.0f, y + 4.0f, 13, active ? pal.text : pal.dim);
            ui.right(std::to_string(d.axes) + tr(Str::AxesSuffix) + std::to_string(d.buttons) +
                     tr(Str::ButtonsSuffix), x + w, y + 5.0f, 12, pal.dim);
            ui.skip(28.0f);
        }
        ui.skip(4.0f);
        ui.note(tr(Str::NoteSwitchingRebuilds));
        ui.note(tr(Str::NoteAxisOnThrottle));
        ui.readout(tr(Str::Bindings), padLoaded ? tr(Str::LoadedFromControls)
                                         : tr(Str::GuessedFromDevice), pal.dim);
    }

    // ---- Bindings -----------------------------------------------------------
    ui.heading(tr(Str::Bindings));
    ui.note(tr(Str::NoteRebind));
    const float x = ui.columnX();
    const float w = ui.columnW();
    for (int i = 0; i < input::kControlCount; ++i) {
        const auto c = static_cast<input::Control>(i);
        const float y = ui.cursorY();
        const bool learning = pad.learning() && pad.learnTarget() == c;

        ui.text(input::controlName(c), x, y + 7.0f, 13, pal.text);

        // What the binding reads right now, as a bar for the pedals and a lamp
        // for the switches. Watching it move is the only way to be sure the
        // right thing got bound.
        const float v = pad.value(c);
        const float barX = x + 150.0f, barW = 120.0f;
        if (input::controlIsAxis(c)) {
            ui.rect(barX, y + 8.0f, barW, 12.0f, pal.grid);
            ui.rect(barX, y + 8.0f, barW * std::clamp(v, 0.0f, 1.0f), 12.0f,
                    c == input::Control::Throttle ? pal.good
                    : c == input::Control::Brake  ? pal.exhaust : pal.intake);
        } else {
            ui.rect(barX, y + 8.0f, 26.0f, 12.0f, v > 0.5f ? pal.accent : pal.grid);
        }

        ui.text(learning ? tr(Str::MoveItNow) : pad.bindings()[c].label(),
                barX + barW + 14.0f, y + 7.0f, 12,
                learning ? pal.accent : (pad.bindings()[c].bound() ? pal.dim : pal.alert));

        if (ui.button(learning ? tr(Str::Cancel) : tr(Str::Rebind), x + w - 158.0f, y + 2.0f,
                      86.0f, 24.0f, learning)) {
            if (learning) pad.cancelLearn();
            else          pad.beginLearn(c);
        }
        if (ui.button(tr(Str::Clear), x + w - 66.0f, y + 2.0f, 66.0f, 24.0f))
            pad.clearBinding(c);
        ui.skip(32.0f);
    }

    // ---- Feel ---------------------------------------------------------------
    ui.column(kColA, ui.cursorY() + 14.0f, kColW);
    ui.heading(tr(Str::Feel));
    {
        // The sliders edit doubles, the bindings hold floats, so the value has
        // to be copied out and back. That puts the edited variable on the
        // stack, which cannot be the control's identity - so each one is given
        // the address of the field it really belongs to.
        double dz = pad.bindings().deadzone;
        if (ui.slider(tr(Str::DeadZone), dz, 0.0, 0.40, "%.2f", 0.01, &pad.bindings().deadzone))
            pad.bindings().deadzone = static_cast<float>(dz);
        double g = pad.bindings().clutchGamma;
        if (ui.slider(tr(Str::ClutchTravelShape), g, 0.40, 3.00, "%.2f", 0.05,
                      &pad.bindings().clutchGamma))
            pad.bindings().clutchGamma = static_cast<float>(g);
        ui.note(tr(Str::NoteStickFar));
        ui.note(tr(Str::NoteAbove1BitePoint));
    }

    const float by = ui.cursorY() + 8.0f;
    if (ui.button(tr(Str::SaveBindings), ui.columnX(), by, 150.0f, 28.0f)) {
        if (input::saveBindings(pad.bindings(), input::bindingsPath())) {
            padLoaded = true;
            m_padSaveFlash = 2.5f;
            status(tr(Str::ControlsSavedTo) + input::bindingsPath());
        } else {
            status(tr(Str::CouldNotWrite) + input::bindingsPath());
        }
    }
    if (ui.button(tr(Str::UseDefaults), ui.columnX() + 160.0f, by, 150.0f, 28.0f)) {
        const float dz = pad.bindings().deadzone;
        const float gm = pad.bindings().clutchGamma;
        const std::string keep = pad.bindings().preferredDevice;
        input::Bindings b = input::defaultBindings(pad.device());
        b.deadzone = dz;
        b.clutchGamma = gm;
        b.preferredDevice = keep;    // resetting bindings is not changing device
        pad.setBindings(b);
        status(tr(Str::BindingsResetTo));
    }
    if (m_padSaveFlash > 0.0f)
        ui.text(tr(Str::SavedFlash), ui.columnX() + 322.0f, by + 7.0f, 13, pal.good);
    ui.skip(40.0f);

    // ---- Raw device readings ------------------------------------------------
    // The last resort when a binding will not take: if nothing here moves, the
    // problem is between the device and the driver, not in the bindings.
    if (pad.connected()) {
        ui.heading(tr(Str::WhatDeviceReports));
        static const char* const kAxes[] = {"X", "Y", "Z", "R", "U", "V", "PovX", "PovY"};
        for (int a = 0; a < 8; ++a) {
            const float raw = pad.rawAxis(a);
            const float ry = ui.cursorY();
            ui.text(kAxes[a], ui.columnX(), ry + 2.0f, 12, pal.dim);
            const float cx = ui.columnX() + 60.0f, cw = 180.0f;
            ui.rect(cx, ry + 4.0f, cw, 10.0f, pal.grid);
            // Centre-zero, because that is how the reading is expressed.
            const float mid = cx + cw * 0.5f;
            const float half = cw * 0.5f * std::clamp(raw / 100.0f, -1.0f, 1.0f);
            ui.rect(half < 0.0f ? mid + half : mid, ry + 4.0f, std::abs(half), 10.0f, pal.accent);
            ui.text(fmt("%.0f", raw), cx + cw + 12.0f, ry + 2.0f, 12, pal.dim);
            ui.skip(20.0f);
        }
        const int n = pad.buttonCount();
        const float ry = ui.cursorY() + 6.0f;
        ui.text(tr(Str::Buttons), ui.columnX(), ry, 12, pal.dim);
        for (int b = 0; b < n && b < 24; ++b)
            ui.rect(ui.columnX() + 60.0f + b * 16.0f, ry - 2.0f, 12.0f, 12.0f,
                    pad.rawButton(b) ? pal.accent : pal.grid);
        ui.skip(30.0f);
    }
}

// ---------------------------------------------------------------------------
void Editor::firingChart(Ui& ui, const sim::DesignSummary& sum, float x, float y,
                         float w, float h) {
    const Palette& pal = ui.pal();
    const float trackY = y + 26.0f;
    const float trackH = h - 54.0f;
    ui.rect(x, trackY, w, trackH, pal.panel, pal.line, 1.0f);
    for (int deg = 0; deg <= 720; deg += 180) {
        const float px = x + w * deg / 720.0f;
        ui.line({px, trackY}, {px, trackY + trackH}, pal.grid);
        ui.centred(std::to_string(deg), px, trackY + trackH + 4.0f, 11, pal.dim);
    }

    static const sf::Color kBankTint[4] = {
        sf::Color(120, 180, 255), sf::Color(255, 150, 110),
        sf::Color(150, 230, 160), sf::Color(230, 170, 240)};

    const int n = static_cast<int>(sum.phases.size());
    for (int i = 0; i < n; ++i) {
        const float px = x + w * static_cast<float>(sum.phases[static_cast<std::size_t>(i)]) / 720.0f;
        // Cylinders alternate banks, so the tint can be read straight off the
        // index the same way the model assigns it.
        const int bank = sum.banks > 1 ? i % sum.banks : 0;
        const float lane = trackY + 6.0f + (trackH - 20.0f) *
                           (sum.banks > 1 ? static_cast<float>(bank) / (sum.banks - 1) : 0.5f) *
                           0.75f;
        ui.rect(px - 1.5f, trackY + 2.0f, 3.0f, trackH - 4.0f,
                sf::Color(kBankTint[bank % 4].r, kBankTint[bank % 4].g,
                          kBankTint[bank % 4].b, 90));
        ui.rect(px - 8.0f, lane, 16.0f, 15.0f, kBankTint[bank % 4]);
        ui.centred(std::to_string(i + 1), px, lane - 1.0f, 11, sf::Color(18, 20, 26));
    }
    ui.text(tr(Str::BankA), x, y + 4.0f, 11, kBankTint[0]);
    if (sum.banks > 1) ui.text(tr(Str::BankB), x + 56.0f, y + 4.0f, 11, kBankTint[1]);
    if (sum.banks > 2) ui.text(tr(Str::BankCD), x + 112.0f, y + 4.0f, 11, kBankTint[2]);
}

// ---------------------------------------------------------------------------
// The part-load map, drawn as what it is: an island of efficiency with the
// engine's whole operating range around it. Cell shade is specific fuel
// consumption, so the darker the cell the more it burns for what it returns.
void Editor::mapChart(Ui& ui, sim::Dyno& dyno, float x, float y, float w, float h) {
    const Palette& pal = ui.pal();
    ui.rect(x, y, w, h, pal.panel, pal.line, 1.0f);

    const int rows = dyno.mapLoadPoints(), cols = dyno.mapRpmPoints();
    if (!dyno.hasMap() || rows < 2 || cols < 2) {
        ui.centred(dyno.running() ? tr(Str::Mapping) : tr(Str::NoMapYet),
                   x + w * 0.5f, y + h * 0.5f - 8.0f, 13, pal.dim);
        return;
    }

    float best = 1e9f, worst = 0.0f;
    for (int r = 0; r < rows; ++r)
        for (int cI = 0; cI < cols; ++cI) {
            const float b = dyno.mapCell(r, cI).bsfc;
            if (b > 1.0f) { best = std::min(best, b); worst = std::max(worst, b); }
        }
    if (best > worst) { best = 200.0f; worst = 600.0f; }

    const float x0 = x + 42.0f, x1 = x + w - 52.0f;
    const float yb = y + h - 22.0f, yt = y + 16.0f;
    const float cw = (x1 - x0) / cols, ch = (yb - yt) / rows;

    for (int r = 0; r < rows; ++r) {
        for (int cI = 0; cI < cols; ++cI) {
            const sim::MapCell m = dyno.mapCell(r, cI);
            const float cx = x0 + cw * cI;
            const float cy = yb - ch * (r + 1);
            sf::Color fill = pal.grid;
            if (m.bsfc > 1.0f) {
                // Best is brightest: the island stands out rather than the edges.
                const float t = std::clamp((worst - m.bsfc) / std::max(1.0f, worst - best),
                                           0.0f, 1.0f);
                fill = sf::Color(static_cast<std::uint8_t>(40 + 200 * t * t),
                                 static_cast<std::uint8_t>(40 + 150 * t),
                                 static_cast<std::uint8_t>(60 + 40 * (1.0f - t)));
            }
            ui.rect(cx + 1.0f, cy + 1.0f, cw - 2.0f, ch - 2.0f, fill);
            if (cw > 42.0f && ch > 18.0f && m.bsfc > 1.0f)
                ui.centred(fmt("%.0f", m.bsfc), cx + cw * 0.5f, cy + ch * 0.5f - 6.0f,
                           10, pal.text);
        }
        ui.right(fmt("%.0f%%", dyno.mapCell(r, 0).throttle * 100.0f), x0 - 4.0f,
                 yb - ch * (r + 0.5f) - 6.0f, 10, pal.dim);
    }
    for (int cI = 0; cI < cols; cI += std::max(1, cols / 5))
        ui.centred(fmt("%.0f", dyno.mapCell(0, cI).rpm), x0 + cw * (cI + 0.5f),
                   yb + 3.0f, 10, pal.dim);
    ui.text("g/kWh", x1 + 6.0f, yt, 10, pal.dim);
    ui.text(fmt(tr(Str::Best), best), x1 + 6.0f, yt + 14.0f, 10, pal.accent);
}

void Editor::dynoChart(Ui& ui, sim::Dyno& dyno, float x, float y, float w, float h) {
    const Palette& pal = ui.pal();
    if (dyno.hasMap()) { mapChart(ui, dyno, x, y, w, h); return; }
    ui.rect(x, y, w, h, pal.panel, pal.line, 1.0f);

    const int n = dyno.count();
    if (n < 2) {
        ui.centred(dyno.running() ? tr(Str::Measuring) : tr(Str::NoSweepYet),
                   x + w * 0.5f, y + h * 0.5f - 8.0f, 13, pal.dim);
        return;
    }

    float rpmLo = dyno.point(0).rpm, rpmHi = dyno.point(n - 1).rpm;
    float maxT = 1.0f, maxP = 1.0f;
    for (int i = 0; i < n; ++i) {
        maxT = std::max(maxT, dyno.point(i).torque);
        maxP = std::max(maxP, dyno.point(i).power);
    }
    // The reference shares the axes, so both curves read off the same scale.
    for (const sim::DynoPoint& p : m_ref) {
        rpmLo = std::min(rpmLo, p.rpm);
        rpmHi = std::max(rpmHi, p.rpm);
        maxT = std::max(maxT, p.torque);
        maxP = std::max(maxP, p.power);
    }
    maxT *= 1.18f; maxP *= 1.18f;
    if (rpmHi <= rpmLo) rpmHi = rpmLo + 1.0f;

    const float x0 = x + 40.0f, x1 = x + w - 40.0f;
    const float yb = y + h - 22.0f, yt = y + 16.0f;
    auto px = [&](float rpm) { return x0 + (x1 - x0) * (rpm - rpmLo) / (rpmHi - rpmLo); };

    for (int g = 0; g <= 4; ++g) {
        const float gy = yb - (yb - yt) * g / 4.0f;
        ui.line({x0, gy}, {x1, gy}, pal.grid);
        ui.right(fmt("%.0f", maxT * g / 4.0f), x0 - 4.0f, gy - 8.0f, 10, pal.dim);
        ui.text(fmt("%.0f", maxP * g / 4.0f), x1 + 4.0f, gy - 8.0f, 10, pal.dim);
    }
    for (int g = 0; g <= 4; ++g) {
        const float rpm = rpmLo + (rpmHi - rpmLo) * g / 4.0f;
        ui.line({px(rpm), yt}, {px(rpm), yb}, pal.grid);
        ui.centred(fmt("%.0f", rpm), px(rpm), yb + 3.0f, 10, pal.dim);
    }

    // Torque in the accent colour, power in the intake blue, each against its
    // own scale - so the axis labels on either side are the ones that matter.
    auto curveOf = [&](int count, auto pointAt, bool power, sf::Color col) {
        sf::VertexArray v(sf::PrimitiveType::LineStrip);
        for (int i = 0; i < count; ++i) {
            const sim::DynoPoint p = pointAt(i);
            const float val = power ? p.power / maxP : p.torque / maxT;
            sf::Vertex vert;
            vert.position = {px(p.rpm), yb - (yb - yt) * std::clamp(val, 0.0f, 1.0f)};
            vert.color = col;
            v.append(vert);
        }
        ui.vertices(v);
    };
    auto curve = [&](bool power, sf::Color col) {
        curveOf(n, [&](int i) { return dyno.point(i); }, power, col);
    };
    ui.line({x0, yb}, {x1, yb}, pal.line);
    if (!m_ref.empty()) {
        // Underneath and faded, so the pull being judged stays the one in front.
        auto faded = [](sf::Color c) { c.a = 95; return c; };
        const int rn = static_cast<int>(m_ref.size());
        curveOf(rn, [&](int i) { return m_ref[static_cast<std::size_t>(i)]; }, false, faded(pal.accent));
        curveOf(rn, [&](int i) { return m_ref[static_cast<std::size_t>(i)]; }, true, faded(pal.intake));
        ui.text(std::string(tr(Str::ReferenceShort)) + ": " + m_refLabel,
                x0 + 4.0f, yt, 10, pal.dim);
    }
    curve(false, pal.accent);
    curve(true, pal.intake);

    ui.text("N m", x + 6.0f, y + 2.0f, 10, pal.accent);
    ui.right("kW", x + w - 6.0f, y + 2.0f, 10, pal.intake);
}

// ---------------------------------------------------------------------------
// Graded exercises. Drawn last, over everything, the same way the file
// browser is - an overlay rather than a row squeezed into the tab grid,
// which is fixed-pixel throughout and has no slack to grow a new section in.
void Editor::assignmentPanel(Ui& ui, const sim::EngineDesign& d, const sim::DesignSummary& sum,
                             sim::Dyno& dyno) {
    if (!m_showAssignmentPanel || !m_hasExercise) return;
    const Palette& pal = ui.pal();
    const float x = 360.0f, y = 100.0f, w = 700.0f, h = 560.0f;

    ui.rect(x - 6.0f, y - 6.0f, w + 12.0f, h + 12.0f, sf::Color(0, 0, 0, 150));
    ui.rect(x, y, w, h, pal.panel, pal.line, 1.0f);
    ui.text(m_exercise.title, x + 14.0f, y + 12.0f, 16, pal.text);
    if (ui.button(tr(Str::Close), x + w - 78.0f, y + 10.0f, 64.0f, 24.0f)) {
        m_showAssignmentPanel = false;
        return;
    }

    // A CHECK press starts a sweep on the worker thread the dyno already
    // runs on (the same call DYNO PULL makes); this just watches for it to
    // land, the same way the sidebar's chart does for a manual sweep.
    if (m_exerciseChecking && !dyno.running() && dyno.hasResult()) {
        m_exerciseResult = evaluateExercise(m_exercise, d, m_exerciseStart, sum, dyno);
        m_exerciseChecked = true;
        m_exerciseChecking = false;
    }

    ui.column(x + 14.0f, y + 44.0f, w - 28.0f);
    ui.note(m_exercise.instructions);
    ui.skip(10.0f);

    ui.heading(tr(Str::Objectives));
    if (m_exerciseChecked) {
        for (const sim::ObjectiveResult& res : m_exerciseResult.objectives) {
            const std::string label = res.metric + " " + res.op + " " + fmt("%.1f", res.target);
            ui.readout(label,
                      fmt("%.1f", res.actual) + "  " +
                          (res.met ? tr(Str::Pass) : tr(Str::Fail)),
                      res.met ? pal.good : pal.alert);
        }
        if (!m_exerciseResult.allLocksOk) {
            for (const std::string& field : m_exerciseResult.violatedLocks)
                ui.note(std::string(tr(Str::LockedFieldChanged)) + field);
        }
    } else {
        ui.note(tr(Str::Checking));
    }

    // ---- Actions -------------------------------------------------------
    const float by = y + h - 40.0f;
    if (ui.button(m_exerciseChecking ? tr(Str::Checking) : tr(Str::Check),
                 x + 14.0f, by, 150.0f, 28.0f, m_exerciseChecking) &&
        !m_exerciseChecking) {
        dyno.start(paramsFromDesign(d));
        m_exerciseChecking = true;
        m_exerciseChecked = false;
    }
    if (m_exerciseChecked) {
        int met = 0;
        for (const sim::ObjectiveResult& res : m_exerciseResult.objectives)
            if (res.met) ++met;
        char counter[32];
        std::snprintf(counter, sizeof(counter), tr(Str::ObjectivesMet), met,
                     static_cast<int>(m_exerciseResult.objectives.size()));
        ui.text(counter, x + 174.0f, by + 7.0f, 13,
                m_exerciseResult.allPassed ? pal.good : pal.text);

        if (ui.button(tr(Str::ExportReport), x + w - 174.0f, by, 160.0f, 28.0f)) {
            std::error_code ec;
            std::filesystem::create_directories("reports", ec);
            const std::string base = "reports/" + sanitise(m_exercise.title) + "-" + timestamp();
            std::ofstream out(base + ".txt");
            if (out) {
                out << m_exercise.title << "\n" << m_exercise.instructions << "\n\n";
                for (const sim::ObjectiveResult& res : m_exerciseResult.objectives) {
                    out << res.metric << " " << res.op << " " << res.target
                        << "  actual=" << res.actual << "  "
                        << (res.met ? "PASS" : "FAIL") << "\n";
                }
                out << "\nLocked fields: "
                    << (m_exerciseResult.allLocksOk ? "unchanged" : "CHANGED") << "\n";
                for (const std::string& field : m_exerciseResult.violatedLocks)
                    out << "  changed: " << field << "\n";
                out << "\nOverall: " << (m_exerciseResult.allPassed ? "PASS" : "FAIL") << "\n";
                out.close();
                sim::saveDesignJson(d, base + ".design.json");
                status(tr(Str::ReportExported) + base + ".txt");
            } else {
                status(tr(Str::ReportExportFailed));
            }
        }
    }
}

// ---------------------------------------------------------------------------
void Editor::sidebar(Ui& ui, const sim::EngineDesign& d, const sim::DesignSummary& sum,
                     sim::Dyno& dyno) {
    const Palette& pal = ui.pal();
    const float x = kSide.position.x + 16.0f;
    const float w = kSide.size.x - 32.0f;

    ui.column(x, kSide.position.y + 10.0f, w);
    ui.text(tr(Str::Dynamometer), x, kSide.position.y + 12.0f, 13, pal.accent);
    ui.right(dyno.running() ? fmt("%.0f %%", dyno.progress() * 100.0f)
                            : (dyno.label().empty() ? std::string() : dyno.label()),
             x + w, kSide.position.y + 12.0f, 12, pal.dim);

    dynoChart(ui, dyno, x, kSide.position.y + 34.0f, w, 208.0f);

    ui.column(x, kSide.position.y + 250.0f, w);
    // Against the reference, when there is one: the difference is the number
    // a change is actually judged on.
    const bool cmp = !m_ref.empty() && dyno.hasResult() && !dyno.hasMap();
    ui.readout(tr(Str::PeakPower), fmt("%.1f kW", dyno.peakPowerKw()) +
                             (cmp ? fmt(" (%+.1f)", dyno.peakPowerKw() - m_refKw)
                                  : fmt(" (%.0f hp)", dyno.peakPowerKw() * 1.34102)) +
                             fmt(" at %.0f", dyno.peakPowerRpm()), pal.intake);
    ui.readout(tr(Str::PeakTorque), fmt("%.1f N m", dyno.peakTorqueNm()) +
                              (cmp ? fmt(" (%+.1f)", dyno.peakTorqueNm() - m_refNm) : std::string()) +
                              fmt(" at %.0f rpm", dyno.peakTorqueRpm()), pal.accent);
    ui.readout(tr(Str::SpecificOutput),
               sum.displacementL > 0.01
                   ? fmt("%.1f kW / litre", dyno.peakPowerKw() / sum.displacementL)
                   : std::string("-"));

    ui.heading(tr(Str::Specification));
    ui.readout(tr(Str::Displacement), fmt("%.3f litre", sum.displacementL));
    ui.readout(tr(Str::BoreXStroke), fmt("%.1f", d.bore) + fmt(" x %.1f mm", d.stroke));
    ui.readout(tr(Str::Compression), fmt("%.2f : 1", d.compression));
    ui.readout(tr(Str::Valves), std::to_string(d.intakeValves + d.exhaustValves) +
                         tr(Str::PerCylinderSuffix) + sim::valvetrainNames()[d.valvetrain]);
    ui.readout(tr(Str::CamReadout), fmt("%.0f", d.intakeDuration) + fmt(" / %.0f deg", d.exhaustDuration) +
                      fmt(", %.0f LSA", sum.lsa));
    ui.readout(tr(Str::Overlap), fmt("%.1f deg", sum.overlap));
    ui.readout(tr(Str::InductionReadout), d.charger == 0
                   ? std::string(tr(Str::NaturallyAspirated))
                   : std::string(sim::chargerNames()[d.charger]) + fmt(", %.2f bar", d.boost));
    ui.readout(tr(Str::FuelReadout), std::string(sim::fuelNames()[d.fuel]) + ", " +
                       sim::fuelSystemNames()[d.fuelSystem]);
    ui.readout(tr(Str::OilReadout), std::string(sim::oilNames()[d.oilGrade]) +
                      fmt(", %.0f C", d.oilTempTarget));
    ui.readout(tr(Str::ExhaustReadout), std::string(sim::headerNames()[d.header]) + ", " +
                          sim::mufflerNames()[d.muffler]);
    ui.readout(tr(Str::CoolingReadout), sim::coolingNames()[d.cooling]);
    ui.readout(tr(Str::WaveEchoInEx), fmt("%.0f", sum.intakeEchoDeg) +
                                    fmt(" / %.0f deg at redline", sum.exhaustEchoDeg));
    ui.readout(tr(Str::ValveFloat), fmt("%.0f rpm", sum.valveFloatRpm),
               sum.valveFloatRpm < d.redline ? pal.alert : pal.good);
    ui.readout(tr(Str::Redline), fmt("%.0f rpm", d.redline));
}

} // namespace ui
