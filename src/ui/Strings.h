#pragma once

// ---------------------------------------------------------------------------
// Every piece of user-facing text in the app goes through here: one Str id
// per distinct string, looked up against whichever language is current. Units
// and standard technical shorthand (rpm, kW, N m, IVO/IVC/EVO/EVC, BTDC/ABDC)
// are left as-is in both languages, the way they are in Italian technical
// writing too - it's the words around them that get translated.
// ---------------------------------------------------------------------------

namespace ui {

enum class Lang { English, Italian };

void setLanguage(Lang l);
Lang language();

enum class Str {
    // ---- Chrome / top bar --------------------------------------------------
    EngineEditor, Name, LiveApply, PartLoad, DynoPull, Files, Apply, Revert,
    Close, Engine, Presets, Designs, PresetsAreFiles, PresetsCompiledIn,
    EditsNotApplied, PartLoadMapStarted, DynoSweepStarted, Opened,
    CouldNotRead, Saved, CouldNotWrite, DragSliderHint,

    // ---- Tabs ---------------------------------------------------------------
    TabLayout, TabBottomEnd, TabHeadValves, TabFuelSpark, TabOilFriction,
    TabInduction, TabExhaust, TabDrivetrain, TabControls, TabAppearance,
    Specification,

    // ---- Layout tab -----------------------------------------------------
    Arrangement, CylinderLayout, Cylinders, BankAngle, Crank,
    NoteCrossplane, NoteOddFire, WhatThatGives, Banks, MeanFiringInterval,
    FiringOrder, WhenEachCylinderFires, NoteBarsColoured, NoteUnevenSpacing,
    BankA, BankB, BankCD,

    // ---- Bottom end tab ---------------------------------------------------
    Cylinder, Bore, Stroke, RodRatio, CompressionRatio, NoteShortStroke,
    MovingMass, ReciprocatingMass, FlywheelInertia, Result, Displacement,
    PerCylinder, BoreOverStroke, RodLength, PistonSpeedAtRedline,
    NoteAbove25, NoteProductionEngines,

    // ---- Head & valves tab --------------------------------------------------
    Valvetrain, Type, ValveMaterial, IntakeValves, ExhaustValves,
    IntakeValveSize, ExhaustValveSize, LiftRatio, NoteMoreValves, PortWork,
    Camshaft, Profile, IntakeDuration, IntakeCentreline, ExhaustDuration,
    ExhaustCentreline, VariableCamTiming, PhaserRange, PhaserLock, ValveHeads, MaxLift,
    LobeSeparation, Overlap, IvoIvc, EvoEvc, ValveFloat,
    NoteValvesStopFollowing,

    // ---- Fuel & spark tab -----------------------------------------------
    Fuel, System, StoichiometricAfr, Energy, NoteCompressionIgnition,
    NotePedalMeters, Mixture, LambdaLightLoad, LambdaFullLoad, AfrLightFull,
    NoteBelow1, NoteEnrichment, Injection, Ignition, InjectionAtIdle,
    AdvanceAtIdle, InjectionAtSpeed, AdvanceAtSpeed, ExtraOnLightLoad,
    BurnDuration, IgnitionDelay, CombustionEfficiency, KnockControl,
    NoteEcuPulls, NoteNoKnockSensor, Limits, Redline, IdleSpeed,

    // ---- Cooling, oil & friction tab -----------------------------------
    Cooling, NoteAirCooling, NoteCostsChargeDensity, Oil, Grade,
    RunningTemperature, TemperatureAtStart, NoteThickOil, NoteThinOil,
    NoteStartCold, MechanicalLosses, FrictionScale, AccessoryDrag,
    NoteAlternator, ValvetrainDrag, From, NotePushrodHead, NoteDesmoDrags,

    // ---- Induction tab ----------------------------------------------------
    Manifold, ThrottleBore, PlenumVolume, RunnerLength, RunnerDiameter,
    WaveReturnsAfter, NoteRunnerHelps, NoteInletDuration, NoteLongFills,
    ForcedInduction, Boost, OnSongFrom, SpoolTime, Intercooler,
    NoteTurbineFree, NoteBlowerInstant, NoteBoostDetonate,
    NoteNaturallyAspirated1, NoteNaturallyAspirated2,

    // ---- Exhaust tab --------------------------------------------------------
    Header, Style, PrimaryLength, PrimaryDiameter, CollectorVolume,
    NotePrimaryScavenges, NoteOverlapHere, Silencing, Muffler,
    NoteMufflerRestricts, NoteMufflerRestricts2, HowThisIsHeard,
    NoteEachCylinder, NoteSummedPerBank, NoteHeaderAudible,

    // ---- Drivetrain tab -----------------------------------------------------
    Gearbox, Gears, GearWord, FinalDrive, Vehicle, Mass, DragAreaLabel, WheelRadius,
    TyreGrip, WeightOnDrivenWheels, RearWheelDrive, CgHeightWheelbase,
    NoteHowMuchWeight, NoteZeroDisables, WheelInertia,
    TransmissionEfficiency, BrakeTorque, Clutch, ClutchCapacity,
    FullyHomeBelow, LetsGoAbove, NoteTravelBetween, NoteWiderBand,
    WillShiftAbove, AtTheLimiter, TopSpeedDragLimited, NoteTallerTopGear,
    NoteMoreSpeed, RunTheDyno,

    // ---- Controls tab ---------------------------------------------------
    Device, Connected, NothingPluggedIn, NoteKeyboardDrives, NoteWThrottle,
    Driving, UseThis, NowDrivingWith, SavedDash, CouldNotSaveControls,
    Pad, AxesSuffix, ButtonsSuffix, NoteSwitchingRebuilds, NoteAxisOnThrottle, Bindings,
    LoadedFromControls, GuessedFromDevice, NoteRebind, MoveItNow, Cancel,
    Rebind, Clear, Feel, DeadZone, ClutchTravelShape, NoteStickFar,
    NoteAbove1BitePoint, SaveBindings, ControlsSavedTo, UseDefaults,
    BindingsResetTo, SavedFlash, WhatDeviceReports, Buttons,

    // ---- Appearance tab -----------------------------------------------------
    Interface, Theme, AccentHue, BlockShade, EngineFinish, CamCoverHue,
    CamCoverSaturation, Views, CylinderCutaway, EngineFromAbove,
    NoteAppearanceApplies, Language, LanguageEnglish, LanguageItalian,

    // ---- Sidebar --------------------------------------------------------
    Dynamometer, PeakPower, PeakTorque, SpecificOutput, BoreXStroke,
    Compression, Valves, CamReadout, InductionReadout, NaturallyAspirated,
    FuelReadout, OilReadout, ExhaustReadout, CoolingReadout, WaveEchoInEx,

    // ---- Charts -------------------------------------------------------------
    Measuring, NoSweepYet, Mapping, NoMapYet, Best,

    // ---- File browser -------------------------------------------------------
    EngineFiles, Refresh, FileName, Open, Save, Confirm, Delete, DeleteWord,
    DeletedX, CouldNotDeleteX, DeleteConfirmPrompt, SelectFileFirst, NewFolder,
    CreatedX, CouldNotCreateX,

    // ---- Main HUD -------------------------------------------------------
    ValveLiftCrankAngle, Rpm, Transmission, RoadSpeed, ClutchPedal, Clamp,
    CylinderPressureCrankAngle, ExhaustWaveform, LampKnock, LampFloat,
    LampOil, LampCold, LampBoost, LampStall, LampSpin, LampGrind, LampLimit,
    EngineSection, Output, Throttle, Brake, IgnitionOn, IgnitionOff,
    ControlsHint, PhasePower, PhaseExhaust, PhaseIntake, PhaseCompression,
    ManifoldReadout, ChargeTemp, VolEfficiency, ResidualGas, PeakPressure,
    ExhaustTemp, BackPressure, Spark, KnockRetard, CamPhase, AirFuel,
    Lambda, FuelFlow, Bsfc, Friction, OilTemp, OilPressure, IdleValve,
    ClutchSlip, WheelSlip, ShiftUpWord, ShiftDownWord, StarterWord, NeutralWord,
    PerCylinderSuffix,

    // ---- Layout enum names --------------------------------------------------
    LayoutInline, LayoutV, LayoutFlatBoxer, LayoutW,
    // ---- Crank type enum names -----------------------------------------
    CrankEvenFire, CrankCrossplane, CrankOddFire,
    // ---- Valvetrain enum names -----------------------------------------
    VtOhv, VtSohc, VtDohc, VtDesmo, VtPneumatic,
    // ---- Valve material enum names -------------------------------------
    MetalSteel, MetalSodium, MetalTitanium, MetalCeramic,
    // ---- Cam grind enum names ------------------------------------------
    CamStock, CamStreet, CamSport, CamRace,
    // ---- Port work enum names ------------------------------------------
    PortAsCast, PortHand, PortCnc,
    // ---- Fuel kind enum names ------------------------------------------
    FuelPetrol91, FuelPetrol95, FuelPetrol98, FuelRace110, FuelE85,
    FuelEthanol100, FuelMethanol, FuelLpg, FuelCng, FuelDiesel,
    FuelNitromethane, FuelHydrogen,
    // ---- Fuel system enum names -----------------------------------------
    FsCarburettor, FsPort, FsDirect,
    // ---- Cooling enum names ---------------------------------------------
    CoolLiquid, CoolAir, CoolOil,
    // ---- Oil grade enum names -------------------------------------------
    Oil0W20, Oil5W30, Oil10W40, Oil15W50, Oil20W60, OilRace,
    // ---- Charger enum names ----------------------------------------------
    ChargerNone, ChargerTurbo, ChargerRoots, ChargerCentrifugal,
    // ---- Header style enum names -----------------------------------------
    HdrLog, HdrFourIntoOne, HdrTriY, HdrPerBank, HdrOpen,
    // ---- Muffler enum names ------------------------------------------------
    MufStraight, MufChambered, MufAbsorption, MufQuiet,
    // ---- Phaser lock position names -----------------------------------------
    LockAdvanced, LockMid, LockRetarded,
    // ---- Theme enum names -------------------------------------------------
    ThemeGraphite, ThemeMidnight, ThemeSlate, ThemeBlueprint,

    // ---- Assignments (graded exercises) ----------------------------------
    Assignments, Check, Checking, ExportReport, ReportExported,
    ReportExportFailed, Objectives, ObjectivesMet, LockedFieldChanged,
    Pass, Fail, Target, Actual,

    SetReference,
    ClearReference,
    ReferenceKept,
    RunDynoFirst,
    ReferenceShort,
    RecordingLabel,
    RecordingSaved,
    RecordingFailed,
    GbGrind,
    GbNeutral,
    GbDisengaged,
    GbSlipping,
    GbLocked,
    GbAtWheels,
    GbReverseMoving,
    ReverseGear,
    LampWheelie,
    PitchReadout,
    LampLooped,
    WheelieControl,
    CoolantTemp,
    LampChoke,
    Count
};

const char* tr(Str id);

} // namespace ui
