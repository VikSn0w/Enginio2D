#include "ui/Strings.h"

#include <cstddef>

namespace ui {
namespace {

// Order must match the Str enum exactly - the static_asserts below catch a
// mismatch in the array lengths, but not the two tables silently drifting out
// of step with each other, so each entry carries a same-line comment naming
// the id it answers.
const char* const kEn[] = {
    // ---- Chrome / top bar ---------------------------------------------
    "ENGINE EDITOR",                          // EngineEditor
    "NAME",                                   // Name
    "LIVE APPLY",                             // LiveApply
    "PART LOAD",                              // PartLoad
    "DYNO PULL",                              // DynoPull
    "FILES",                                  // Files
    "APPLY",                                  // Apply
    "REVERT",                                 // Revert
    "CLOSE",                                  // Close
    "ENGINE",                                 // Engine
    "PRESETS",                                // Presets
    "DESIGNS",                                // Designs
    "presets/*.json",                         // PresetsAreFiles
    "presets are compiled in",                // PresetsCompiledIn
    "EDITS NOT APPLIED",                      // EditsNotApplied
    "Part-load map started",                  // PartLoadMapStarted
    "Dyno sweep started",                     // DynoSweepStarted
    "Opened ",                                // Opened
    "Could not read ",                        // CouldNotRead
    "Saved ",                                 // Saved
    "Could not write ",                       // CouldNotWrite
    "Drag a slider, or roll the wheel over any control. Hold Shift for fine steps."
    "   TAB closes the editor.",              // DragSliderHint

    // ---- Tabs -----------------------------------------------------------
    "LAYOUT",                                 // TabLayout
    "BOTTOM END",                             // TabBottomEnd
    "HEAD & VALVES",                          // TabHeadValves
    "FUEL & SPARK",                           // TabFuelSpark
    "OIL & FRICTION",                         // TabOilFriction
    "INDUCTION",                              // TabInduction
    "EXHAUST",                                // TabExhaust
    "DRIVETRAIN",                             // TabDrivetrain
    "CONTROLS",                               // TabControls
    "APPEARANCE",                             // TabAppearance
    "SPECIFICATION",                          // Specification

    // ---- Layout tab -------------------------------------------------------
    "ARRANGEMENT",                            // Arrangement
    "CYLINDER LAYOUT",                        // CylinderLayout
    "CYLINDERS",                              // Cylinders
    "BANK ANGLE",                             // BankAngle
    "CRANK",                                  // Crank
    "Crossplane suits a V8: it is what burbles.",          // NoteCrossplane
    "Odd fire shares crankpins, as a big twin does.",      // NoteOddFire
    "WHAT THAT GIVES",                        // WhatThatGives
    "BANKS",                                  // Banks
    "MEAN FIRING INTERVAL",                   // MeanFiringInterval
    "FIRING ORDER",                           // FiringOrder
    "WHEN EACH CYLINDER FIRES",               // WhenEachCylinderFires
    "Bars are coloured by bank. Uneven spacing",           // NoteBarsColoured
    "within one bank is what you hear as a burble.",       // NoteUnevenSpacing
    "BANK A",                                 // BankA
    "BANK B",                                 // BankB
    "C / D",                                  // BankCD

    // ---- Bottom end tab -----------------------------------------------
    "CYLINDER",                               // Cylinder
    "BORE",                                   // Bore
    "STROKE",                                 // Stroke
    "ROD RATIO",                              // RodRatio
    "COMPRESSION RATIO",                      // CompressionRatio
    "Short stroke revs. Long stroke pulls low down.",      // NoteShortStroke
    "MOVING MASS",                            // MovingMass
    "RECIPROCATING MASS",                     // ReciprocatingMass
    "FLYWHEEL INERTIA",                       // FlywheelInertia
    "RESULT",                                 // Result
    "DISPLACEMENT",                           // Displacement
    "PER CYLINDER",                           // PerCylinder
    "BORE / STROKE",                          // BoreOverStroke
    "ROD LENGTH",                             // RodLength
    "PISTON SPEED AT REDLINE",                // PistonSpeedAtRedline
    "Above about 25 m/s nothing lasts very long.",         // NoteAbove25
    "Production engines sit near 20 m/s at peak.",         // NoteProductionEngines

    // ---- Head & valves tab ----------------------------------------------
    "VALVETRAIN",                             // Valvetrain
    "TYPE",                                   // Type
    "VALVE MATERIAL",                         // ValveMaterial
    "INTAKE VALVES",                          // IntakeValves
    "EXHAUST VALVES",                         // ExhaustValves
    "INTAKE VALVE SIZE",                      // IntakeValveSize
    "EXHAUST VALVE SIZE",                     // ExhaustValveSize
    "LIFT RATIO",                             // LiftRatio
    "More valves, smaller ones: cap %.3f of bore.",        // NoteMoreValves
    "PORT WORK",                              // PortWork
    "CAMSHAFT",                               // Camshaft
    "PROFILE",                                // Profile
    "INTAKE DURATION",                        // IntakeDuration
    "INTAKE CENTRELINE",                      // IntakeCentreline
    "EXHAUST DURATION",                       // ExhaustDuration
    "EXHAUST CENTRELINE",                     // ExhaustCentreline
    "VARIABLE CAM TIMING",                    // VariableCamTiming
    "PHASER RANGE",                           // PhaserRange
    "PHASER LOCK AT IDLE",                    // PhaserLock
    "VALVE HEADS",                            // ValveHeads
    "MAX LIFT",                               // MaxLift
    "LOBE SEPARATION",                        // LobeSeparation
    "OVERLAP",                                // Overlap
    "IVO / IVC",                              // IvoIvc
    "EVO / EVC",                              // EvoEvc
    "VALVE FLOAT",                            // ValveFloat
    "Valves stop following the cam below the limiter.",    // NoteValvesStopFollowing

    // ---- Fuel & spark tab -------------------------------------------------
    "FUEL",                                   // Fuel
    "SYSTEM",                                 // System
    "STOICHIOMETRIC AFR",                     // StoichiometricAfr
    "ENERGY",                                 // Energy
    "Compression ignition: no throttle, no spark.",        // NoteCompressionIgnition
    "The pedal meters fuel; the charge self-ignites.",     // NotePedalMeters
    "MIXTURE",                                // Mixture
    "LAMBDA, LIGHT LOAD",                     // LambdaLightLoad
    "LAMBDA, FULL LOAD",                      // LambdaFullLoad
    "AFR LIGHT / FULL",                       // AfrLightFull
    "Below 1.00 is rich. Enrichment at full load",         // NoteBelow1
    "holds peak temperature and detonation down.",         // NoteEnrichment
    "INJECTION",                              // Injection
    "IGNITION",                               // Ignition
    "INJECTION AT IDLE",                      // InjectionAtIdle
    "ADVANCE AT IDLE",                        // AdvanceAtIdle
    "INJECTION AT SPEED",                     // InjectionAtSpeed
    "ADVANCE AT SPEED",                       // AdvanceAtSpeed
    "EXTRA ON LIGHT LOAD",                    // ExtraOnLightLoad
    "BURN DURATION",                          // BurnDuration
    "IGNITION DELAY",                         // IgnitionDelay
    "COMBUSTION EFFICIENCY",                  // CombustionEfficiency
    "KNOCK CONTROL",                          // KnockControl
    "The ECU pulls timing when it hears detonation.",      // NoteEcuPulls
    "No knock sensor: raise compression carefully.",       // NoteNoKnockSensor
    "LIMITS",                                 // Limits
    "REDLINE",                                // Redline
    "IDLE SPEED",                             // IdleSpeed

    // ---- Cooling, oil & friction tab ---------------------------------
    "COOLING",                                // Cooling
    "Air cooling runs the chamber walls far hotter,",      // NoteAirCooling
    "which costs charge density and so power per litre.",  // NoteCostsChargeDensity
    "OIL",                                    // Oil
    "GRADE",                                  // Grade
    "RUNNING TEMPERATURE",                    // RunningTemperature
    "TEMPERATURE AT START",                   // TemperatureAtStart
    "Thick oil costs power and builds pressure;",          // NoteThickOil
    "thin oil gives it back, and runs out when hot.",      // NoteThinOil
    "Start cold: friction falls as the oil warms.",        // NoteStartCold
    "MECHANICAL LOSSES",                      // MechanicalLosses
    "FRICTION SCALE",                         // FrictionScale
    "ACCESSORY DRAG",                         // AccessoryDrag
    "Alternator, pumps, steering, air conditioning.",      // NoteAlternator
    "VALVETRAIN DRAG",                        // ValvetrainDrag
    "FROM",                                   // From
    "A pushrod head drags more than a bucket;",            // NotePushrodHead
    "a desmo drags more again, and never floats.",         // NoteDesmoDrags

    // ---- Induction tab ------------------------------------------------
    "MANIFOLD",                               // Manifold
    "THROTTLE BORE",                          // ThrottleBore
    "PLENUM VOLUME",                          // PlenumVolume
    "RUNNER LENGTH",                          // RunnerLength
    "RUNNER DIAMETER",                        // RunnerDiameter
    "WAVE RETURNS AFTER",                     // WaveReturnsAfter
    "The runner helps when its echo comes back while",     // NoteRunnerHelps
    "the inlet is still open, so compare that against",    // NoteInletDuration
    "inlet duration. Long fills low down, short high up.", // NoteLongFills
    "FORCED INDUCTION",                       // ForcedInduction
    "BOOST",                                  // Boost
    "ON SONG FROM",                           // OnSongFrom
    "SPOOL TIME",                             // SpoolTime
    "INTERCOOLER",                            // Intercooler
    "A turbine is free to spin, but costs backpressure.",  // NoteTurbineFree
    "A blower is instant; the crank pays for it.",         // NoteBlowerInstant
    "That boost on that compression will detonate.",       // NoteBoostDetonate
    "Naturally aspirated: it all comes from the cam,",     // NoteNaturallyAspirated1
    "the ports and the pipes.",                // NoteNaturallyAspirated2

    // ---- Exhaust tab --------------------------------------------------------
    "HEADER",                                 // Header
    "STYLE",                                  // Style
    "PRIMARY LENGTH",                         // PrimaryLength
    "PRIMARY DIAMETER",                       // PrimaryDiameter
    "COLLECTOR VOLUME",                       // CollectorVolume
    "The primary scavenges when its echo lands inside",    // NotePrimaryScavenges
    "overlap - which is %.0f deg here.",       // NoteOverlapHere
    "SILENCING",                              // Silencing
    "MUFFLER",                                // Muffler
    "A muffler restricts as well as silences, so a",       // NoteMufflerRestricts
    "quiet one really does cost power at the top.",        // NoteMufflerRestricts2
    "HOW THIS IS HEARD",                      // HowThisIsHeard
    "Each cylinder gets its own primary pipe, and",        // NoteEachCylinder
    "they are summed per bank - so header style",          // NoteSummedPerBank
    "and firing order are audible, not just numbers.",     // NoteHeaderAudible

    // ---- Drivetrain tab -------------------------------------------------
    "GEARBOX",                                // Gearbox
    "GEARS",                                  // Gears
    "GEAR",                                   // GearWord
    "FINAL DRIVE",                            // FinalDrive
    "VEHICLE",                                // Vehicle
    "MASS",                                   // Mass
    "DRAG AREA Cd x A",                       // DragAreaLabel
    "WHEEL RADIUS",                           // WheelRadius
    "TYRE GRIP",                              // TyreGrip
    "WEIGHT ON DRIVEN WHEELS",                // WeightOnDrivenWheels
    "REAR WHEEL DRIVE",                       // RearWheelDrive
    "CG HEIGHT / WHEELBASE",                  // CgHeightWheelbase
    "How much weight moves on to the driven axle",         // NoteHowMuchWeight
    "under acceleration. Zero disables the transfer.",     // NoteZeroDisables
    "WHEEL INERTIA",                          // WheelInertia
    "TRANSMISSION EFFICIENCY",                // TransmissionEfficiency
    "BRAKE TORQUE",                           // BrakeTorque
    "CLUTCH",                                 // Clutch
    "CLUTCH CAPACITY",                        // ClutchCapacity
    "FULLY HOME BELOW",                       // FullyHomeBelow
    "LETS GO ABOVE",                          // LetsGoAbove
    "The travel between the two is the bite point:",       // NoteTravelBetween
    "a wider band is easier to feather a launch on.",      // NoteWiderBand
    "WILL SHIFT ABOVE",                       // WillShiftAbove
    "AT THE LIMITER",                         // AtTheLimiter
    "TOP SPEED, DRAG LIMITED",                // TopSpeedDragLimited
    "A taller top gear than this is an overdrive, not",    // NoteTallerTopGear
    "more speed.",                            // NoteMoreSpeed
    "run the dyno",                           // RunTheDyno

    // ---- Controls tab -----------------------------------------------------
    "DEVICE",                                 // Device
    "CONNECTED",                              // Connected
    "nothing plugged in",                     // NothingPluggedIn
    "The keyboard drives the car on its own:",             // NoteKeyboardDrives
    "W throttle, DOWN brake, C clutch, S starter.",        // NoteWThrottle
    "DRIVING",                                // Driving
    "USE THIS",                               // UseThis
    "Now driving with ",                      // NowDrivingWith
    " - saved",                               // SavedDash
    " - could not save controls.json",        // CouldNotSaveControls
    "pad ",                                   // Pad
    " axes, ",                                // AxesSuffix
    " buttons",                               // ButtonsSuffix
    "Switching rebuilds the bindings for that device, since an",  // NoteSwitchingRebuilds
    "axis on a throttle quadrant is not one on a thumbstick.",    // NoteAxisOnThrottle
    "BINDINGS",                               // Bindings
    "loaded from controls.json",              // LoadedFromControls
    "guessed from the device",                // GuessedFromDevice
    "REBIND, then move the control you want.", // NoteRebind
    "move it now...",                         // MoveItNow
    "CANCEL",                                 // Cancel
    "REBIND",                                 // Rebind
    "CLEAR",                                  // Clear
    "FEEL",                                   // Feel
    "DEAD ZONE",                              // DeadZone
    "CLUTCH TRAVEL SHAPE",                    // ClutchTravelShape
    "A stick is far shorter than a clutch pedal.",         // NoteStickFar
    "Above 1 the bite point spreads over more of it.",     // NoteAbove1BitePoint
    "SAVE BINDINGS",                          // SaveBindings
    "Controls saved to ",                     // ControlsSavedTo
    "USE DEFAULTS",                           // UseDefaults
    "Bindings reset to what the device looks like",        // BindingsResetTo
    "saved",                                  // SavedFlash
    "WHAT THE DEVICE REPORTS",                // WhatDeviceReports
    "BUTTONS",                                // Buttons

    // ---- Appearance tab ---------------------------------------------------
    "INTERFACE",                              // Interface
    "THEME",                                  // Theme
    "ACCENT HUE",                             // AccentHue
    "BLOCK SHADE",                            // BlockShade
    "ENGINE FINISH",                          // EngineFinish
    "CAM COVER HUE",                          // CamCoverHue
    "CAM COVER SATURATION",                   // CamCoverSaturation
    "VIEWS",                                  // Views
    "CYLINDER CUTAWAY",                       // CylinderCutaway
    "ENGINE FROM ABOVE",                      // EngineFromAbove
    "Appearance applies at once; it is not physics.",      // NoteAppearanceApplies
    "LANGUAGE",                               // Language
    "ENGLISH",                                // LanguageEnglish
    "ITALIANO",                               // LanguageItalian

    // ---- Sidebar ----------------------------------------------------------
    "DYNAMOMETER",                            // Dynamometer
    "PEAK POWER",                             // PeakPower
    "PEAK TORQUE",                            // PeakTorque
    "SPECIFIC OUTPUT",                        // SpecificOutput
    "BORE x STROKE",                          // BoreXStroke
    "COMPRESSION",                            // Compression
    "VALVES",                                 // Valves
    "CAM",                                    // CamReadout
    "INDUCTION",                              // InductionReadout
    "naturally aspirated",                    // NaturallyAspirated
    "FUEL",                                   // FuelReadout
    "OIL",                                    // OilReadout
    "EXHAUST",                                // ExhaustReadout
    "COOLING",                                // CoolingReadout
    "WAVE ECHO IN / EX",                      // WaveEchoInEx

    // ---- Charts -----------------------------------------------------------
    "measuring...",                           // Measuring
    "no sweep yet - press DYNO PULL",         // NoSweepYet
    "mapping...",                             // Mapping
    "no map yet - press PART LOAD",           // NoMapYet
    "best %.0f",                              // Best

    // ---- File browser -------------------------------------------------
    "ENGINE FILES",                           // EngineFiles
    "REFRESH",                                // Refresh
    "FILE NAME",                              // FileName
    "OPEN",                                   // Open
    "SAVE",                                   // Save
    "CONFIRM",                                // Confirm
    "DELETE",                                 // Delete
    "Delete ",                                // DeleteWord
    "Deleted ",                                // DeletedX
    "Could not delete ",                      // CouldNotDeleteX
    "? Press again.",                         // DeleteConfirmPrompt
    "Select a file first",                    // SelectFileFirst
    "NEW FOLDER",                             // NewFolder
    "Created ",                               // CreatedX
    "Could not create ",                      // CouldNotCreateX

    // ---- Main HUD -------------------------------------------------------
    "VALVE LIFT / CRANK ANGLE",               // ValveLiftCrankAngle
    "rpm",                                    // Rpm
    "TRANSMISSION",                           // Transmission
    "ROAD SPEED",                             // RoadSpeed
    "CLUTCH PEDAL",                           // ClutchPedal
    "CLAMP",                                  // Clamp
    "CYLINDER PRESSURE / CRANK ANGLE",        // CylinderPressureCrankAngle
    "EXHAUST WAVEFORM",                       // ExhaustWaveform
    "KNOCK",                                  // LampKnock
    "FLOAT",                                  // LampFloat
    "OIL",                                    // LampOil
    "COLD",                                   // LampCold
    "BOOST",                                  // LampBoost
    "STALL",                                  // LampStall
    "SPIN",                                   // LampSpin
    "GRIND",                                  // LampGrind
    "LIMIT",                                  // LampLimit
    "ENGINE SECTION",                         // EngineSection
    "OUTPUT",                                 // Output
    "THROTTLE",                               // Throttle
    "BRAKE",                                  // Brake
    "IGNITION ON",                            // IgnitionOn
    "IGNITION OFF",                           // IgnitionOff
    "W throttle   DOWN brake   C clutch   S starter   Q/E shift   "
    "0-8 gear   I ignition   L slow-mo   R record   TAB editor   ESC quit",  // ControlsHint
    "POWER",                                  // PhasePower
    "EXHAUST",                                // PhaseExhaust
    "INTAKE",                                 // PhaseIntake
    "COMPRESSION",                            // PhaseCompression
    "MANIFOLD",                               // ManifoldReadout
    "CHARGE TEMP",                            // ChargeTemp
    "VOL. EFFICIENCY",                        // VolEfficiency
    "RESIDUAL GAS",                           // ResidualGas
    "PEAK PRESSURE",                          // PeakPressure
    "EXHAUST TEMP",                           // ExhaustTemp
    "BACK PRESSURE",                          // BackPressure
    "SPARK",                                  // Spark
    "KNOCK RETARD",                           // KnockRetard
    "CAM PHASE",                              // CamPhase
    "AIR / FUEL",                             // AirFuel
    "LAMBDA",                                 // Lambda
    "FUEL FLOW",                              // FuelFlow
    "BSFC",                                   // Bsfc
    "FRICTION",                               // Friction
    "OIL TEMP",                               // OilTemp
    "OIL PRESSURE",                           // OilPressure
    "IDLE VALVE",                             // IdleValve
    "CLUTCH SLIP",                            // ClutchSlip
    "WHEEL SLIP",                             // WheelSlip
    "SHIFT UP",                               // ShiftUpWord
    "SHIFT DOWN",                             // ShiftDownWord
    "STARTER",                                // StarterWord
    "NEUTRAL",                                // NeutralWord
    " per cylinder, ",                        // PerCylinderSuffix

    // ---- Layout enum names ----------------------------------------------
    "Inline", "V", "Flat / boxer", "W",       // Layout*
    // ---- Crank type enum names -------------------------------------------
    "Even fire", "Crossplane", "Odd fire (shared pin)",    // Crank*
    // ---- Valvetrain enum names -------------------------------------------
    "OHV pushrod", "SOHC", "DOHC", "Desmodromic", "Pneumatic",  // Vt*
    // ---- Valve material enum names ---------------------------------------
    "Steel", "Sodium filled", "Titanium", "Ceramic",       // Metal*
    // ---- Cam grind enum names --------------------------------------------
    "Stock", "Street", "Sport", "Race",       // Cam*
    // ---- Port work enum names --------------------------------------------
    "As cast", "Hand ported", "CNC ported",   // Port*
    // ---- Fuel kind enum names --------------------------------------------
    "Petrol 91 RON", "Petrol 95 RON", "Petrol 98 RON", "Race fuel 110", "E85",
    "Ethanol E100", "Methanol", "LPG", "CNG", "Diesel",
    "Nitromethane", "Hydrogen",               // Fuel*
    // ---- Fuel system enum names --------------------------------------------
    "Carburettor", "Port injection", "Direct injection",   // Fs*
    // ---- Cooling enum names ----------------------------------------------
    "Liquid", "Air", "Oil cooled",            // Cool*
    // ---- Oil grade enum names --------------------------------------------
    "0W-20", "5W-30", "10W-40", "15W-50", "20W-60", "10W-60 race",  // Oil*
    // ---- Charger enum names -----------------------------------------------
    "Naturally aspirated", "Turbocharger", "Roots blower", "Centrifugal blower",  // Charger*
    // ---- Header style enum names -------------------------------------------
    "Log manifold", "4-into-1 header", "Tri-Y header",
    "Per-bank collectors", "Open individual pipes",  // Hdr*
    // ---- Muffler enum names ------------------------------------------------
    "Straight through", "Chambered", "Absorption", "Quiet OEM",  // Muf*
    // ---- Phaser lock position names -----------------------------------------
    "Advanced", "Mid", "Retarded",  // Lock*
    // ---- Theme enum names -------------------------------------------------
    "Graphite", "Midnight", "Slate", "Blueprint",  // Theme*

    // ---- Assignments (graded exercises) ----------------------------------
    "ASSIGNMENTS",                             // Assignments
    "CHECK",                                   // Check
    "checking...",                             // Checking
    "EXPORT REPORT",                           // ExportReport
    "Report saved to ",                        // ReportExported
    "Could not write report",                  // ReportExportFailed
    "OBJECTIVES",                              // Objectives
    "%d/%d met",                               // ObjectivesMet
    "Changed a locked field: ",                // LockedFieldChanged
    "PASS",                                    // Pass
    "FAIL",                                    // Fail
    "target",                                  // Target
    "actual",                                  // Actual
    "SET REF",                                 // SetReference
    "CLEAR REF",                               // ClearReference
    "Kept as reference: ",                     // ReferenceKept
    "Run a dyno pull first",                   // RunDynoFirst
    "REF",                                     // ReferenceShort
    "REC",                                     // RecordingLabel
    "Saved ",                                  // RecordingSaved
    "Could not save the recording",            // RecordingFailed
    "clutch it to change gear",                // GbGrind
    "neutral",                                 // GbNeutral
    "disengaged",                              // GbDisengaged
    "slipping",                                // GbSlipping
    "locked",                                  // GbLocked
    " N m at the wheels",                      // GbAtWheels
    "stop before selecting reverse",           // GbReverseMoving
    "REVERSE GEAR",                            // ReverseGear
    "WHEELIE",                                 // LampWheelie
    "Pitch",                                   // PitchReadout
    "LOOPED",                                  // LampLooped
    "WHEELIE CONTROL",                         // WheelieControl
    "Coolant / head",                          // CoolantTemp
    "CHOKE",                                   // LampChoke
};

const char* const kIt[] = {
    // ---- Chrome / top bar ---------------------------------------------
    "EDITOR MOTORE",                          // EngineEditor
    "NOME",                                   // Name
    "APPLICA LIVE",                           // LiveApply
    "CARICO PARZIALE",                        // PartLoad
    "PROVA AL BANCO",                         // DynoPull
    "FILE",                                   // Files
    "APPLICA",                                // Apply
    "RIPRISTINA",                             // Revert
    "CHIUDI",                                 // Close
    "MOTORE",                                 // Engine
    "PRESET",                                 // Presets
    "PROGETTI",                               // Designs
    "presets/*.json",                         // PresetsAreFiles
    "preset compilati nel programma",         // PresetsCompiledIn
    "MODIFICHE NON APPLICATE",                // EditsNotApplied
    "Mappatura a carico parziale avviata",    // PartLoadMapStarted
    "Prova al banco avviata",                 // DynoSweepStarted
    "Aperto ",                                // Opened
    "Impossibile leggere ",                   // CouldNotRead
    "Salvato ",                               // Saved
    "Impossibile scrivere ",                  // CouldNotWrite
    "Trascina un cursore, o usa la rotella su un controllo. Maiusc per passi fini."
    "   TAB chiude l'editor.",                // DragSliderHint

    // ---- Tabs -----------------------------------------------------------
    "SCHEMA",                                 // TabLayout
    "BASAMENTO",                              // TabBottomEnd
    "TESTATA E VALVOLE",                      // TabHeadValves
    "ALIMENTAZIONE E ACCENSIONE",             // TabFuelSpark
    "RAFFREDDAMENTO E ATTRITO",               // TabOilFriction
    "ASPIRAZIONE",                            // TabInduction
    "SCARICO",                                // TabExhaust
    "TRASMISSIONE",                           // TabDrivetrain
    "COMANDI",                                // TabControls
    "ASPETTO",                                // TabAppearance
    "SCHEDA TECNICA",                         // Specification

    // ---- Layout tab -------------------------------------------------------
    "CONFIGURAZIONE",                         // Arrangement
    "SCHEMA CILINDRI",                        // CylinderLayout
    "CILINDRI",                               // Cylinders
    "ANGOLO DI BANCATA",                      // BankAngle
    "ALBERO MOTORE",                          // Crank
    "Il crossplane si addice a un V8: e' quello a dare il borbottio.",       // NoteCrossplane
    "L'accensione dispari condivide i perni, come nei bicilindrici grandi.", // NoteOddFire
    "COSA COMPORTA",                          // WhatThatGives
    "BANCATE",                                // Banks
    "INTERVALLO MEDIO DI ACCENSIONE",         // MeanFiringInterval
    "ORDINE DI ACCENSIONE",                   // FiringOrder
    "QUANDO SCOPPIA OGNI CILINDRO",           // WhenEachCylinderFires
    "Le barre sono colorate per bancata. La distanza irregolare",           // NoteBarsColoured
    "in una bancata e' quello che si sente come borbottio.",                // NoteUnevenSpacing
    "BANCATA A",                              // BankA
    "BANCATA B",                              // BankB
    "C / D",                                  // BankCD

    // ---- Bottom end tab -----------------------------------------------
    "CILINDRO",                               // Cylinder
    "ALESAGGIO",                              // Bore
    "CORSA",                                  // Stroke
    "RAPPORTO DI BIELLA",                     // RodRatio
    "RAPPORTO DI COMPRESSIONE",               // CompressionRatio
    "Corsa corta gira in alto. Corsa lunga tira in basso.",                 // NoteShortStroke
    "MASSE IN MOVIMENTO",                     // MovingMass
    "MASSA ALTERNATA",                        // ReciprocatingMass
    "INERZIA VOLANO",                         // FlywheelInertia
    "RISULTATO",                              // Result
    "CILINDRATA",                             // Displacement
    "PER CILINDRO",                           // PerCylinder
    "ALESAGGIO / CORSA",                      // BoreOverStroke
    "LUNGHEZZA BIELLA",                       // RodLength
    "VELOCITA' PISTONE AL LIMITATORE",        // PistonSpeedAtRedline
    "Sopra i 25 m/s circa, nulla dura a lungo.",                            // NoteAbove25
    "I motori di serie stanno vicino a 20 m/s al picco.",                  // NoteProductionEngines

    // ---- Head & valves tab ----------------------------------------------
    "DISTRIBUZIONE",                          // Valvetrain
    "TIPO",                                   // Type
    "MATERIALE VALVOLE",                      // ValveMaterial
    "VALVOLE ASPIRAZIONE",                    // IntakeValves
    "VALVOLE SCARICO",                        // ExhaustValves
    "DIAMETRO VALVOLA ASPIRAZIONE",           // IntakeValveSize
    "DIAMETRO VALVOLA SCARICO",               // ExhaustValveSize
    "RAPPORTO ALZATA",                        // LiftRatio
    "Piu' valvole, piu' piccole: limite %.3f dell'alesaggio.",             // NoteMoreValves
    "LAVORAZIONE CONDOTTI",                   // PortWork
    "ALBERO A CAMME",                         // Camshaft
    "PROFILO",                                // Profile
    "DURATA ASPIRAZIONE",                     // IntakeDuration
    "CENTRO ASPIRAZIONE",                     // IntakeCentreline
    "DURATA SCARICO",                         // ExhaustDuration
    "CENTRO SCARICO",                         // ExhaustCentreline
    "FASATURA VARIABILE",                     // VariableCamTiming
    "ESCURSIONE FASATORE",                    // PhaserRange
    "BLOCCO FASATORE AL MINIMO",              // PhaserLock
    "TESTE VALVOLE",                          // ValveHeads
    "ALZATA MASSIMA",                         // MaxLift
    "INTERASSE CAMME",                        // LobeSeparation
    "INCROCIO",                               // Overlap
    "IVO / IVC",                              // IvoIvc
    "EVO / EVC",                              // EvoEvc
    "GALLEGGIAMENTO VALVOLE",                 // ValveFloat
    "Sotto il limitatore le valvole smettono di seguire la camma.",         // NoteValvesStopFollowing

    // ---- Fuel & spark tab -------------------------------------------------
    "CARBURANTE",                             // Fuel
    "SISTEMA",                                // System
    "AFR STECHIOMETRICO",                     // StoichiometricAfr
    "ENERGIA",                                // Energy
    "Accensione per compressione: niente farfalla, niente candela.",       // NoteCompressionIgnition
    "Il pedale dosa il carburante; la carica si autoaccende.",             // NotePedalMeters
    "MISCELA",                                // Mixture
    "LAMBDA, CARICO LEGGERO",                 // LambdaLightLoad
    "LAMBDA, PIENO CARICO",                   // LambdaFullLoad
    "AFR LEGGERO / PIENO",                    // AfrLightFull
    "Sotto 1.00 e' ricca. L'arricchimento a pieno carico",                 // NoteBelow1
    "tiene bassi temperatura di picco e detonazione.",                    // NoteEnrichment
    "INIEZIONE",                              // Injection
    "ACCENSIONE",                             // Ignition
    "INIEZIONE AL MINIMO",                    // InjectionAtIdle
    "ANTICIPO AL MINIMO",                     // AdvanceAtIdle
    "INIEZIONE IN REGIME",                    // InjectionAtSpeed
    "ANTICIPO IN REGIME",                     // AdvanceAtSpeed
    "EXTRA A CARICO LEGGERO",                 // ExtraOnLightLoad
    "DURATA COMBUSTIONE",                     // BurnDuration
    "RITARDO ACCENSIONE",                     // IgnitionDelay
    "EFFICIENZA COMBUSTIONE",                 // CombustionEfficiency
    "CONTROLLO DETONAZIONE",                  // KnockControl
    "La centralina ritarda l'anticipo quando sente detonazione.",         // NoteEcuPulls
    "Nessun sensore di detonazione: alzare la compressione con cautela.",  // NoteNoKnockSensor
    "LIMITI",                                 // Limits
    "LIMITATORE",                             // Redline
    "REGIME MINIMO",                          // IdleSpeed

    // ---- Cooling, oil & friction tab ---------------------------------
    "RAFFREDDAMENTO",                         // Cooling
    "Il raffreddamento ad aria porta le pareti camera molto piu' calde,",   // NoteAirCooling
    "il che costa densita' di carica e quindi potenza per litro.",         // NoteCostsChargeDensity
    "OLIO",                                   // Oil
    "GRADAZIONE",                             // Grade
    "TEMPERATURA DI ESERCIZIO",               // RunningTemperature
    "TEMPERATURA ALL'AVVIO",                  // TemperatureAtStart
    "L'olio denso costa potenza e crea pressione;",                       // NoteThickOil
    "l'olio fluido la restituisce, ma finisce quando e' caldo.",          // NoteThinOil
    "Avvio a freddo: l'attrito cala mentre l'olio si scalda.",             // NoteStartCold
    "PERDITE MECCANICHE",                     // MechanicalLosses
    "SCALA ATTRITO",                          // FrictionScale
    "CARICO ACCESSORI",                       // AccessoryDrag
    "Alternatore, pompe, servosterzo, climatizzatore.",                    // NoteAlternator
    "ATTRITO DISTRIBUZIONE",                  // ValvetrainDrag
    "DA",                                     // From
    "Una testa ad aste spinge piu' di una a bicchierotto;",                // NotePushrodHead
    "una desmodromica spinge ancora di piu', e non galleggia mai.",       // NoteDesmoDrags

    // ---- Induction tab ------------------------------------------------
    "COLLETTORE",                             // Manifold
    "DIAMETRO FARFALLA",                      // ThrottleBore
    "VOLUME PLENUM",                          // PlenumVolume
    "LUNGHEZZA CONDOTTO",                     // RunnerLength
    "DIAMETRO CONDOTTO",                      // RunnerDiameter
    "L'ONDA TORNA DOPO",                      // WaveReturnsAfter
    "Il condotto aiuta quando la sua eco torna mentre",                    // NoteRunnerHelps
    "l'aspirazione e' ancora aperta, quindi confronta con",                // NoteInletDuration
    "la durata aspirazione. Lungo riempie in basso, corto in alto.",       // NoteLongFills
    "SOVRALIMENTAZIONE",                      // ForcedInduction
    "PRESSIONE SOVRALIMENTAZIONE",            // Boost
    "ENTRA IN SPINTA DA",                     // OnSongFrom
    "TEMPO DI RISPOSTA",                      // SpoolTime
    "INTERCOOLER",                            // Intercooler
    "Una turbina e' libera di girare, ma costa contropressione.",         // NoteTurbineFree
    "Un compressore volumetrico e' istantaneo; lo paga l'albero motore.",  // NoteBlowerInstant
    "Quella sovralimentazione su quella compressione detonera'.",         // NoteBoostDetonate
    "Aspirazione naturale: viene tutto dalla camma,",                     // NoteNaturallyAspirated1
    "dai condotti e dai tubi.",                // NoteNaturallyAspirated2

    // ---- Exhaust tab --------------------------------------------------------
    "COLLETTORE DI SCARICO",                  // Header
    "STILE",                                  // Style
    "LUNGHEZZA PRIMARIO",                     // PrimaryLength
    "DIAMETRO PRIMARIO",                      // PrimaryDiameter
    "VOLUME COLLETTORE",                      // CollectorVolume
    "Il primario fa scavenging quando la sua eco arriva dentro",           // NotePrimaryScavenges
    "l'incrocio - che qui e' di %.0f gradi.",  // NoteOverlapHere
    "SILENZIAMENTO",                          // Silencing
    "MARMITTA",                               // Muffler
    "Una marmitta limita oltre a silenziare, quindi una",                  // NoteMufflerRestricts
    "silenziosa costa davvero potenza ai regimi alti.",                   // NoteMufflerRestricts2
    "COME SI SENTE",                          // HowThisIsHeard
    "Ogni cilindro ha il proprio tubo primario, e",                       // NoteEachCylinder
    "sono sommati per bancata - quindi lo stile del collettore",           // NoteSummedPerBank
    "e l'ordine di accensione si sentono, non sono solo numeri.",         // NoteHeaderAudible

    // ---- Drivetrain tab -------------------------------------------------
    "CAMBIO",                                 // Gearbox
    "MARCE",                                  // Gears
    "MARCIA",                                 // GearWord
    "RAPPORTO AL PONTE",                      // FinalDrive
    "VEICOLO",                                // Vehicle
    "MASSA",                                  // Mass
    "AREA RESISTENZA Cx x A",                 // DragAreaLabel
    "RAGGIO RUOTA",                           // WheelRadius
    "ADERENZA PNEUMATICI",                    // TyreGrip
    "PESO SULLE RUOTE MOTRICI",               // WeightOnDrivenWheels
    "TRAZIONE POSTERIORE",                    // RearWheelDrive
    "ALTEZZA BARICENTRO / PASSO",             // CgHeightWheelbase
    "Quanto peso si sposta sull'asse motrice",                             // NoteHowMuchWeight
    "in accelerazione. Zero disabilita il trasferimento.",                 // NoteZeroDisables
    "INERZIA RUOTA",                          // WheelInertia
    "EFFICIENZA TRASMISSIONE",                // TransmissionEfficiency
    "COPPIA FRENANTE",                        // BrakeTorque
    "FRIZIONE",                               // Clutch
    "CAPACITA' FRIZIONE",                     // ClutchCapacity
    "TUTTA INNESTATA SOTTO",                  // FullyHomeBelow
    "SI STACCA SOPRA",                        // LetsGoAbove
    "L'escursione tra i due e' il punto di attacco:",                     // NoteTravelBetween
    "una banda piu' larga e' piu' facile da dosare in partenza.",         // NoteWiderBand
    "CAMBIERA' SOPRA",                        // WillShiftAbove
    "AL LIMITATORE",                          // AtTheLimiter
    "VELOCITA' MASSIMA, LIMITATA DALL'ARIA",  // TopSpeedDragLimited
    "Una marcia piu' lunga di questa e' una overdrive, non",              // NoteTallerTopGear
    "piu' velocita'.",                         // NoteMoreSpeed
    "prova il banco",                         // RunTheDyno

    // ---- Controls tab -----------------------------------------------------
    "DISPOSITIVO",                            // Device
    "COLLEGATO",                              // Connected
    "nulla collegato",                        // NothingPluggedIn
    "La tastiera guida l'auto da sola:",                                   // NoteKeyboardDrives
    "W acceleratore, GIU' freno, C frizione, S motorino.",                 // NoteWThrottle
    "IN USO",                                 // Driving
    "USA QUESTO",                             // UseThis
    "Ora si guida con ",                      // NowDrivingWith
    " - salvato",                             // SavedDash
    " - impossibile salvare controls.json",   // CouldNotSaveControls
    "pad ",                                   // Pad
    " assi, ",                                // AxesSuffix
    " pulsanti",                              // ButtonsSuffix
    "Cambiare ricostruisce le associazioni per quel dispositivo, perche' un",  // NoteSwitchingRebuilds
    "asse su un quadrante non e' lo stesso di uno su una levetta.",        // NoteAxisOnThrottle
    "ASSOCIAZIONI",                           // Bindings
    "caricate da controls.json",              // LoadedFromControls
    "indovinate dal dispositivo",             // GuessedFromDevice
    "RIASSOCIA, poi muovi il controllo desiderato.",                       // NoteRebind
    "muovilo ora...",                         // MoveItNow
    "ANNULLA",                                // Cancel
    "RIASSOCIA",                              // Rebind
    "CANCELLA",                               // Clear
    "SENSAZIONE",                             // Feel
    "ZONA MORTA",                             // DeadZone
    "CURVA CORSA FRIZIONE",                   // ClutchTravelShape
    "Una levetta e' molto piu' corta di un pedale frizione.",             // NoteStickFar
    "Sopra 1 il punto di attacco si allarga su piu' corsa.",              // NoteAbove1BitePoint
    "SALVA ASSOCIAZIONI",                     // SaveBindings
    "Comandi salvati in ",                    // ControlsSavedTo
    "USA PREDEFINITI",                        // UseDefaults
    "Associazioni ripristinate a come appare il dispositivo",              // BindingsResetTo
    "salvato",                                // SavedFlash
    "COSA RILEVA IL DISPOSITIVO",             // WhatDeviceReports
    "PULSANTI",                               // Buttons

    // ---- Appearance tab ---------------------------------------------------
    "INTERFACCIA",                            // Interface
    "TEMA",                                   // Theme
    "TONALITA' ACCENTO",                      // AccentHue
    "TONO BLOCCO",                            // BlockShade
    "FINITURA MOTORE",                        // EngineFinish
    "TONALITA' COPERCHIO CAMME",              // CamCoverHue
    "SATURAZIONE COPERCHIO CAMME",            // CamCoverSaturation
    "VISTE",                                  // Views
    "SEZIONE CILINDRO",                       // CylinderCutaway
    "MOTORE DALL'ALTO",                       // EngineFromAbove
    "L'aspetto si applica subito; non e' fisica.",                        // NoteAppearanceApplies
    "LINGUA",                                 // Language
    "ENGLISH",                                // LanguageEnglish
    "ITALIANO",                               // LanguageItalian

    // ---- Sidebar ----------------------------------------------------------
    "BANCO PROVA",                            // Dynamometer
    "POTENZA MASSIMA",                        // PeakPower
    "COPPIA MASSIMA",                         // PeakTorque
    "RESA SPECIFICA",                         // SpecificOutput
    "ALESAGGIO x CORSA",                      // BoreXStroke
    "COMPRESSIONE",                           // Compression
    "VALVOLE",                                // Valves
    "CAMME",                                  // CamReadout
    "ASPIRAZIONE",                            // InductionReadout
    "aspirazione naturale",                   // NaturallyAspirated
    "CARBURANTE",                             // FuelReadout
    "OLIO",                                   // OilReadout
    "SCARICO",                                // ExhaustReadout
    "RAFFREDDAMENTO",                         // CoolingReadout
    "ECO ONDA ASP / SCAR",                    // WaveEchoInEx

    // ---- Charts -----------------------------------------------------------
    "misurazione...",                         // Measuring
    "nessuna prova ancora - premi PROVA AL BANCO",                        // NoSweepYet
    "mappatura...",                           // Mapping
    "nessuna mappa ancora - premi CARICO PARZIALE",                       // NoMapYet
    "migliore %.0f",                          // Best

    // ---- File browser -------------------------------------------------
    "FILE MOTORE",                            // EngineFiles
    "AGGIORNA",                               // Refresh
    "NOME FILE",                              // FileName
    "APRI",                                   // Open
    "SALVA",                                  // Save
    "CONFERMA",                               // Confirm
    "ELIMINA",                                // Delete
    "Elimina ",                               // DeleteWord
    "Eliminato ",                             // DeletedX
    "Impossibile eliminare ",                 // CouldNotDeleteX
    "? Premi di nuovo.",                      // DeleteConfirmPrompt
    "Seleziona prima un file",                // SelectFileFirst
    "NUOVA CARTELLA",                         // NewFolder
    "Creato ",                                // CreatedX
    "Impossibile creare ",                    // CouldNotCreateX

    // ---- Main HUD -------------------------------------------------------
    "ALZATA VALVOLA / ANGOLO MANOVELLA",      // ValveLiftCrankAngle
    "rpm",                                    // Rpm
    "TRASMISSIONE",                           // Transmission
    "VELOCITA'",                              // RoadSpeed
    "PEDALE FRIZIONE",                        // ClutchPedal
    "ATTACCO",                                // Clamp
    "PRESSIONE CILINDRO / ANGOLO MANOVELLA",  // CylinderPressureCrankAngle
    "FORMA D'ONDA SCARICO",                   // ExhaustWaveform
    "DETONAZ.",                               // LampKnock
    "GALLEGG.",                               // LampFloat
    "OLIO",                                   // LampOil
    "FREDDO",                                 // LampCold
    "BOOST",                                  // LampBoost
    "STALLO",                                 // LampStall
    "SLITTA",                                 // LampSpin
    "STRIDE",                                 // LampGrind
    "LIMITE",                                 // LampLimit
    "SEZIONE MOTORE",                         // EngineSection
    "USCITA",                                 // Output
    "ACCELERATORE",                           // Throttle
    "FRENO",                                  // Brake
    "ACCENSIONE ON",                          // IgnitionOn
    "ACCENSIONE OFF",                         // IgnitionOff
    "W acceleratore   GIU' freno   C frizione   S motorino   Q/E marcia   "
    "0-8 marcia diretta   I accensione   L rallenta   R registra   TAB editor   ESC esci",  // ControlsHint
    "SCOPPIO",                                // PhasePower
    "SCARICO",                                // PhaseExhaust
    "ASPIRAZIONE",                            // PhaseIntake
    "COMPRESSIONE",                           // PhaseCompression
    "COLLETTORE",                             // ManifoldReadout
    "TEMP. CARICA",                           // ChargeTemp
    "RESA VOLUMETRICA",                       // VolEfficiency
    "GAS RESIDUI",                            // ResidualGas
    "PRESSIONE DI PICCO",                     // PeakPressure
    "TEMP. SCARICO",                          // ExhaustTemp
    "CONTROPRESSIONE",                        // BackPressure
    "ANTICIPO",                               // Spark
    "RITARDO DETONAZIONE",                    // KnockRetard
    "FASE CAMME",                             // CamPhase
    "ARIA / CARBURANTE",                      // AirFuel
    "LAMBDA",                                 // Lambda
    "FLUSSO CARBURANTE",                      // FuelFlow
    "BSFC",                                   // Bsfc
    "ATTRITO",                                // Friction
    "TEMP. OLIO",                             // OilTemp
    "PRESSIONE OLIO",                         // OilPressure
    "VALVOLA MINIMO",                         // IdleValve
    "SLITTAMENTO FRIZIONE",                   // ClutchSlip
    "SLITTAMENTO RUOTA",                      // WheelSlip
    "SCALA SU",                               // ShiftUpWord
    "SCALA GIU'",                             // ShiftDownWord
    "MOTORINO",                               // StarterWord
    "FOLLE",                                  // NeutralWord
    " per cilindro, ",                        // PerCylinderSuffix

    // ---- Layout enum names ----------------------------------------------
    "In linea", "V", "Piatto / boxer", "W",   // Layout*
    // ---- Crank type enum names -------------------------------------------
    "Scoppio regolare", "Crossplane", "Scoppio irregolare (perno comune)",  // Crank*
    // ---- Valvetrain enum names -------------------------------------------
    "Aste e bilancieri", "Monoalbero", "Bialbero", "Desmodromica", "Pneumatica",  // Vt*
    // ---- Valve material enum names ---------------------------------------
    "Acciaio", "Cava di sodio", "Titanio", "Ceramica",     // Metal*
    // ---- Cam grind enum names --------------------------------------------
    "Di serie", "Stradale", "Sportiva", "Corsa",           // Cam*
    // ---- Port work enum names --------------------------------------------
    "Grezzi di fusione", "Lavorati a mano", "Lavorati CNC",  // Port*
    // ---- Fuel kind enum names --------------------------------------------
    "Benzina 91 RON", "Benzina 95 RON", "Benzina 98 RON", "Carburante da corsa 110", "E85",
    "Etanolo E100", "Metanolo", "GPL", "Metano",  "Diesel",
    "Nitrometano", "Idrogeno",                // Fuel*
    // ---- Fuel system enum names --------------------------------------------
    "Carburatore", "Iniezione indiretta", "Iniezione diretta",  // Fs*
    // ---- Cooling enum names ----------------------------------------------
    "Liquido", "Aria", "A bagno d'olio",      // Cool*
    // ---- Oil grade enum names --------------------------------------------
    "0W-20", "5W-30", "10W-40", "15W-50", "20W-60", "10W-60 corsa",  // Oil*
    // ---- Charger enum names -----------------------------------------------
    "Aspirazione naturale", "Turbocompressore", "Compressore Roots", "Compressore centrifugo",  // Charger*
    // ---- Header style enum names -------------------------------------------
    "Collettore a raccolta", "Collettore 4-in-1", "Collettore Tri-Y",
    "Collettori per bancata", "Tubi individuali aperti",  // Hdr*
    // ---- Muffler enum names ------------------------------------------------
    "Diretta", "A camere", "Ad assorbimento", "Silenziata di serie",  // Muf*
    // ---- Phaser lock position names -----------------------------------------
    "Anticipato", "Intermedio", "Ritardato",  // Lock*
    // ---- Theme enum names -------------------------------------------------
    "Grafite", "Notte", "Ardesia", "Cianografia",  // Theme*

    // ---- Assignments (graded exercises) ----------------------------------
    "ESERCITAZIONI",                           // Assignments
    "VERIFICA",                                // Check
    "verifica in corso...",                    // Checking
    "ESPORTA REPORT",                          // ExportReport
    "Report salvato in ",                      // ReportExported
    "Impossibile scrivere il report",          // ReportExportFailed
    "OBIETTIVI",                               // Objectives
    "%d/%d raggiunti",                         // ObjectivesMet
    "Campo bloccato modificato: ",             // LockedFieldChanged
    "SUPERATO",                                // Pass
    "NON SUPERATO",                            // Fail
    "obiettivo",                               // Target
    "attuale",                                 // Actual
    "FISSA RIF.",                              // SetReference
    "TOGLI RIF.",                              // ClearReference
    "Tenuta come riferimento: ",               // ReferenceKept
    "Prima fai una prova al banco",            // RunDynoFirst
    "RIF",                                     // ReferenceShort
    "REG",                                     // RecordingLabel
    "Salvato ",                                // RecordingSaved
    "Impossibile salvare la registrazione",    // RecordingFailed
    "premi la frizione per cambiare",          // GbGrind
    "folle",                                   // GbNeutral
    "disinnestata",                            // GbDisengaged
    "slitta",                                  // GbSlipping
    "innestata",                               // GbLocked
    " N m alle ruote",                         // GbAtWheels
    "fermati prima di mettere la retro",       // GbReverseMoving
    "RETROMARCIA",                             // ReverseGear
    "IMPENNA",                                 // LampWheelie
    "Beccheggio",                              // PitchReadout
    "RIBALTA",                                 // LampLooped
    "ANTI-IMPENNATA",                          // WheelieControl
    "Refrigerante / testa",                    // CoolantTemp
    "STARTER",                                 // LampChoke
};

static_assert(sizeof(kEn) / sizeof(kEn[0]) == static_cast<std::size_t>(Str::Count),
             "kEn is missing or has extra entries versus the Str enum");
static_assert(sizeof(kIt) / sizeof(kIt[0]) == static_cast<std::size_t>(Str::Count),
             "kIt is missing or has extra entries versus the Str enum");

Lang g_lang = Lang::English;

} // namespace

void setLanguage(Lang l) { g_lang = l; }
Lang language() { return g_lang; }

const char* tr(Str id) {
    const auto i = static_cast<std::size_t>(id);
    return (g_lang == Lang::Italian ? kIt : kEn)[i];
}

} // namespace ui
