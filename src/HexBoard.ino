// @readme
/*
    HexBoard
    Copyright 2022-2025 Jared DeCook and Zach DeCook
    with help from Nicholas Fox
    Licensed under the GNU GPL Version 3.

    Hardware information:
      Generic RP2040 running at 133MHz with 16MB of flash
    (stock clock: the 250MHz overclock froze core 0 under
    piezo PWM switching; see the Makefile and developer guide)
      Board options: 8MB sketch / 8MB FS, Adafruit TinyUSB, Generic SPI /4 boot2
        https://github.com/earlephilhower/arduino-pico
      Additional board manager URL:
        https://github.com/earlephilhower/arduino-pico/releases/download/global/package_rp2040_index.json

    Compilation instructions:
      Using arduino-cli...
        # Download the board index
        arduino-cli --additional-urls=https://github.com/earlephilhower/arduino-pico/releases/download/global/package_rp2040_index.json core update-index
        # Install the core for rp2040
        arduino-cli --additional-urls=https://github.com/earlephilhower/arduino-pico/releases/download/global/package_rp2040_index.json core download rp2040:rp2040
        arduino-cli --additional-urls=https://github.com/earlephilhower/arduino-pico/releases/download/global/package_rp2040_index.json core install rp2040:rp2040
        # Install libraries
        arduino-cli lib install "MIDI library"
        arduino-cli lib install "Adafruit NeoPixel"
        arduino-cli lib install "U8g2" # dependency for GEM
        arduino-cli lib install "Adafruit GFX Library" # dependency for GEM
        arduino-cli lib install "GEM"
        sed -i 's@#include "config/enable-glcd.h"@//\0@g' ~/Arduino/libraries/GEM/src/config.h # remove dependency from GEM - I think this is unnecessary now.
        # Run Make to build the firmware
        make
    ---------------------------
    New to programming Arduino?
    ---------------------------
    Coding the Hexboard is, basically, done in C++.

    When the HexBoard is plugged in, it runs
    void setup() and void setup1(), then
    runs void loop() and void loop1() on an
    infinite loop until the HexBoard powers down.
    There are two cores running independently.
    You can pretend that the compiler tosses
    these two routines inside an int main() for
    each processor.

    To #include libraries, the Arduino
    compiler expects them to be installed from
    a centralized repository. You can also bring
    your own .h / .cpp code but it must be saved
    in "/src/____/___.h" to be valid.

    We found this really annoying so to the
    extent possible we have consolidated
    this code into one single .ino sketch file.
    However, the code is sectioned into something
    like a library format for each feature
    of the HexBoard, so that if the code becomes
    too long to manage in a single file in the
    future, it is easier to air-lift parts of
    the code into a library at that point.
  */

// @init
#include <Arduino.h>  // this is necessary to talk to the Hexboard!
#include <Wire.h>     // this is necessary to connect with I2C devices (such as the oled display)
constexpr byte SDAPIN = 16;
constexpr byte SCLPIN = 17;
#include <GEM_u8g2.h>  // library of code to create menu objects on the B&W display
#include <algorithm>
#include <array>
#include <atomic>
#include <cstdio>
#include <cstring>
#if defined(ARDUINO_ARCH_RP2040) //This is to enable RAM functions on the RP2040 specifically in case we port this to other architectures later
#include <hardware/flash.h>     // to access the __not_in_flash_func
#define RAM_FUNC(name) __not_in_flash_func(name) // macro to keep code clean - use RAM_FUNC(yourFunctionName) to have it run from RAM
#else
#define RAM_FUNC(name) name // do nothing on other architectures
#endif
#include <cmath>
#include <new>         // placement new (rebuild GEMSelect option lists in place)
#include <numeric>     // need that GCD function, son
#include <string>      // standard C++ library string classes (use "std::string" to invoke it); these do not cause the memory corruption that Arduino::String does.
#include <limits>
#include <queue>       // standard C++ library construction for various FIFO pools (use "std::queue" to invoke it)
#include <vector>
#include "LittleFS.h"  // code to use a portion of the 16MB flash chip space as a file system
#include "pico/time.h" // Allows me to set delays that don't disable interrupts
#include "hardware/structs/sio.h" // For fast GPIO read/write
#include "hardware/watchdog.h" // hard-fault capture and reboot-instead-of-hang
#include "hardware/vreg.h"     // core-voltage control for the validated overclock
/*
    Optional overclock: build with -DOVERCLOCK_KHZ=250000 to raise the
    system clock at boot AFTER bumping the core voltage to 1.25 V.
    The plain 250 MHz FQBN overclock at default voltage froze core 0
    under piezo PWM switching (see the Makefile notes); the voltage
    bump is the candidate fix that keeps full audio-ISR headroom for
    high polyphony. Requires hardware validation with the buzzer.
  */
#ifndef OVERCLOCK_KHZ
#define OVERCLOCK_KHZ 0
#endif
// Core voltage used with the overclock; override with e.g.
// -DOVERCLOCK_VREG=VREG_VOLTAGE_1_30 (the RP2040 spec ceiling).
#ifndef OVERCLOCK_VREG
#define OVERCLOCK_VREG VREG_VOLTAGE_1_25
#endif

enum class EnvelopeCommand : uint8_t;
enum class SettingKey : uint8_t;
class colorDef;
struct SynthPresetSlot;
struct GralParams;
struct GralParamsRec;
struct TuningRec;
struct LayoutRec;
struct ColorRec;
struct ScaleRec;
struct LayoutPresetRec;
struct ProfileRecord;
enum class LibType : uint8_t;

// Software-detected hardware revision.
constexpr byte HARDWARE_UNKNOWN = 0;
constexpr byte HARDWARE_V1_1 = 1;
constexpr byte HARDWARE_V1_2 = 2;
byte Hardware_Version = HARDWARE_UNKNOWN;
constexpr byte MIDI_CHANNEL_MIN = 1;
constexpr byte MIDI_CHANNEL_MAX = 16;
constexpr byte MIDI_CHANNEL_COUNT = MIDI_CHANNEL_MAX - MIDI_CHANNEL_MIN + 1;
constexpr byte MPE_CHANNEL_MIN = 2;
constexpr int32_t MIDI_NOTES_PER_CHANNEL = 128;

bool isValidMidiChannel(byte channel) {
  return (channel >= MIDI_CHANNEL_MIN) && (channel <= MIDI_CHANNEL_MAX);
}

// @helpers
//might be redundant
std::vector<byte> pressedKeyIDs = {};
std::array<std::vector<uint8_t>, 128> midiNoteToHexIndices = {};

void updateEnvelopeParamsFromSettings();
void updateEffectEnvelopeParamsFromSettings();
void updateEffectEnvelopeParamsFromSettings(uint8_t envelopeIndex);
void updateArpeggiatorTiming();
void updateMetronomeTiming();
void metronomeModeChanged();
void runMetronome();
inline bool RAM_FUNC(metronomeBrightnessSelected)();
inline bool RAM_FUNC(metronomeSideButtonsSelected)();
inline bool RAM_FUNC(metronomeVisualFlashActive)();
void refreshMidiRouting();
void writeProfileSlot(uint8_t slot);
void load_synth_presets();
void save_synth_presets();
void saveSynthPresetToSlot(uint8_t presetIndex);
void loadSynthPresetFromSlot(uint8_t presetIndex);
void captureCurrentSynthPreset(SynthPresetSlot& preset);
void applySynthPresetToSettings(const SynthPresetSlot& preset);
void copyCurrentSettingsToProfile(uint8_t profileIndex);
void markSettingsDirty();
void menuHome();
void menuSynthOptionsHome();
void showOnlyValidLayoutChoices();
void showOnlyValidScaleChoices();
void updateLayoutAndRotate();
void setupHardware();
uint32_t RAM_FUNC(getLEDcode)(colorDef c);
void RAM_FUNC(applyLedCurrentLimitToFrame)();
void RAM_FUNC(resetVelocityLEDs)();
void RAM_FUNC(resetWheelLEDs)();
uint32_t RAM_FUNC(applyNotePixelColor)(byte x);
/*
    C++ returns a negative value for
    negative N % D. This function
    guarantees the mod value is always
    positive.
  */
int positiveMod(int n, int d) {
  return (((n % d) + d) % d);
}
/*
    There may already exist linear interpolation
    functions in the standard library. This one is helpful
    because it will do the weighting division for you.
    It only works on byte values since it's intended
    to blend color values together. A better C++
    coder may be able to allow automatic type casting here.
  */
byte byteLerp(byte xOne, byte xTwo, float yOne, float yTwo, float y) {
  float weight = (y - yOne) / (yTwo - yOne);
  int temp = xOne + ((xTwo - xOne) * weight);
  if (temp < xOne) { temp = xOne; }
  if (temp > xTwo) { temp = xTwo; }
  return temp;
}

/*
    A HexBoard note can travel outside the 0-127 MIDI
    note range. When that happens, we keep the note
    value within one MIDI channel and move the overflow
    into a channel offset instead.
  */
void splitExtendedMidiNote(int32_t midiIndex, int32_t& channelOffsetOut, byte& noteOut) {
  channelOffsetOut = midiIndex / MIDI_NOTES_PER_CHANNEL;
  int32_t remainder = midiIndex % MIDI_NOTES_PER_CHANNEL;
  if (remainder < 0) {
    remainder += MIDI_NOTES_PER_CHANNEL;
    channelOffsetOut -= 1;
  }
  noteOut = static_cast<byte>(remainder);
}

byte wrapMidiChannel(byte baseChannel, int32_t offset) {
  if (!isValidMidiChannel(baseChannel)) {
    baseChannel = MIDI_CHANNEL_MIN;
  }
  int32_t index = static_cast<int32_t>(baseChannel - MIDI_CHANNEL_MIN) + offset;
  index %= MIDI_CHANNEL_COUNT;
  if (index < 0) {
    index += MIDI_CHANNEL_COUNT;
  }
  return static_cast<byte>(index + MIDI_CHANNEL_MIN);
}

void mapExtendedMidiNote(int32_t midiIndex, byte baseChannel, byte& noteOut, byte& channelOut) {
  int32_t channelOffset = 0;
  splitExtendedMidiNote(midiIndex, channelOffset, noteOut);
  channelOut = wrapMidiChannel(baseChannel, channelOffset);
}

int32_t midiChannelOffset(int32_t midiIndex) {
  int32_t channelOffset = 0;
  byte unusedNote = 0;
  splitExtendedMidiNote(midiIndex, channelOffset, unusedNote);
  return channelOffset;
}

// @defaults
/*
    This section sets default values
    for user-editable options
  */
constexpr byte MPE_MODE_AUTO = 0;
constexpr byte MPE_MODE_DISABLE = 1;
constexpr byte MPE_MODE_FORCE = 2;

byte mpeUserMode = MPE_MODE_AUTO;
bool extraMPE = false;
bool standardMidiMicrotonalActive = false;
byte standardMidiBaseChannel = 1;
byte mpeLowestChannel = 2;
byte mpeHighestChannel = 16;
bool mpeLowPriorityMode = false;
byte ledRestBrightness = 255;
byte ledDimBrightness = 255;

void clampMPEChannelRange() {
  mpeLowestChannel = std::clamp(mpeLowestChannel, MPE_CHANNEL_MIN, MIDI_CHANNEL_MAX);
  mpeHighestChannel = std::clamp(mpeHighestChannel, MPE_CHANNEL_MIN, MIDI_CHANNEL_MAX);
  if (mpeLowestChannel > mpeHighestChannel) {
    mpeHighestChannel = mpeLowestChannel;
  }
}

byte applyLEDLevel(byte value, byte level) {
  uint16_t scaled = static_cast<uint16_t>(value) * static_cast<uint16_t>(level);
  return static_cast<byte>((scaled + 127) / 255);
}

byte CC74value = 0;
byte defaultMidiChannel = 1;
byte layoutRotation = 0;
byte screenRotation = 0;  // 90-deg display offset on top of the layout base

byte arpeggiatorDivision = 32;  // denominator of whole-note duration (1/32 by default)
byte synthBPM = 120;

constexpr byte METRONOME_MODE_OFF = 0;
constexpr byte METRONOME_MODE_BEEP = 1;
constexpr byte METRONOME_MODE_BRIGHTNESS = 2;
constexpr byte METRONOME_MODE_SIDE_BUTTONS = 3;

struct MetronomeSignature {
  uint8_t beats;
  uint8_t noteValue;
};

const MetronomeSignature metronomeSignatures[] = {
  { 4, 4 },
  { 3, 4 },
  { 2, 4 },
  { 6, 8 },
  { 5, 4 },
  { 7, 8 },
  { 12, 8 }
};
constexpr uint8_t METRONOME_SIGNATURE_COUNT = sizeof(metronomeSignatures) / sizeof(metronomeSignatures[0]);

byte metronomeMode = METRONOME_MODE_OFF;
byte metronomeSignatureIndex = 0;
uint8_t metronomeBeatsPerMeasure = 4;
uint64_t metronomeBeatIntervalMicros = 500000;
uint64_t metronomeNextBeatTime = 0;
uint8_t metronomeBeatCursor = 0;
uint64_t metronomeVisualFlashUntil = 0;
bool metronomeAccent = false;

//  Keyboard layout swapping
bool mirrorLeftRight = false;
bool mirrorUpDown = false;

//  Just Intonation related global variables
byte justIntonationBPM = 60;
byte justIntonationBPM_Multiplier = 1;
bool useJustIntonationBPM = false;
bool useDynamicJustIntonation = false;

int transposeSteps = 0;
bool scaleLock = false;
bool perceptual = true;
byte animationFPS = 32;  // actually frames per 2^20 microseconds. close enough to 30fps

byte wheelMode = 0;  // standard vs. fine tune mode
byte modSticky = 0;
byte pbSticky = 0;
byte velSticky = 1;
int modWheelSpeed = 8;
int pbWheelSpeed = 1024;
int velWheelSpeed = 8;

uint8_t envelopeAttackIndex = 2;
uint8_t envelopeHoldIndex = 0;
uint8_t envelopeDecayIndex = 3;
uint8_t envelopeSustainLevel = 127;
uint8_t envelopeReleaseIndex = 3;
constexpr uint8_t SYNTH_FX_ENVELOPE_COUNT = 2;
std::array<uint8_t, SYNTH_FX_ENVELOPE_COUNT> effectEnvelopeAttackIndex = { 0, 0 };
std::array<uint8_t, SYNTH_FX_ENVELOPE_COUNT> effectEnvelopeHoldIndex = { 0, 0 };
std::array<uint8_t, SYNTH_FX_ENVELOPE_COUNT> effectEnvelopeDecayIndex = { 0, 0 };
std::array<uint8_t, SYNTH_FX_ENVELOPE_COUNT> effectEnvelopeSustainLevel = { 0, 0 };
std::array<uint8_t, SYNTH_FX_ENVELOPE_COUNT> effectEnvelopeReleaseIndex = { 0, 0 };

constexpr byte SYNTH_OFF = 0;
constexpr byte SYNTH_MONO = 1;
constexpr byte SYNTH_ARPEGGIO = 2;
constexpr byte SYNTH_POLY = 3;
byte playbackMode = SYNTH_OFF;

constexpr byte WAVEFORM_SINE = 0;
constexpr byte WAVEFORM_STRINGS = 1;
constexpr byte WAVEFORM_CLARINET = 2;
constexpr byte WAVEFORM_HYBRID = 7;
constexpr byte WAVEFORM_SQUARE = 8;
constexpr byte WAVEFORM_SAW = 9;
constexpr byte WAVEFORM_TRIANGLE = 10;
byte currWave = WAVEFORM_HYBRID;

constexpr byte SYNTH_DRIVE_OFF = 0;
constexpr byte SYNTH_DRIVE_WARM = 1;
constexpr byte SYNTH_DRIVE_EDGE = 2;
constexpr byte SYNTH_DRIVE_DIRTY = 3;
byte synthDrive = SYNTH_DRIVE_OFF;

constexpr byte SYNTH_MOD_TARGET_TONE = 0;
constexpr byte SYNTH_MOD_TARGET_VIBRATO = 1;
constexpr byte SYNTH_MOD_TARGET_PITCH = 2;
byte synthModTarget = SYNTH_MOD_TARGET_TONE;
constexpr uint8_t SYNTH_MOD_AMOUNT_FULL = 127;
byte synthModAmount = SYNTH_MOD_AMOUNT_FULL;
std::array<uint8_t, SYNTH_FX_ENVELOPE_COUNT> effectEnvelopeTarget = { SYNTH_MOD_TARGET_VIBRATO, SYNTH_MOD_TARGET_PITCH };
constexpr uint8_t SYNTH_FX_AMOUNT_OFF = 127;
constexpr uint8_t SYNTH_FX_AMOUNT_FULL = 254;
std::array<uint8_t, SYNTH_FX_ENVELOPE_COUNT> effectEnvelopeAmount = { SYNTH_FX_AMOUNT_FULL, SYNTH_FX_AMOUNT_FULL };

constexpr byte SYNTH_VIBRATO_SPEED_DEFAULT = 5;  // 6 Hz in the 1..12 Hz table.
byte synthVibratoSpeed = SYNTH_VIBRATO_SPEED_DEFAULT;

constexpr byte RAINBOW_MODE = 0;
constexpr byte TIERED_COLOR_MODE = 1;
constexpr byte ALTERNATE_COLOR_MODE = 2;
constexpr byte RAINBOW_OF_FIFTHS_MODE = 3;
constexpr byte PIANO_ALT_COLOR_MODE = 4;
constexpr byte PIANO_COLOR_MODE = 5;
constexpr byte PIANO_INCANDESCENT_COLOR_MODE = 6;
constexpr byte DIATONIC_COLOR_MODE = 7;
constexpr byte CUSTOM_COLOR_MODE = 8;  // reads the user-edited degree color table as-is
byte colorMode = RAINBOW_MODE;
bool bootAnimationEnabled = true;

constexpr byte ANIMATE_BUTTON = 0;
constexpr byte ANIMATE_STAR = 1;
constexpr byte ANIMATE_SPLASH = 2;
constexpr byte ANIMATE_ORBIT = 3;
constexpr byte ANIMATE_OCTAVE = 4;
constexpr byte ANIMATE_BY_NOTE = 5;
constexpr byte ANIMATE_BEAMS = 6;
constexpr byte ANIMATE_SPLASH_REVERSE = 7;
constexpr byte ANIMATE_STAR_REVERSE = 8;
constexpr byte ANIMATE_MIDI_IN = 9;
constexpr byte ANIMATE_NONE = 10;
byte animationType = ANIMATE_BUTTON;

constexpr byte LED_TEST_OFF = 0;
constexpr byte LED_TEST_RED = 1;
constexpr byte LED_TEST_GREEN = 2;
constexpr byte LED_TEST_BLUE = 3;
constexpr byte LED_TEST_WHITE = 4;
byte ledTestMode = LED_TEST_OFF;

constexpr byte BRIGHT_MAX = 255;
constexpr byte BRIGHT_HIGH = 210;
constexpr byte BRIGHT_MID = 180;
constexpr byte BRIGHT_LOW = 150;
constexpr byte BRIGHT_DIM = 110;
constexpr byte BRIGHT_DIMMER = 70;
constexpr byte BRIGHT_DARK = 50;     // BRIGHT_DIMMEST
constexpr byte BRIGHT_DARKER = 34;   // Lowest brightness before backlight shuts down
constexpr byte BRIGHT_FAINT = 33;    // Highest brightness before backlight turns on
constexpr byte BRIGHT_FAINTER = 24;  // Lowest brightness before any highlighted button is lit in all color modes
constexpr byte BRIGHT_OFF = 0;
byte globalBrightness = BRIGHT_DIM;

constexpr byte LED_CURRENT_LIMIT_OFF = 0;
constexpr byte LED_CURRENT_LIMIT_250MA = 1;
constexpr byte LED_CURRENT_LIMIT_500MA = 2;
constexpr byte LED_CURRENT_LIMIT_750MA = 3;
constexpr byte LED_CURRENT_LIMIT_1000MA = 4;
constexpr byte LED_CURRENT_LIMIT_1500MA = 5;
constexpr byte LED_CURRENT_LIMIT_2000MA = 6;
constexpr byte LED_CURRENT_LIMIT_3000MA = 7;
constexpr byte LED_CURRENT_LIMIT_MAX_MODE = LED_CURRENT_LIMIT_3000MA;

// Default lowered from 1.5 A to 500 mA (USB2 budget) on this branch: on
// weak USB hosts (PC front-panel ports, hubs) the higher budgets let LED
// current sag 5V into audible supply ripple on both audio outputs and,
// with the buzzer added, brownout resets (validated on a V1.2 board,
// 2026-07). Keep in sync with factoryDefaults[].
byte ledCurrentLimitMode = LED_CURRENT_LIMIT_500MA;
uint16_t ledCurrentLimitMilliamps = 0;

// V1.2 calibration: laptop-side USB meter readings with Diatonic / 12EDO /
// THE SUN brightness, OLED active, and the buzzer disabled. The displayed
// limit remains a USB-side target; these larger internal budgets compensate
// for the conservative WS2812 estimate while leaving buzzer/OLED headroom.
uint16_t decodeLedCurrentLimitMilliampsV12(byte limitMode) {
  switch (limitMode) {
    case LED_CURRENT_LIMIT_250MA:
      return 250;
    case LED_CURRENT_LIMIT_500MA:
      return 500;
    case LED_CURRENT_LIMIT_750MA:
      return 900;
    case LED_CURRENT_LIMIT_1000MA:
      return 1350;
    case LED_CURRENT_LIMIT_1500MA:
      return 2000;
    case LED_CURRENT_LIMIT_2000MA:
      return 3150;
    case LED_CURRENT_LIMIT_3000MA:
      return 5000;
    default:
      return 0;
  }
}

// V1.1 calibration: pure-white USB meter readings showed 0.6 A at the V1.2
// 1.5 A internal budget and 1.35 A at the V1.2 3.0 A internal budget. This
// table fits those readings so V1.1 modes land near the V1.2 actual draw.
uint16_t decodeLedCurrentLimitMilliampsV11(byte limitMode) {
  switch (limitMode) {
    case LED_CURRENT_LIMIT_250MA:
      return 600;
    case LED_CURRENT_LIMIT_500MA:
      return 1160;
    case LED_CURRENT_LIMIT_750MA:
      return 2100;
    case LED_CURRENT_LIMIT_1000MA:
      return 3150;
    case LED_CURRENT_LIMIT_1500MA:
      return 4600;
    case LED_CURRENT_LIMIT_2000MA:
      return 7100;
    case LED_CURRENT_LIMIT_3000MA:
      return 8500;
    default:
      return 0;
  }
}

uint16_t decodeLedCurrentLimitMilliamps(byte limitMode) {
  if (Hardware_Version == HARDWARE_V1_1) {
    return decodeLedCurrentLimitMilliampsV11(limitMode);
  }
  return decodeLedCurrentLimitMilliampsV12(limitMode);
}

void syncLedCurrentLimit() {
  if (ledCurrentLimitMode > LED_CURRENT_LIMIT_MAX_MODE) {
    ledCurrentLimitMode = LED_CURRENT_LIMIT_OFF;
  }
  ledCurrentLimitMilliamps = decodeLedCurrentLimitMilliamps(ledCurrentLimitMode);
}

// @microtonal
/*
    Most users will stick to playing in standard Western
    tuning, but for those looking to play microtonally,
    the Hexboard accommodates equal step tuning systems
    of any arbitrary size.
  */
/*
    Each tuning system needs to be
    pre-defined, pre-counted, and enumerated as below.
    Future editions of this sketch may enable free
    definition and smart pointer references to tuning
    presets without requiring an enumeration.
  */
#define TUNING_12EDO 0
#define TUNING_12EDO_ZETA 1
#define TUNING_17EDO 2
#define TUNING_19EDO 3
#define TUNING_22EDO 4
#define TUNING_24EDO 5
#define TUNING_31EDO 6
#define TUNING_31EDO_ZETA 7
#define TUNING_41EDO 8
#define TUNING_43EDO 9
#define TUNING_46EDO 10
#define TUNING_53EDO 11
#define TUNING_58EDO 12
#define TUNING_58EDO_ZETA 13
#define TUNING_72EDO 14
#define TUNING_72EDO_ZETA 15
#define TUNING_80EDO 16
#define TUNING_87EDO 17
#define TUNING_BP    18
#define TUNING_ALPHA 19
#define TUNING_BETA  20
#define TUNING_GAMMA 21
#define TUNINGCOUNT  22
/*
    Note names and palette arrays are allocated in memory
    at runtime. Their usable size is based on the number
    of steps (in standard tuning, semitones) in a tuning
    system before a new period is reached (in standard
    tuning, the octave). This value provides a maximum
    array size that handles almost all useful tunings
    without wasting much space.
  */
#define MAX_SCALE_DIVISIONS 87
/*
    A dictionary of musical scales is defined in the code.
    A scale is tied to one tuning system, with the exception
    of "no scale" (i.e. every note is part of the scale).
    "No scale" is tied to this value "ALL_TUNINGS" so it can
    always be chosen in the menu.
  */
#define ALL_TUNINGS 255
/*
    MIDI notes are enumerated 0-127 (7 bits).
    Values of 128-255 can be used to indicate
    command instructions for non-note buttons.
    These definitions support this function.
  */
#define CMDB 192
#define UNUSED_NOTE 255
/*
    When sending smoothly-varying pitch bend
    or modulation messages over MIDI, the
    code uses a cool-down period of about
    1/60 of a second in between messages, enough
    for changes to sound continuous without
    overloading the MIDI message queue.
  */
#define CC_MSG_COOLDOWN_MICROSECONDS 16667
// @gralMath
/*
    "Gral" refers to Erv Wilson's generalized keyboard scheme.
    A rank-2 scale structure is described by four whole numbers:
      Period    - how many unique scale degrees exist before notes repeat
      Generator - the scale degree that is stacked to build the scale
      Size      - how many generators are stacked up from the root
                  to form the nominal ("white key") scale
      Offset    - how many of those generators are stacked below the
                  root instead of above it (0 .. Size - 1)
    From these we derive the two lattice vectors that lay the scale
    isomorphically on the hex grid, and the generator-chain groups
    used to color the keys (group 0 = the nominal scale).

    Integer-only port of the MosScaleCircleComponent reference
    (ScaleStructure.cpp / Common.h), simplified: no fractional
    periods (period factors), no MODMOS chroma alterations, and no
    interactive group resizing. If those are wanted later, they hook
    into mosProperties() (period factors) and degreeGroups()
    (alterations / custom group sizes) respectively.

    Note: the reference calculateStepSizes() has copy-paste bugs in
    its Y branch (setX where setY is intended); the port below uses
    the corrected symmetric form, validated against the factory
    layout table (e.g. 12 EDO generator 7 size 7 -> Janko {1, -2}).
  */
namespace gral {

constexpr int GRAL_MAX_PERIOD = 87;  // == MAX_SCALE_DIVISIONS
constexpr int GRAL_MAX_ENTRIES = GRAL_MAX_PERIOD + 1;

struct Vectors {
  int16_t acrossSteps;  // scale steps moving one hex to the right
  int16_t dnLeftSteps;  // scale steps moving one hex down-left (= -upRightSteps)
};

// One entry per "keyboard type" (valid MOS size) for a generator/period pair.
struct MosInfo {
  uint8_t count;
  uint8_t sizes[GRAL_MAX_ENTRIES];  // ascending; last == period / gcd(period, generator)
  int16_t gx[GRAL_MAX_ENTRIES];     // generator lattice coordinate
  int16_t gy[GRAL_MAX_ENTRIES];
  int16_t px[GRAL_MAX_ENTRIES];     // period lattice coordinate
  int16_t py[GRAL_MAX_ENTRIES];
};

inline int gcdOf(int a, int b) {
  if (a < 0) a = -a;
  if (b < 0) b = -b;
  while (b != 0) {
    int t = a % b;
    a = b;
    b = t;
  }
  return a;
}

inline bool isCoprime(int a, int b) {
  return gcdOf(a, b) == 1;
}

// Modular inverse of a mod m via extended Euclid; -1 if it does not exist.
inline int modInverse(int a, int m) {
  if (m < 1) return -1;
  int t = 0, newT = 1;
  int r = m, newR = ((a % m) + m) % m;
  while (newR != 0) {
    int q = r / newR;
    int tmp = t - q * newT;
    t = newT;
    newT = tmp;
    tmp = r - q * newR;
    r = newR;
    newR = tmp;
  }
  if (r != 1) return -1;
  return ((t % m) + m) % m;
}

/*
    Continued-fraction convergents of generator/period, walked with the
    Stern-Brocot recurrence to enumerate every keyboard type (MOS size)
    with its period/generator lattice coordinates. Faithful port of
    ScaleStructure::calculateProperties(), using exact integer Euclid
    instead of the reference's floating-point continued fraction.
  */
inline bool mosProperties(int period, int generator, MosInfo& out) {
  out.count = 0;
  if (period < 2 || period > GRAL_MAX_PERIOD) return false;
  if (generator < 1 || generator >= period) return false;

  // integer continued fraction of generator/period
  uint8_t cf[GRAL_MAX_ENTRIES];
  uint8_t cfLen = 0;
  int num = generator, den = period;
  while (den != 0 && cfLen < GRAL_MAX_ENTRIES) {
    cf[cfLen++] = static_cast<uint8_t>(num / den);
    int r = num % den;
    num = den;
    den = r;
  }

  // packet = { a, b, c } = { gp, parent2, gp + parent2 }
  int ax = cf[0], ay = 1;  // gp
  int bx = 1, by = 0;      // parent2
  int cx = ax + bx, cy = ay + by;

  auto push = [&out](int pax, int pay, int pbx, int pby, int size) {
    if (out.count > 0 && out.sizes[out.count - 1] == size) return;  // seed duplicate
    if (out.count >= GRAL_MAX_ENTRIES) return;
    // generator coord = x components of (a, b); period coord = y components
    out.gx[out.count] = static_cast<int16_t>(pax);
    out.gy[out.count] = static_cast<int16_t>(pbx);
    out.px[out.count] = static_cast<int16_t>(pay);
    out.py[out.count] = static_cast<int16_t>(pby);
    out.sizes[out.count] = static_cast<uint8_t>(size);
    out.count++;
  };

  push(ax, ay, bx, by, cy);
  for (uint8_t i = 1; i < cfLen; i++) {
    for (uint8_t d = 0; d < cf[i]; d++) {
      push(ax, ay, bx, by, cy);
      int p1x = ax, p1y = ay;
      int p2x = bx, p2y = by;
      if (i % 2 == 0) {  // even index: parent1 becomes previous result
        p1x = cx;
        p1y = cy;
      } else {  // odd index: parent2 becomes previous result
        p2x = cx;
        p2y = cy;
      }
      ax = p1x;
      ay = p1y;
      bx = p2x;
      by = p2y;
      cx = ax + bx;
      cy = ay + by;
    }
  }
  return out.count > 0;
}

// Nearest valid MOS size to the desired value (ties resolve upward).
inline uint8_t snapSize(const MosInfo& info, int desired) {
  if (info.count == 0) return 0;
  uint8_t best = info.sizes[0];
  int bestDist = desired - best;
  if (bestDist < 0) bestDist = -bestDist;
  for (uint8_t i = 1; i < info.count; i++) {
    int dist = desired - info.sizes[i];
    if (dist < 0) dist = -dist;
    if (dist <= bestDist) {  // <= prefers the larger size on ties
      best = info.sizes[i];
      bestDist = dist;
    }
  }
  return best;
}

/*
    The two hex-lattice vectors for the keyboard type whose nominal
    scale has `size` notes. Corrected port of calculateStepSizes().
    Returns false if `size` is not a valid MOS size for this pair.
  */
inline bool vectorsForSize(int period, int generator, int size, Vectors& out) {
  MosInfo info;
  if (!mosProperties(period, generator, info)) return false;
  for (uint8_t i = 0; i < info.count; i++) {
    if (info.sizes[i] != size) continue;
    int gX = info.gx[i], gY = info.gy[i];
    int pX = info.px[i], pY = info.py[i];
    int x, y;
    // horizontal step (one hex to the right)
    if (pY == gY) x = period - generator;
    else if (pY == 0) x = period;
    else if (gY == 0) x = generator;
    else x = period * gY - generator * pY;
    // upward-right step
    if (pX == gX) y = period - generator;
    else if (pX == 0) y = period;
    else if (gX == 0) y = generator;
    else y = generator * pX - period * gX;
    out.acrossSteps = static_cast<int16_t>(x);
    out.dnLeftSteps = static_cast<int16_t>(-y);  // HexBoard's y axis points down-left
    return true;
  }
  return false;
}

/*
    The default color grouping follows Erv Wilson's scheme as
    implemented in the MosScaleCircleComponent reference: two candidate
    layouts of group sizes are built (a "nested" and a "complimentary"
    tiling of the accidental degrees), the lower-scoring one is kept,
    and it is arranged symmetrically about the nominal group. Group 0
    is always the `size` nominal ("white key") degrees. Ported from
    ScaleStructure::getNestedSizeGrouping / getComplimentarySizeGrouping
    / useSuggestedSizeGrouping and Symmetry.h::arrangeSymmetrically.
    All groupings are stored as indices into info.sizes[] (ascending
    valid MOS sizes, which always includes 1 so the tilings terminate).
  */
inline uint8_t gralNestedGrouping(const MosInfo& info, int period, int sizeIndex, uint8_t out[]) {
  uint8_t n = 0;
  out[n++] = static_cast<uint8_t>(sizeIndex);
  int scaleSize = info.sizes[sizeIndex];
  int notesLeft = period - scaleSize;
  int subInd = sizeIndex;
  int subSize = (scaleSize > 1) ? scaleSize : 1;
  int guard = 0;
  while (notesLeft > 0 && n < GRAL_MAX_ENTRIES && guard++ < 8 * GRAL_MAX_ENTRIES) {
    int q = (subSize > 0) ? notesLeft / subSize : 0;
    int found = -1;
    for (uint8_t i = 0; i < info.count; i++)
      if (info.sizes[i] == notesLeft) { found = i; break; }
    if (notesLeft <= subSize && found >= 0) {
      out[n++] = static_cast<uint8_t>(found);
      notesLeft = 0;
    } else if (q >= 2) {
      int numToAdd = (notesLeft % subSize == 0) ? q : (q - (q % 2));
      for (int a = 0; a < numToAdd && n < GRAL_MAX_ENTRIES; a++) {
        out[n++] = static_cast<uint8_t>(subInd);
        notesLeft -= subSize;
        if (subInd > 0) {
          int stInd = subInd - 1;
          int stSize = info.sizes[stInd];
          if (stSize > 0 && notesLeft % stSize == 0) {
            int q2 = notesLeft / stSize;
            if (q2 % 2 == 0) {
              for (int qn = 0; qn < q2 && n < GRAL_MAX_ENTRIES; qn++) {
                out[n++] = static_cast<uint8_t>(stInd);
                notesLeft -= stSize;
              }
              break;
            }
          }
        }
      }
    }
    if (subInd <= 0) break;
    subSize = info.sizes[--subInd];
  }
  return n;
}
inline uint8_t gralComplimentaryGrouping(const MosInfo& info, int period, int sizeIndex, uint8_t out[]) {
  uint8_t n = 0;
  out[n++] = static_cast<uint8_t>(sizeIndex);
  int scaleSize = info.sizes[sizeIndex];
  int notesLeft = period - scaleSize;
  int subInd = sizeIndex;
  int subSize = (scaleSize > 1) ? scaleSize : 1;
  int q = (subSize > 0) ? notesLeft / subSize : 0;
  int numToAdd = (notesLeft % subSize == 0) ? q : (q - (q % 2));
  int num = 0;
  int guard = 0;
  while (notesLeft > 0 && n < GRAL_MAX_ENTRIES && guard++ < 8 * GRAL_MAX_ENTRIES) {
    if (subInd > 0) {
      int stInd = subInd - 1;
      int stSize = info.sizes[stInd];
      if (stSize > 0 && notesLeft % stSize == 0) {
        int q2 = notesLeft / stSize;
        int groupSoFar = n - 1;
        if (groupSoFar == 0 || q2 % 2 == 0) {
          for (int qn = 0; qn < q2 && n < GRAL_MAX_ENTRIES; qn++) {
            out[n++] = static_cast<uint8_t>(stInd);
            notesLeft -= stSize;
          }
          break;
        }
      }
    }
    int found = -1;
    for (uint8_t i = 0; i < info.count; i++)
      if (info.sizes[i] == notesLeft) { found = i; break; }
    if (notesLeft <= subSize && found >= 0) {
      out[n++] = static_cast<uint8_t>(found);
      notesLeft = 0;
    } else if (q >= 0 && num < numToAdd) {
      out[n++] = static_cast<uint8_t>(subInd);
      notesLeft -= subSize;
      num++;
    } else if (notesLeft > 0) {
      if (subInd <= 0) break;
      subSize = info.sizes[--subInd];
      q = (subSize > 0) ? notesLeft / subSize : 0;
      numToAdd = (notesLeft % subSize == 0) ? q : (q - (q % 2));
      num = 0;
    }
  }
  return n;
}
// Reorder group sizes so the ring reads symmetrically about the nominal
// (index 0 stays the center); falls back to the input order when a
// symmetric arrangement is impossible.
inline uint8_t gralArrangeSymmetrically(const uint8_t in[], uint8_t len, uint8_t out[]) {
  if (len == 0) return 0;
  out[0] = in[0];
  if (len == 1) return 1;
  bool isOdd = ((len - 1) % 2) != 0;
  uint8_t uv[GRAL_MAX_ENTRIES], uc[GRAL_MAX_ENTRIES];
  int u = 0;
  for (int i = 1; i < len; i++) {
    int f = -1;
    for (int k = 0; k < u; k++) if (uv[k] == in[i]) { f = k; break; }
    if (f < 0) { uv[u] = in[i]; uc[u] = 1; u++; } else uc[f]++;
  }
  if (u <= 1) { for (int i = 1; i < len; i++) out[i] = in[i]; return len; }
  int oddCount = 0, oddValIdx = -1;
  for (int k = 0; k < u; k++) if (uc[k] % 2 == 1) { oddCount++; oddValIdx = k; }
  if ((isOdd && oddCount != 1) || (!isOdd && oddCount > 0)) {
    for (int i = 1; i < len; i++) out[i] = in[i];  // not symmetric: keep order
    return len;
  }
  int oddValue = isOdd ? uv[oddValIdx] : -1;
  uint8_t sv[GRAL_MAX_ENTRIES];
  for (int k = 0; k < u; k++) sv[k] = uv[k];
  for (int a = 0; a < u; a++)
    for (int b = a + 1; b < u; b++)
      if (sv[b] > sv[a]) { uint8_t t = sv[a]; sv[a] = sv[b]; sv[b] = t; }
  if (isOdd) {
    int pos = -1;
    for (int k = 0; k < u; k++) if (sv[k] == oddValue) { pos = k; break; }
    if (pos > 0) { for (int k = pos; k > 0; k--) sv[k] = sv[k - 1]; sv[0] = static_cast<uint8_t>(oddValue); }
  }
  uint8_t sc[GRAL_MAX_ENTRIES];
  for (int k = 0; k < u; k++) {
    int f = 0;
    for (int j = 0; j < u; j++) if (uv[j] == sv[k]) { f = j; break; }
    sc[k] = uc[f];
  }
  int i = 1, valInd = u - 1, guard = 0;
  bool increment = false;
  while (i < len && guard++ < 8 * GRAL_MAX_ENTRIES) {
    int cnt = sc[valInd];
    int num = (valInd != 0) ? (cnt / 2) : cnt;
    if (valInd == 0) increment = true;
    for (int nn = 0; nn < num && i < len; nn++) out[i++] = sv[valInd];
    if (increment) valInd++; else valInd--;
    if (valInd < 0 || valInd >= u) break;
  }
  return len;
}
inline uint8_t degreeGroups(int period, int generator, int size, int offset,
                            uint8_t groupOfDegree[], uint8_t groupSizes[],
                            uint8_t maxGroups) {
  if (period < 2 || period > GRAL_MAX_PERIOD) return 0;
  if (generator < 1 || generator >= period) return 0;
  if (!isCoprime(period, generator)) return 0;
  if (size < 1 || size > period || maxGroups < 1) return 0;

  MosInfo info;
  if (!mosProperties(period, generator, info)) return 0;

  int sizeIndex = -1;
  for (uint8_t i = 0; i < info.count; i++)
    if (info.sizes[i] == size) { sizeIndex = i; break; }
  if (sizeIndex < 0) return 0;

  // pick the lower-scoring of the two candidate tilings, then arrange it
  uint8_t nested[GRAL_MAX_ENTRIES], comp[GRAL_MAX_ENTRIES];
  uint8_t nlen = gralNestedGrouping(info, period, sizeIndex, nested);
  uint8_t clen = gralComplimentaryGrouping(info, period, sizeIndex, comp);
  const uint8_t* chosen = nested;
  uint8_t chosenLen = nlen;
  int scoreN = static_cast<int>(nested[0]) - static_cast<int>(nested[nlen - 1]) + nlen;
  int scoreC = static_cast<int>(comp[0]) - static_cast<int>(comp[clen - 1]) + clen;
  if (scoreC < scoreN) { chosen = comp; chosenLen = clen; }

  uint8_t arranged[GRAL_MAX_ENTRIES];
  uint8_t count = gralArrangeSymmetrically(chosen, chosenLen, arranged);
  if (count == 0) return 0;
  if (count > maxGroups) count = maxGroups;  // clamp; tail folded into last group

  int assigned = 0;
  for (uint8_t g = 0; g < count; g++) {
    groupSizes[g] = info.sizes[arranged[g]];
    assigned += groupSizes[g];
  }
  if (assigned < period) {  // only when clamped: keep every degree colored
    groupSizes[count - 1] = static_cast<uint8_t>(groupSizes[count - 1] + (period - assigned));
  }

  int ind = 0;
  for (uint8_t g = 0; g < count; g++) {
    for (int gi = 0; gi < groupSizes[g]; gi++) {
      int pos = ((ind + gi - offset) % period + period) % period;
      int degree = (pos * generator) % period;
      groupOfDegree[degree] = g;
    }
    ind += groupSizes[g];
  }
  return count;
}

// Position of a degree along the generator chain (0 = root), or -1
// if generator and period are not coprime. Replaces per-tuning
// hand-coded circle-of-fifths tables.
inline int chainIndexOfDegree(int period, int generator, int degree) {
  int inv = modInverse(generator, period);
  if (inv < 0) return -1;
  return static_cast<int>((static_cast<long>(((degree % period) + period) % period) * inv) % period);
}

}  // namespace gral
constexpr std::array<uint32_t, 20> envelopeTimeMicrosOptions = {
  0, 5000, 10000, 15000, 20000, 30000, 50000, 75000, 100000, 150000,
  200000, 300000, 500000, 750000, 1000000, 1500000, 2000000, 2500000,
  3000000, 4000000
};
constexpr std::array<uint8_t, 10> legacyEnvelopeTimeIndexToCurrent = {
  0, 1, 2, 4, 6, 8, 10, 12, 14, 16
};
constexpr uint8_t ENVELOPE_LEVEL_SCALE_SHIFT = 7;
constexpr uint32_t envelopeAudioMaxLevel = 65535;
constexpr uint32_t envelopeMaxLevel = envelopeAudioMaxLevel << ENVELOPE_LEVEL_SCALE_SHIFT;
constexpr uint8_t ENVELOPE_MOD_VALUE_SHIFT = ENVELOPE_LEVEL_SCALE_SHIFT + 9;
constexpr uint32_t ENVELOPE_MOD_VALUE_ROUND = 1u << (ENVELOPE_MOD_VALUE_SHIFT - 1);
constexpr uint8_t ENVELOPE_RELEASE_INCREMENT_BUCKET_BITS = 8;
constexpr uint16_t ENVELOPE_RELEASE_INCREMENT_BUCKETS = 1u << ENVELOPE_RELEASE_INCREMENT_BUCKET_BITS;
constexpr uint8_t ENVELOPE_RELEASE_INCREMENT_SHIFT = 16 + ENVELOPE_LEVEL_SCALE_SHIFT - ENVELOPE_RELEASE_INCREMENT_BUCKET_BITS;

enum class EnvelopeStage : uint8_t {
  Idle,
  Attack,
  Hold,
  Decay,
  Sustain,
  Release
};

struct EnvelopeParams {
  uint32_t attackTicks = 0;
  uint32_t holdTicks = 0;
  uint32_t decayTicks = 0;
  uint32_t releaseTicks = 0;
  uint32_t attackIncrement = envelopeMaxLevel;
  uint32_t decayIncrement = envelopeMaxLevel;
  uint32_t sustainLevel = envelopeMaxLevel;
};

EnvelopeParams envelopeParams;
std::array<EnvelopeParams, SYNTH_FX_ENVELOPE_COUNT> effectEnvelopeParams;
std::array<uint16_t, ENVELOPE_RELEASE_INCREMENT_BUCKETS> envelopeReleaseIncrementByLevel = {};
std::array<std::array<uint16_t, ENVELOPE_RELEASE_INCREMENT_BUCKETS>, SYNTH_FX_ENVELOPE_COUNT> effectEnvelopeReleaseIncrementByLevel = {};
void updateEnvelopeReleaseIncrementTable(EnvelopeParams& params, std::array<uint16_t, ENVELOPE_RELEASE_INCREMENT_BUCKETS>& releaseTable);
void updateEnvelopeParamsFromValues(EnvelopeParams& params,
                                    uint8_t& attackIndex,
                                    uint8_t& holdIndex,
                                    uint8_t& decayIndex,
                                    uint8_t& sustainLevel,
                                    uint8_t& releaseIndex,
                                    std::array<uint16_t, ENVELOPE_RELEASE_INCREMENT_BUCKETS>& releaseTable);

// @layout
/*
    This section defines the different
    preset note layout options.
*/
/*
    This class provides the seed values
    needed to implement a given isomorphic
    note layout. From it, the map of buttons
    to note frequencies can be calculated.

    A layout is tied to a specific tuning.
*/
class layoutDef {
public:
  std::string name;    // limit is 17 characters for GEM menu
  bool isPortrait;     // affects orientation of the GEM menu only.
  byte hexMiddleC;     // instead of "what note is button 1", "what button is the middle"
  int8_t acrossSteps;  // defined this way to be compatible with original v1.1 firmare
  int8_t dnLeftSteps;  // defined this way to be compatible with original v1.1 firmare
  byte tuning;         // index of the tuning that this layout is designed for
};
/*
    Isomorphic layouts are defined by
    establishing where the center of the
    layout is, and then the number of tuning
    steps to go up or down for the hex button
    across or down diagonally.
  */

// NOTE: Aside from adding new layouts,
// I have also rearranged them for personal use:
// - Wicki-Hayden first, if it manages to map all notes;
// - Compressed Janko second, if it maps all notes;
// - Full Janko otherwise;
// You might want to arrange them as seems fit for release,
// including all other layouts as I didn't put them in any particular order
layoutDef layoutOptions[] = {
  { "Wicki-Hayden", 1, 64, 2, -7, TUNING_12EDO },
  { "Harmonic Table", 0, 75, -7, 3, TUNING_12EDO },
  { "Gerhard", 0, 65, -1, -3, TUNING_12EDO },
  { "Janko", 0, 65, 1, -2, TUNING_12EDO },
  { "Bosanquet-Wilson", 0, 65, -1, -1, TUNING_12EDO },
  { "Compressed Janko", 0, 65, -1, -2, TUNING_12EDO },
  { "Compr. Bosanquet", 0, 65, 1, -3, TUNING_12EDO },
  { "Accordion C-sys.", 1, 75, 2, -3, TUNING_12EDO },
  { "Accordion B-sys.", 1, 64, 1, -3, TUNING_12EDO },
  { "Chromatic", 0, 75, 12, -1, TUNING_12EDO },
  { "Full Gamut", 1, 75, 1, -9, TUNING_12EDO },

  { "Wicki-Hayden", 1, 64, 2, -7, TUNING_12EDO_ZETA },
  { "Harmonic Table", 0, 75, -7, 3, TUNING_12EDO_ZETA },
  { "Janko", 0, 65, 1, -2, TUNING_12EDO_ZETA },
  { "Bosanquet-Wilson", 0, 65, -1, -1, TUNING_12EDO_ZETA },
  { "Compressed Janko", 0, 65, -1, -2, TUNING_12EDO_ZETA },
  { "Compr. Bosanquet", 0, 65, 1, -3, TUNING_12EDO_ZETA },
  { "Gerhard", 0, 65, -1, -3, TUNING_12EDO_ZETA },
  { "Accordion C-sys.", 1, 75, 2, -3, TUNING_12EDO_ZETA },
  { "Accordion B-sys.", 1, 64, 1, -3, TUNING_12EDO_ZETA },
  { "Chromatic", 0, 75, 12, -1, TUNING_12EDO_ZETA },
  { "Full Gamut", 1, 75, 1, -9, TUNING_12EDO_ZETA },

  { "Compressed Janko", 0, 65, -1, -3, TUNING_17EDO },
  { "Compr. Bosanquet", 0, 65, 1, -4, TUNING_17EDO },
  { "Janko", 0, 65, 2, -3, TUNING_17EDO },
  { "Bosanquet-Wilson", 0, 65, -2, -1, TUNING_17EDO },
  { "Neutral Thirds A", 0, 65, -1, -2, TUNING_17EDO },
  { "Neutral Thirds B", 0, 65, 1, -3, TUNING_17EDO },
  { "Full Gamut", 1, 75, 1, -9, TUNING_17EDO },

  { "Wicki-Hayden", 1, 65, 3, -11, TUNING_19EDO },
  { "Compressed Janko", 0, 65, -2, -3, TUNING_19EDO },
  { "Compr. Bosanquet", 0, 65, 2, -5, TUNING_19EDO },
  { "Janko", 0, 65, 1, -3, TUNING_19EDO },
  { "Bosanquet-Wilson", 0, 65, -1, -2, TUNING_19EDO },
  { "Harmonic Table", 0, 75, -11, 5, TUNING_19EDO },
  { "Kleismic", 0, 65, -1, -4, TUNING_19EDO },
  { "Full Gamut", 1, 75, 1, -9, TUNING_19EDO },

  { "Compressed Janko", 0, 65, -1, -4, TUNING_22EDO },
  { "Compr. Bosanquet", 0, 65, 1, -5, TUNING_22EDO },
  { "Janko", 0, 65, 3, -4, TUNING_22EDO },
  { "Bosanquet-Wilson", 0, 65, -3, -1, TUNING_22EDO },
  { "Wicki-Hayden", 1, 64, 4, -13, TUNING_22EDO },
  { "Porcupine", 0, 65, 1, -4, TUNING_22EDO },
  { "Full Gamut", 1, 75, 1, -9, TUNING_22EDO },

  { "Janko", 0, 65, 1, -4, TUNING_24EDO },              // Maybe call it "Quartertone Janko"?
  { "Bosanquet-Wilson", 0, 65, -1, -3, TUNING_24EDO },  // Maybe call it "1/4 tone Bosanquet"?
  { "Full Gamut", 1, 75, 1, -9, TUNING_24EDO },

  { "Compressed Janko", 0, 65, -3, -5, TUNING_31EDO },
  { "Compr. Bosanquet", 0, 65, 3, -8, TUNING_31EDO },
  { "Janko", 0, 65, 2, -5, TUNING_31EDO },
  { "Bosanquet-Wilson", 0, 65, -2, -3, TUNING_31EDO },
  { "Wicki-Hayden", 1, 64, 5, -18, TUNING_31EDO },
  { "5X -13Y", 1, 64, 5, -13, TUNING_31EDO },  // Unnamed layout, between Wicki-Hayd. and compressed Janko
  { "Harmonic Table", 0, 75, -18, 8, TUNING_31EDO },
  { "Double Bosanquet", 0, 65, -1, -4, TUNING_31EDO },
  { "Anti-Double Bos.", 0, 65, 1, -5, TUNING_31EDO },
  { "Full Gamut", 1, 75, 1, -9, TUNING_31EDO },

  { "Compressed Janko", 0, 65, -3, -5, TUNING_31EDO_ZETA },
  { "Compr. Bosanquet", 0, 65, 3, -8, TUNING_31EDO_ZETA },
  { "Janko", 0, 65, 2, -5, TUNING_31EDO_ZETA },
  { "Bosanquet-Wilson", 0, 65, -2, -3, TUNING_31EDO_ZETA },
  { "Wicki-Hayden", 1, 64, 5, -18, TUNING_31EDO_ZETA },
  { "5X -13Y", 1, 64, 5, -13, TUNING_31EDO_ZETA },  // Unnamed layout, between Wicki-Hayd. and compressed Janko
  { "Harmonic Table", 0, 75, -18, 8, TUNING_31EDO_ZETA },
  { "Double Bosanquet", 0, 65, -1, -4, TUNING_31EDO_ZETA },
  { "Anti-Double Bos.", 0, 65, 1, -5, TUNING_31EDO_ZETA },
  { "Full Gamut", 1, 75, 1, -9, TUNING_31EDO_ZETA },

  { "Compressed Janko", 0, 65, -3, -7, TUNING_41EDO },
  { "Compr. Bosanquet", 0, 65, 3, -10, TUNING_41EDO },
  { "Janko", 0, 65, 4, -7, TUNING_41EDO },
  { "Bosanquet-Wilson", 0, 65, -4, -3, TUNING_41EDO },  // forty-one #1
  { "Harmonic Table", 0, 75, -24, 11, TUNING_41EDO },
  { "Wicki-Hayden", 1, 64, 7, -24, TUNING_41EDO },
  { "Gerhard", 0, 65, 3, -10, TUNING_41EDO },  // forty-one #2
  { "Baldy", 0, 65, -1, -6, TUNING_41EDO },
  { "Rodan", 1, 65, -1, -7, TUNING_41EDO },
  { "Full Gamut", 1, 75, 1, -9, TUNING_41EDO },  // forty-one #3

  { "Janko", 0, 65, 3, -7, TUNING_43EDO },
  { "Bosanquet-Wilson", 0, 65, -3, -4, TUNING_43EDO },
  { "Wicki-Hayden", 1, 64, 7, -25, TUNING_43EDO },
  { "Harmonic Table", 0, 75, -25, 11, TUNING_43EDO },
  { "Full Gamut", 0, 75, 1, -9, TUNING_43EDO },

  { "Janko", 0, 65, 5, -8, TUNING_46EDO },
  { "Bosanquet-Wilson", 0, 65, -5, -3, TUNING_46EDO },
  { "Harmonic Table", 0, 75, -27, 12, TUNING_46EDO },
  { "Echidnic", 0, 65, 5, -9, TUNING_46EDO },
  { "Full Gamut", 1, 75, 1, -9, TUNING_46EDO },

  { "Janko", 0, 65, 5, -9, TUNING_53EDO },
  { "Bosanquet-Wilson", 0, 65, -5, -4, TUNING_53EDO },
  { "Harmonic Table", 0, 75, -31, 14, TUNING_53EDO },
  { "Wicki-Hayden", 1, 64, 9, -31, TUNING_53EDO },
  { "Kleismic A", 0, 65, -8, -3, TUNING_53EDO },
  { "Kleismic B", 0, 65, -5, -3, TUNING_53EDO },
  { "Buzzard", 0, 65, -9, -1, TUNING_53EDO },
  { "Compressed Janko", 1, 65, -4, -9, TUNING_53EDO },
  { "Compr. Bosanquet", 1, 65, 4, -13, TUNING_53EDO },
  { "Full Gamut", 1, 75, 1, -9, TUNING_53EDO },

  { "Janko", 0, 64, 3, -10, TUNING_58EDO },           // Maybe call it "Quartertone Janko"?
  { "Bosanquet-Wilson", 0, 64, 3, 7, TUNING_58EDO },  // Maybe call it "Quartertone Bosanquet"?
  { "Hemififths", 0, 64, 4, -7, TUNING_58EDO },
  { "Hemififths Mirror.", 0, 64, -4, -3, TUNING_58EDO },
  { "Chromatic", 0, 64, -7, -5, TUNING_58EDO },
  { "Harmonic Table", 0, 75, -34, 15, TUNING_58EDO },
  { "Septimal H.T.", 0, 75, -34, 13, TUNING_58EDO },
  { "Diaschismic", 0, 64, 4, -9, TUNING_58EDO },
  { "4X -19Y", 0, 64, 4, -19, TUNING_58EDO },    // unnamed layout, efficient for major 7ths, 9s, #11s and so on
  { "-27X 10Y", 1, 64, -27, 10, TUNING_58EDO },  // weird but efficient layout
  { "Wicki-Hayd.(29EDO)", 1, 64, 10, -34, TUNING_58EDO },
  { "Bos.Wilson (29EDO)", 0, 65, -6, -4, TUNING_58EDO },
  { "Janko      (29EDO)", 0, 65, 6, -10, TUNING_58EDO },  // 29 EDO subset, each for two rings of fifths
  { "Tridec.H.T.(29EDO)", 0, 75, -34, 14, TUNING_58EDO },
  { "Full Gamut", 1, 75, 1, -9, TUNING_58EDO },

  { "Janko", 0, 64, 3, -10, TUNING_58EDO_ZETA },           // Maybe call it "Quartertone Janko"?
  { "Bosanquet-Wilson", 0, 64, 3, 7, TUNING_58EDO_ZETA },  // Maybe call it "1/4 tone Bosanquet"?
  { "Hemififths", 0, 64, 4, -7, TUNING_58EDO_ZETA },
  { "Hemififths Mirror.", 0, 64, -4, -3, TUNING_58EDO_ZETA },
  { "Chromatic", 0, 64, -7, -5, TUNING_58EDO_ZETA },
  { "Harmonic Table", 0, 75, -34, 15, TUNING_58EDO_ZETA },
  { "Septimal H.T.", 0, 75, -34, 13, TUNING_58EDO_ZETA },
  { "Diaschismic", 0, 64, 4, -9, TUNING_58EDO_ZETA },
  { "4X -19Y", 0, 64, 4, -19, TUNING_58EDO_ZETA },    // unnamed layout, efficient for major 7ths, 9s, #11s and so on
  { "-27X 10Y", 1, 64, -27, 10, TUNING_58EDO_ZETA },  // weird but efficient layout
  { "Wicki-Hayd.(29EDO)", 1, 64, 10, -34, TUNING_58EDO_ZETA },
  { "Bos.Wilson (29EDO)", 0, 65, -6, -4, TUNING_58EDO_ZETA },
  { "Janko      (29EDO)", 0, 65, 6, -10, TUNING_58EDO_ZETA },  // 29 EDO subset, each for two rings of fifths
  { "Tridec.H.T.(29EDO)", 0, 75, -34, 14, TUNING_58EDO_ZETA },
  { "Full Gamut", 1, 75, 1, -9, TUNING_58EDO_ZETA },

  { "Harmonic Table", 0, 75, -42, 19, TUNING_72EDO },
  { "-30X 19Y", 0, 75, -30, 19, TUNING_72EDO },  // unnamed layout. Like harmonic table but with fourths instead of fifths
  { "Miracle Mapping", 0, 65, -7, -2, TUNING_72EDO },
  { "Sept.H.T.(36EDO)", 0, 75, -42, 16, TUNING_72EDO },  // 36 EDO subset
  { "Expanded Janko", 0, 65, -1, -6, TUNING_72EDO },
  { "Full Gamut", 1, 65, 1, -9, TUNING_72EDO },

  { "Harmonic Table", 0, 75, -42, 19, TUNING_72EDO_ZETA },
  { "-30X 19Y", 0, 75, -30, 19, TUNING_72EDO_ZETA },  // unnamed layout. Like harmonic table but with fourths instead of fifths
  { "Miracle Mapping", 0, 65, -7, -2, TUNING_72EDO_ZETA },
  { "Sept.H.T.(36EDO)", 0, 75, -42, 16, TUNING_72EDO_ZETA },  // 36 EDO subset
  { "Expanded Janko", 0, 65, -1, -6, TUNING_72EDO_ZETA },
  { "Full Gamut", 1, 65, 1, -9, TUNING_72EDO_ZETA },

  { "Janko", 0, 65, 9, -14, TUNING_80EDO },             // Janko mapping is still too large to map all notes (same for 87 EDO)
  { "Bosanquet-Wilson", 0, 65, -9, -5, TUNING_80EDO },  // Same for Bosanquet-Wilson. Still usable
  { "Compressed Janko", 0, 65, -5, -14, TUNING_80EDO },
  { "Full Gamut", 1, 75, 1, -9, TUNING_80EDO },  // So far this is the only one layout that maps every note

  { "Harmonic Table", 0, 75, -51, 23, TUNING_87EDO },
  { "Janko (good 3/2)", 0, 65, 5, -14, TUNING_87EDO },
  { "Bos.W.(good 3/2)", 0, 65, -5, -9, TUNING_87EDO },
  { "Wic.Hayd.nooctave", 1, 64, 14, -51, TUNING_87EDO },  // perfect thirds at the cost of losing an octave
  { "Wic.Hayd. Pyth.", 1, 64, 15, -51, TUNING_87EDO },    // pythagorean thirds, octave is preserved, note variety decreased
  { "Janko (Good 4/3)", 0, 65, 6, -14, TUNING_87EDO },    // Less efficient but allows perfect chord inversions
  { "Bos.W.(Good 4/3)", 0, 65, -6, -8, TUNING_87EDO },
  { "Bos.W.(26EDO)", 0, 65, -9, -6, TUNING_87EDO },
  { "Janko (26EDO)", 0, 65, 9, -15, TUNING_87EDO },
  { "Full Gamut", 1, 75, 1, -9, TUNING_87EDO },

  { "Standard", 0, 65, -2, -1, TUNING_BP },
  { "Full Gamut", 1, 65, 1, -9, TUNING_BP },

  { "Harmonic Table", 0, 75, -9, 5, TUNING_ALPHA },
  { "Compressed", 0, 65, -2, -1, TUNING_ALPHA },
  { "Full Gamut", 1, 65, 1, -9, TUNING_ALPHA },

  { "Wicki-Hayden", 1, 65, 3, -11, TUNING_BETA },  // Carlos Beta has the same mappings as 19 EDO
  { "Compressed Janko", 0, 65, -2, -3, TUNING_BETA },
  { "Compr. Bosanquet", 0, 65, 2, -5, TUNING_BETA },
  { "Janko", 0, 65, 1, -3, TUNING_BETA },
  { "Bosanquet-Wilson", 0, 65, -1, -2, TUNING_BETA },
  { "Harmonic Table", 0, 75, -11, 5, TUNING_BETA },
  { "Kleismic", 0, 65, -1, -4, TUNING_BETA },
  { "Full Gamut", 1, 75, 1, -9, TUNING_BETA },

  { "Harmonic Table", 0, 75, -20, 9, TUNING_GAMMA },  // Same mappings as for 34 EDO
  { "Compressed", 0, 65, -2, -1, TUNING_GAMMA },      // Difficult to map, has two rings of fifths
  { "Full Gamut", 1, 65, 1, -9, TUNING_GAMMA }
};
const byte layoutCount = sizeof(layoutOptions) / sizeof(layoutDef);
// @scales
/*
    This class defines a scale pattern
    for a given tuning. It is basically
    an array with the number of steps in
    between each degree of the scale. For
    example, the major scale in 12EDO
    is 2, 2, 1, 2, 2, 2, 1.

    A scale is tied to a specific tuning.
  */
class scaleDef {
public:
  std::string name;
  byte tuning;
  byte pattern[MAX_SCALE_DIVISIONS];
};
scaleDef scaleOptions[] = {
  { "None", ALL_TUNINGS, { 0 } },
  // 12 EDO
  { "Major", TUNING_12EDO, { 2, 2, 1, 2, 2, 2, 1 } },
  { "Minor, Natural", TUNING_12EDO, { 2, 1, 2, 2, 1, 2, 2 } },
  { "Minor, Melodic", TUNING_12EDO, { 2, 1, 2, 2, 2, 2, 1 } },
  { "Minor, Harmonic", TUNING_12EDO, { 2, 1, 2, 2, 1, 3, 1 } },
  { "Pentatonic, Major", TUNING_12EDO, { 2, 2, 3, 2, 3 } },
  { "Pentatonic, Minor", TUNING_12EDO, { 3, 2, 2, 3, 2 } },
  { "Blues", TUNING_12EDO, { 3, 1, 1, 1, 1, 3, 2 } },
  { "Double Harmonic", TUNING_12EDO, { 1, 3, 1, 2, 1, 3, 1 } },
  { "Phrygian", TUNING_12EDO, { 1, 2, 2, 2, 1, 2, 2 } },
  { "Phrygian Dominant", TUNING_12EDO, { 1, 3, 1, 2, 1, 2, 2 } },
  { "Dorian", TUNING_12EDO, { 2, 1, 2, 2, 2, 1, 2 } },
  { "Lydian", TUNING_12EDO, { 2, 2, 2, 1, 2, 2, 1 } },
  { "Lydian Dominant", TUNING_12EDO, { 2, 2, 2, 1, 2, 1, 2 } },
  { "Mixolydian", TUNING_12EDO, { 2, 2, 1, 2, 2, 1, 2 } },
  { "Locrian", TUNING_12EDO, { 1, 2, 2, 1, 2, 2, 2 } },
  { "Whole Tone", TUNING_12EDO, { 2, 2, 2, 2, 2, 2 } },
  { "Octatonic", TUNING_12EDO, { 2, 1, 2, 1, 2, 1, 2, 1 } },
  // 17 EDO; for more: https://en.xen.wiki/w/17edo#Scales
  { "Diatonic", TUNING_17EDO, { 3, 3, 1, 3, 3, 3, 1 } },
  { "Pentatonic", TUNING_17EDO, { 3, 3, 4, 3, 4 } },
  { "Harmonic", TUNING_17EDO, { 3, 2, 3, 2, 2, 2, 3 } },
  { "Husayni Maqam", TUNING_17EDO, { 2, 2, 3, 3, 2, 1, 1, 3 } },
  { "Blues", TUNING_17EDO, { 4, 3, 1, 1, 1, 4, 3 } },
  { "Hydra", TUNING_17EDO, { 3, 3, 1, 1, 2, 3, 2, 1, 1 } },
  // 19 EDO; for more: https://en.xen.wiki/w/19edo#Scales
  { "Diatonic", TUNING_19EDO, { 3, 3, 2, 3, 3, 3, 2 } },
  { "Pentatonic", TUNING_19EDO, { 3, 3, 5, 3, 5 } },
  { "Semaphore", TUNING_19EDO, { 3, 1, 3, 1, 3, 3, 1, 3, 1 } },
  { "Negri", TUNING_19EDO, { 2, 2, 2, 2, 2, 1, 2, 2, 2, 2 } },
  { "Sensi", TUNING_19EDO, { 2, 2, 1, 2, 2, 2, 1, 2, 2, 2, 1 } },
  { "Kleismic", TUNING_19EDO, { 1, 3, 1, 1, 3, 1, 1, 3, 1, 3, 1 } },
  { "Magic", TUNING_19EDO, { 3, 1, 1, 1, 3, 1, 1, 1, 3, 1, 1, 1, 1 } },
  { "Kind-of Blues", TUNING_19EDO, { 4, 4, 1, 2, 4, 4 } },
  // 22 EDO; for more: https://en.xen.wiki/w/22edo_modes
  { "Diatonic", TUNING_22EDO, { 4, 4, 1, 4, 4, 4, 1 } },
  { "Pentatonic", TUNING_22EDO, { 4, 4, 5, 4, 5 } },
  { "Orwell", TUNING_22EDO, { 3, 2, 3, 2, 3, 2, 3, 2, 2 } },
  { "Porcupine", TUNING_22EDO, { 4, 3, 3, 3, 3, 3, 3 } },
  { "Pajara", TUNING_22EDO, { 2, 2, 3, 2, 2, 2, 3, 2, 2, 2 } },
  // 24 EDO; for more: https://en.xen.wiki/w/24edo_scales
  { "Diatonic 12", TUNING_24EDO, { 4, 4, 2, 4, 4, 4, 2 } },
  { "Diatonic Soft", TUNING_24EDO, { 3, 5, 2, 3, 5, 4, 2 } },
  { "Diatonic Neutral", TUNING_24EDO, { 4, 3, 3, 4, 3, 4, 3 } },
  { "Pentatonic (12)", TUNING_24EDO, { 4, 4, 6, 4, 6 } },
  { "Pentatonic (Haba)", TUNING_24EDO, { 5, 5, 5, 5, 4 } },
  { "Invert Pentatonic", TUNING_24EDO, { 6, 3, 6, 6, 3 } },
  { "Rast Maqam", TUNING_24EDO, { 4, 3, 3, 4, 4, 2, 1, 3 } },
  { "Bayati Maqam", TUNING_24EDO, { 3, 3, 4, 4, 2, 1, 3, 4 } },
  { "Hijaz Maqam", TUNING_24EDO, { 2, 6, 2, 4, 2, 1, 3, 4 } },
  { "8-EDO", TUNING_24EDO, { 3, 3, 3, 3, 3, 3, 3, 3 } },
  { "Wyschnegradsky", TUNING_24EDO, { 2, 2, 2, 2, 2, 1, 2, 2, 2, 2, 2, 2, 1 } },
  // 31 EDO; for more: https://en.xen.wiki/w/31edo#Scales
  { "Diatonic", TUNING_31EDO, { 5, 5, 3, 5, 5, 5, 3 } },
  { "Chromatic", TUNING_31EDO, { 3, 2, 3, 2, 3, 2, 3, 3, 2, 3, 2, 3 } },
  { "Pentatonic", TUNING_31EDO, { 5, 5, 8, 5, 8 } },
  { "Harmonic", TUNING_31EDO, { 5, 5, 4, 4, 4, 3, 3, 3 } },
  { "Mavila", TUNING_31EDO, { 5, 3, 3, 3, 5, 3, 3, 3, 3 } },
  { "Quartal", TUNING_31EDO, { 2, 2, 7, 2, 2, 7, 2, 7 } },
  { "Orwell", TUNING_31EDO, { 4, 3, 4, 3, 4, 3, 4, 3, 3 } },
  { "Neutral", TUNING_31EDO, { 4, 4, 4, 4, 4, 4, 4, 3 } },
  { "Miracle", TUNING_31EDO, { 4, 3, 3, 3, 3, 3, 3, 3, 3, 3 } },
  // 31 EDO ZETA PEAK;
  { "Diatonic", TUNING_31EDO_ZETA, { 5, 5, 3, 5, 5, 5, 3 } },
  { "Chromatic", TUNING_31EDO_ZETA, { 3, 2, 3, 2, 3, 2, 3, 3, 2, 3, 2, 3 } },
  { "Pentatonic", TUNING_31EDO_ZETA, { 5, 5, 8, 5, 8 } },
  { "Harmonic", TUNING_31EDO_ZETA, { 5, 5, 4, 4, 4, 3, 3, 3 } },
  { "Mavila", TUNING_31EDO_ZETA, { 5, 3, 3, 3, 5, 3, 3, 3, 3 } },
  { "Quartal", TUNING_31EDO_ZETA, { 2, 2, 7, 2, 2, 7, 2, 7 } },
  { "Orwell", TUNING_31EDO_ZETA, { 4, 3, 4, 3, 4, 3, 4, 3, 3 } },
  { "Neutral", TUNING_31EDO_ZETA, { 4, 4, 4, 4, 4, 4, 4, 3 } },
  { "Miracle", TUNING_31EDO_ZETA, { 4, 3, 3, 3, 3, 3, 3, 3, 3, 3 } },
  // 41 EDO; for more: https://en.xen.wiki/w/41edo#Scales_and_modes
  { "Diatonic", TUNING_41EDO, { 7, 7, 3, 7, 7, 7, 3 } },
  { "Pentatonic", TUNING_41EDO, { 7, 7, 10, 7, 10 } },
  { "Pure Major", TUNING_41EDO, { 7, 6, 4, 7, 6, 7, 4 } },
  { "5-limit Chromatic", TUNING_41EDO, { 4, 3, 4, 2, 4, 3, 4, 4, 2, 4, 3, 4 } },
  { "7-limit Chromatic", TUNING_41EDO, { 3, 4, 2, 4, 4, 3, 4, 2, 4, 3, 3, 4 } },
  { "Harmonic", TUNING_41EDO, { 5, 4, 4, 4, 4, 3, 3, 3, 3, 3, 2, 3 } },
  { "Middle East-ish", TUNING_41EDO, { 7, 5, 7, 5, 5, 7, 5 } },
  { "Thai", TUNING_41EDO, { 6, 6, 6, 6, 6, 6, 5 } },
  { "Slendro", TUNING_41EDO, { 8, 8, 8, 8, 9 } },
  { "Pelog / Mavila", TUNING_41EDO, { 8, 5, 5, 8, 5, 5, 5 } },
  // 53 EDO
  { "Diatonic", TUNING_53EDO, { 9, 9, 4, 9, 9, 9, 4 } },
  { "Pentatonic", TUNING_53EDO, { 9, 9, 13, 9, 13 } },
  { "Rast Makam", TUNING_53EDO, { 9, 8, 5, 9, 9, 4, 4, 5 } },
  { "Usshak Makam", TUNING_53EDO, { 7, 6, 9, 9, 4, 4, 5, 9 } },
  { "Hicaz Makam", TUNING_53EDO, { 5, 12, 5, 9, 4, 9, 9 } },
  { "Orwell", TUNING_53EDO, { 7, 5, 7, 5, 7, 5, 7, 5, 5 } },
  { "Sephiroth", TUNING_53EDO, { 6, 5, 5, 6, 5, 5, 6, 5, 5, 5 } },
  { "Smitonic", TUNING_53EDO, { 11, 11, 3, 11, 3, 11, 3 } },
  { "Slendric", TUNING_53EDO, { 7, 3, 7, 3, 7, 3, 7, 3, 7, 3, 3 } },
  { "Semiquartal", TUNING_53EDO, { 9, 2, 9, 2, 9, 2, 9, 2, 9 } },
  // 72 EDO
  { "Diatonic", TUNING_72EDO, { 12, 12, 6, 12, 12, 12, 6 } },
  { "Pentatonic", TUNING_72EDO, { 12, 12, 18, 12, 18 } },
  { "Ben Johnston", TUNING_72EDO, { 6, 6, 6, 5, 5, 5, 9, 8, 4, 4, 7, 7 } },
  { "18-EDO", TUNING_72EDO, { 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4, 4 } },
  { "Miracle", TUNING_72EDO, { 5, 2, 5, 2, 5, 2, 2, 5, 2, 5, 2, 5, 2, 5, 2, 5, 2, 5, 2, 5, 2 } },
  { "Marvolo", TUNING_72EDO, { 5, 5, 5, 5, 5, 5, 5, 2, 5, 5, 5, 5, 5, 5 } },
  { "Catakleismic", TUNING_72EDO, { 4, 7, 4, 4, 4, 7, 4, 4, 4, 7, 4, 4, 4, 7, 4 } },
  { "Palace", TUNING_72EDO, { 10, 9, 11, 12, 10, 9, 11 } },
  // BP
  { "Lambda", TUNING_BP, { 2, 1, 2, 1, 2, 1, 2, 1, 1 } },
  // Alpha
  { "Super Meta Lydian", TUNING_ALPHA, { 3, 2, 2, 2 } },
  // Beta
  { "Super Meta Lydian", TUNING_BETA, { 3, 3, 3, 2 } },
  // Gamma
  { "Super Meta Lydian", TUNING_GAMMA, { 6, 5, 5, 4 } }
};
const byte scaleCount = sizeof(scaleOptions) / sizeof(scaleDef);

// @palettes
/*
    This section defines the code needed
    to determine colors for each hex.
  */
/*
    LED colors are defined in the code
    on a perceptual basis. Instead of
    calculating RGB codes, the program
    uses an artist's color wheel approach.

    For value / brightness, two sets of
    named constants are defined. The BRIGHT_
    series (see the defaults section above)
    corresponds to the overall
    level of lights from the HexBoard, from
    dim to maximum. The VALUE_ series
    is used to differentiate light and dark
    colors in a palette. The BRIGHT and VALUE
    are multiplied together (and normalized)
    to get the output brightness.
  */
#define VALUE_BLACK 0
#define VALUE_LOW 80
#define VALUE_SHADE 164
#define VALUE_NORMAL 180
#define VALUE_FULL 255
/*
    Saturation is zero for black and white, and 255
    for fully chromatic color. Value is the
    brightness level of the LED, from 0 = off
    to 255 = max.
  */
#define SAT_BW 0
#define SAT_TINT 32
#define SAT_DULL 85
#define SAT_MODERATE 120
#define SAT_VIVID 255
/*
    Hues are angles from 0 to 360, starting
    at red and towards yellow->green->blue
    when the hue angle increases.
  */
#define HUE_NONE 0.0
#define HUE_RED 0.0
#define HUE_ORANGE 36.0
#define HUE_YELLOW 72.0
#define HUE_LIME 108.0
#define HUE_GREEN 144.0
#define HUE_CYAN 180.0
#define HUE_BLUE 216.0
#define HUE_INDIGO 252.0
#define HUE_PURPLE 288.0
#define HUE_MAGENTA 324.0
/*
    This class is a basic hue, saturation,
    and value triplet, with some limited
    transformation functions. Rather than
    load a full color space library, this
    program uses non-class procedures to
    perform conversions to and from LED-
    friendly color codes.
  */
class colorDef {
public:
  float hue;
  byte sat;
  byte val;
  colorDef tint() {
    colorDef temp;
    temp.hue = this->hue;
    temp.sat = ((this->sat > SAT_MODERATE) ? SAT_MODERATE : this->sat);
    temp.val = VALUE_FULL;
    return temp;
  }
  colorDef shade() {
    colorDef temp;
    temp.hue = this->hue;
    temp.sat = ((this->sat > SAT_MODERATE) ? SAT_MODERATE : this->sat);
    temp.val = VALUE_LOW;
    return temp;
  }
};
/*
    This class defines a palette, which is
    a map of musical scale degrees to
    colors. A palette is tied to a specific
    tuning but not to a specific layout.
  */
class paletteDef {
public:
  colorDef swatch[MAX_SCALE_DIVISIONS];  // the different colors used in this palette
  byte colorNum[MAX_SCALE_DIVISIONS];    // map key (c,d...) to swatches
  colorDef getColor(byte givenStepFromC) const {
    return swatch[colorNum[givenStepFromC] - 1];
  }
  float getHue(byte givenStepFromC) const {
    return getColor(givenStepFromC).hue;
  }
  byte getSat(byte givenStepFromC) const {
    return getColor(givenStepFromC).sat;
  }
  byte getVal(byte givenStepFromC) const {
    return getColor(givenStepFromC).val;
  }
};
/*
    Palettes are defined by creating
    a set of colors, and then making
    an array of numbers that map the
    intervals of that tuning to the
    chosen colors. It's like paint
    by numbers! Note that the indexes
    start with 1, because the arrays are
    padded with 0 for entries after
    those intialized.
  */
const paletteDef palette[] = {  // const keeps the ~11 KB of swatch data in flash
  // 12 EDO
  { { { HUE_NONE, SAT_BW, 64 }, { 200, 60, VALUE_SHADE }, { HUE_BLUE, SAT_VIVID, VALUE_SHADE }, { 230, 240, VALUE_NORMAL }, { HUE_PURPLE, SAT_VIVID, VALUE_NORMAL }, { 270, SAT_VIVID, VALUE_NORMAL } }, { 6, 1, 2, 1, 2, 2, 1, 4, 1, 2, 1, 2 } },
  // 17 EDO
  { { { HUE_NONE, SAT_BW, VALUE_NORMAL }, { HUE_INDIGO, SAT_VIVID, VALUE_NORMAL }, { HUE_RED, SAT_VIVID, VALUE_NORMAL } }, { 1, 2, 3, 1, 2, 3, 1, 1, 2, 3, 1, 2, 3, 1, 2, 3, 1 } },
  // 19 EDO
  { {
      { HUE_NONE, SAT_BW, VALUE_NORMAL }  // n
      ,
      { HUE_YELLOW, SAT_VIVID, VALUE_NORMAL }  //  #
      ,
      { HUE_BLUE, SAT_VIVID, VALUE_NORMAL }  //  b
      ,
      { HUE_MAGENTA, SAT_VIVID, VALUE_NORMAL }  // enh
    },
    { 1, 2, 3, 1, 2, 3, 1, 4, 1, 2, 3, 1, 2, 3, 1, 2, 3, 1, 4 } },
  // 22 EDO
  { {
      { HUE_NONE, SAT_BW, VALUE_NORMAL }  // n
      ,
      { HUE_BLUE, SAT_VIVID, VALUE_NORMAL }  // ^
      ,
      { HUE_MAGENTA, SAT_VIVID, VALUE_NORMAL }  // mid
      ,
      { HUE_YELLOW, SAT_VIVID, VALUE_NORMAL }  // v
    },
    { 1, 2, 3, 4, 1, 2, 3, 4, 1, 1, 2, 3, 4, 1, 2, 3, 4, 1, 2, 3, 4, 1 } },
  // 24 EDO
  { {
      { HUE_NONE, SAT_BW, VALUE_NORMAL }  // n
      ,
      { HUE_LIME, SAT_DULL, VALUE_SHADE }  //  +
      ,
      { HUE_CYAN, SAT_VIVID, VALUE_NORMAL }  //  #/b
      ,
      { HUE_INDIGO, SAT_DULL, VALUE_SHADE }  //  d
      ,
      { HUE_CYAN, SAT_DULL, VALUE_SHADE }  // enh
    },
    { 1, 2, 3, 4, 1, 2, 3, 4, 1, 5, 1, 2, 3, 4, 1, 2, 3, 4, 1, 2, 3, 4, 1, 5 } },
  // 31 EDO
  { {
      { HUE_NONE, SAT_BW, VALUE_NORMAL }  // n
      ,
      { HUE_RED, SAT_DULL, VALUE_NORMAL }  //  +
      ,
      { HUE_YELLOW, SAT_DULL, VALUE_SHADE }  //  #
      ,
      { HUE_CYAN, SAT_DULL, VALUE_SHADE }  //  b
      ,
      { HUE_INDIGO, SAT_DULL, VALUE_NORMAL }  //  d
      ,
      { HUE_RED, SAT_DULL, VALUE_SHADE }  //  enh E+ Fb
      ,
      { HUE_INDIGO, SAT_DULL, VALUE_SHADE }  //  enh E# Fd
    },
    { 1, 2, 3, 4, 5, 1, 2, 3, 4, 5, 1, 6, 7, 1, 2, 3, 4, 5, 1, 2, 3, 4, 5, 1, 2, 3, 4, 5, 1, 6, 7 } },
  // 41 EDO
  { {
      { HUE_NONE, SAT_BW, VALUE_NORMAL }  // n
      ,
      { HUE_RED, SAT_DULL, VALUE_NORMAL }  //  ^
      ,
      { HUE_BLUE, SAT_VIVID, VALUE_NORMAL }  //  +
      ,
      { HUE_CYAN, SAT_DULL, VALUE_SHADE }  //  b
      ,
      { HUE_GREEN, SAT_DULL, VALUE_SHADE }  //  #
      ,
      { HUE_MAGENTA, SAT_DULL, VALUE_NORMAL }  //  d
      ,
      { HUE_YELLOW, SAT_VIVID, VALUE_NORMAL }  //  v
    },
    { 1, 2, 3, 4, 5, 6, 7, 1, 2, 3, 4, 5, 6, 7, 1, 2, 3, 1, 2, 3, 4, 5, 6, 7,
      1, 2, 3, 4, 5, 6, 7, 1, 2, 3, 4, 5, 6, 7, 1, 6, 7 } },
  // 43 EDO
  { {
      { HUE_NONE, SAT_BW, VALUE_NORMAL }  // n
      ,
      { HUE_RED, SAT_DULL, VALUE_NORMAL }  //  ^
      ,
      { HUE_BLUE, SAT_VIVID, VALUE_NORMAL }  //  +
      ,
      { HUE_CYAN, SAT_DULL, VALUE_SHADE }  //  b
      ,
      { HUE_GREEN, SAT_DULL, VALUE_SHADE }  //  #
      ,
      { HUE_MAGENTA, SAT_DULL, VALUE_NORMAL }  //  d
      ,
      { HUE_YELLOW, SAT_VIVID, VALUE_NORMAL }  //  v
    },
    { 1, 2, 3, 4, 5, 6, 7, 1, 2, 3, 4, 5, 6, 7, 1, 2, 3, 1, 2, 3, 4, 5, 6, 7,
      1, 2, 3, 4, 5, 6, 7, 1, 2, 3, 4, 5, 6, 7, 1, 6, 7 } },
  // 53 EDO
  { {
      { HUE_NONE, SAT_BW, VALUE_NORMAL }  // n
      ,
      { HUE_ORANGE, SAT_VIVID, VALUE_NORMAL }  //  ^
      ,
      { HUE_MAGENTA, SAT_DULL, VALUE_NORMAL }  //  L
      ,
      { HUE_INDIGO, SAT_VIVID, VALUE_NORMAL }  // bv
      ,
      { HUE_GREEN, SAT_VIVID, VALUE_SHADE }  // b
      ,
      { HUE_YELLOW, SAT_VIVID, VALUE_SHADE }  // #
      ,
      { HUE_RED, SAT_VIVID, VALUE_NORMAL }  // #^
      ,
      { HUE_PURPLE, SAT_DULL, VALUE_NORMAL }  //  7
      ,
      { HUE_CYAN, SAT_VIVID, VALUE_SHADE }  //  v
    },
    { 1, 2, 3, 4, 5, 6, 7, 8, 9, 1, 2, 3, 4, 5, 6, 7, 8, 9, 1, 2, 3, 9, 1, 2, 3, 4, 5, 6, 7, 8, 9,
      1, 2, 3, 4, 5, 6, 7, 8, 9, 1, 2, 3, 4, 5, 6, 7, 8, 9, 1, 2, 3, 9 } },
  // 72 EDO
  { {
      { HUE_NONE, SAT_BW, VALUE_NORMAL }  // n
      ,
      { HUE_GREEN, SAT_DULL, VALUE_SHADE }  // ^
      ,
      { HUE_RED, SAT_DULL, VALUE_SHADE }  // L
      ,
      { HUE_PURPLE, SAT_DULL, VALUE_SHADE }  // +/d
      ,
      { HUE_BLUE, SAT_DULL, VALUE_SHADE }  // 7
      ,
      { HUE_YELLOW, SAT_DULL, VALUE_SHADE }  // v
      ,
      { HUE_INDIGO, SAT_VIVID, VALUE_SHADE }  // #/b
    },
    { 1, 2, 3, 4, 5, 6, 7, 2, 3, 4, 5, 6, 1, 2, 3, 4, 5, 6, 7, 2, 3, 4, 5, 6, 1, 2, 3, 4, 5, 6, 1, 2, 3, 4, 5, 6,
      7, 2, 3, 4, 5, 6, 1, 2, 3, 4, 5, 6, 7, 2, 3, 4, 5, 6, 1, 2, 3, 4, 5, 6, 7, 2, 3, 4, 5, 6, 1, 2, 3, 4, 5, 6 } },
  // BOHLEN PIERCE
  { { { HUE_NONE, SAT_BW, VALUE_NORMAL }, { HUE_INDIGO, SAT_VIVID, VALUE_NORMAL }, { HUE_RED, SAT_VIVID, VALUE_NORMAL } }, { 1, 2, 3, 1, 2, 3, 1, 1, 2, 3, 1, 2, 3 } },
  // ALPHA
  { {
      { HUE_NONE, SAT_BW, VALUE_NORMAL }  // n
      ,
      { HUE_YELLOW, SAT_VIVID, VALUE_NORMAL }  // #
      ,
      { HUE_INDIGO, SAT_VIVID, VALUE_NORMAL }  // d
      ,
      { HUE_LIME, SAT_VIVID, VALUE_NORMAL }  // +
      ,
      { HUE_RED, SAT_VIVID, VALUE_NORMAL }  // enharmonic
      ,
      { HUE_CYAN, SAT_VIVID, VALUE_NORMAL }  // b
    },
    { 1, 2, 3, 4, 1, 2, 3, 5, 6 } },
  // BETA
  { {
      { HUE_NONE, SAT_BW, VALUE_NORMAL }  // n
      ,
      { HUE_INDIGO, SAT_VIVID, VALUE_NORMAL }  // #
      ,
      { HUE_RED, SAT_VIVID, VALUE_NORMAL }  // b
      ,
      { HUE_MAGENTA, SAT_DULL, VALUE_NORMAL }  // enharmonic
    },
    { 1, 2, 3, 1, 4, 1, 2, 3, 1, 2, 3 } },
  // GAMMA
  { {
      { HUE_NONE, SAT_BW, VALUE_NORMAL }  // n
      ,
      { HUE_RED, SAT_VIVID, VALUE_NORMAL }  // b
      ,
      { HUE_BLUE, SAT_VIVID, VALUE_NORMAL }  // #
      ,
      { HUE_YELLOW, SAT_VIVID, VALUE_NORMAL }  // n^
      ,
      { HUE_PURPLE, SAT_VIVID, VALUE_NORMAL }  // b^
      ,
      { HUE_GREEN, SAT_VIVID, VALUE_NORMAL }  // #^
    },
    { 1, 4, 2, 5, 3, 6, 1, 4, 1, 4, 2, 5, 3, 6, 1, 4, 2, 5, 3, 6 } },
};

// @musicalState
/*
    Parametric musical state for the Layout Creator model.

    Instead of pointing at factory preset arrays by index, the
    running state is fully described by five objects:
      tuningState  - the active tuning as a cents-above-root table
                     (equal temperaments are just a filled table)
      layoutState  - the two hex lattice vectors, optionally derived
                     from a Gral parameterization
      colorState   - one RGB color per scale degree, hand-edited or
                     generated from an independent Gral context
      scaleState   - a bitmask of in-scale degrees
      performState - the root hex button, its frequency, and the
                     transpose amount
    Factory presets remain available as compact descriptors that are
    expanded into these objects on selection.
  */

/*
    A Gral parameterization (see @gralMath). Layout, color, and
    scale each carry their own copy so they can deviate from one
    another (e.g. a Bosanquet layout colored as Porcupine).
  */
struct GralParams {
  int16_t period = 12;
  int16_t generator = 7;
  int16_t size = 7;
  int16_t offset = 1;
  bool lockToTuning = true;  // keep period equal to the tuning's size
  bool valid = false;        // true once a Gral context has been applied
};

/*
    The active tuning. Pitch of scale degree d (0-based) is
    centsAbove[d] cents above the root; centsAbove[degrees] is the
    period. Only this one table lives in RAM; factory tunings are
    regenerated from descriptors on demand.
  */
class TuningState {
public:
  std::string name = "12 EDO (Normal)";  // limit is 17 characters for GEM menu
  uint16_t degrees = 12;
  float periodCents = 1200.0;
  bool isEqual = true;      // equal-step shortcut for pitch math and UI
  float etStepCents = 100.0;
  int8_t factoryIndex = 0;  // TUNING_* index when a factory tuning is active, else -1
  float centsAbove[MAX_SCALE_DIVISIONS + 1];

  TuningState() {
    setEqualStep("12 EDO (Normal)", 12, 100.0);
  }
  void setEqualStep(const std::string& givenName, uint16_t divisions, float stepCents) {
    if (divisions < 1) divisions = 1;
    if (divisions > MAX_SCALE_DIVISIONS) divisions = MAX_SCALE_DIVISIONS;
    name = givenName;
    degrees = divisions;
    etStepCents = stepCents;
    isEqual = true;
    factoryIndex = -1;
    for (uint16_t d = 0; d <= divisions; d++) {
      centsAbove[d] = stepCents * d;
    }
    periodCents = centsAbove[divisions];
  }
  void setEqualPeriod(const std::string& givenName, uint16_t divisions, float givenPeriodCents) {
    if (divisions < 1) divisions = 1;
    setEqualStep(givenName, divisions, givenPeriodCents / divisions);
  }
  // table[i] = cents of degree i+1 above the root; table[count-1] = period.
  bool setTable(const std::string& givenName, uint16_t count, const float* table) {
    if (count < 1 || count > MAX_SCALE_DIVISIONS) return false;
    float prev = 0.0;
    for (uint16_t i = 0; i < count; i++) {
      if (table[i] <= prev) return false;  // must be positive and strictly increasing
      prev = table[i];
    }
    name = givenName;
    degrees = count;
    centsAbove[0] = 0.0;
    for (uint16_t i = 0; i < count; i++) {
      centsAbove[i + 1] = table[i];
    }
    periodCents = table[count - 1];
    isEqual = false;
    factoryIndex = -1;
    etStepCents = periodCents / count;  // still useful as an average for UI hints
    return true;
  }
  // cents above the root for any signed step count (period wraps included)
  float centsOfSteps(int steps) const {
    int span = degrees;
    int wraps = steps / span;
    int degree = steps % span;
    if (degree < 0) {
      degree += span;
      wraps--;
    }
    return wraps * periodCents + centsAbove[degree];
  }
  uint8_t degreeOfSteps(int steps) const {
    return static_cast<uint8_t>(positiveMod(steps, degrees));
  }
};
TuningState tuningState;

/*
    Compact descriptors for the factory tunings (all equal-step).
    Expanded into tuningState via loadFactoryTuning(). Order must
    match the TUNING_* indices.
  */
struct factoryTuningDef {
  const char* name;
  uint8_t divisions;
  float stepCents;
};
const factoryTuningDef factoryTunings[TUNINGCOUNT] = {
  { "12 EDO (Normal)", 12, 100.000 },
  { "12 TET 34 ZPI", 12, 99.8071807833375 },
  { "17 EDO", 17, 1200.0 / 17.0 },
  { "19 EDO", 19, 1200.0 / 19.0 },
  { "22 EDO", 22, 1200.0 / 22.0 },
  { "24 EDO", 24, 1200.0 / 24.0 },
  { "31 EDO", 31, 1200.0 / 31.0 },
  { "31 TET 127 ZPI", 31, 1200.0 / 30.9783816349790 },
  { "41 EDO", 41, 1200.0 / 41.0 },
  { "43 EDO", 43, 1200.0 / 43.0 },
  { "46 EDO", 46, 1200.0 / 46.0 },
  { "53 EDO", 53, 1200.0 / 53.0 },
  { "58 EDO", 58, 1200.0 / 58.0 },
  { "58 EDO 289 ZPI", 58, 1200.0 / 58.0667185533159 },
  { "72 EDO", 72, 1200.0 / 72.0 },
  { "72 EDO 380 ZPI", 72, 1200.0 / 71.9506065993786 },
  { "80 EDO", 80, 1200.0 / 80.0 },
  { "87 EDO", 87, 1200.0 / 87.0 },
  { "Bohlen-Pierce", 13, (float)((1200.0 * (log(3.0) / log(2.0))) / 13.0) },
  { "Carlos Alpha", 9, 77.964990 },
  { "Carlos Beta", 11, 63.832933 },
  { "Carlos Gamma", 20, 35.0985422804 },
};
void loadFactoryTuning(byte index) {
  if (index >= TUNINGCOUNT) index = TUNING_12EDO;
  tuningState.setEqualStep(factoryTunings[index].name, factoryTunings[index].divisions,
                           factoryTunings[index].stepCents);
  tuningState.factoryIndex = index;
}

/*
    The active layout: two lattice vectors, in scale steps, plus the
    Gral parameters they came from (if any).
  */
class LayoutState {
public:
  std::string name = "Wicki-Hayden";  // limit is 17 characters for GEM menu
  bool isPortrait = true;
  int16_t acrossSteps = 2;
  int16_t dnLeftSteps = -7;
  GralParams gral;

  void setSteps(const std::string& givenName, int16_t across, int16_t dnLeft, bool portrait) {
    name = givenName;
    acrossSteps = across;
    dnLeftSteps = dnLeft;
    isPortrait = portrait;
    gral.valid = false;
  }
  bool setFromGral(const GralParams& params) {
    gral::Vectors v;
    if (!gral::vectorsForSize(params.period, params.generator, params.size, v)) return false;
    name = "Gral " + std::to_string(params.period) + "/" + std::to_string(params.generator);
    acrossSteps = v.acrossSteps;
    dnLeftSteps = v.dnLeftSteps;
    isPortrait = false;
    gral = params;
    gral.valid = true;
    return true;
  }
};
LayoutState layoutState;

// Default colors for the Gral groups (HSV, see @palettes constants).
constexpr uint8_t MAX_COLOR_GROUPS = 16;
const colorDef DEFAULT_GROUP_COLORS[MAX_COLOR_GROUPS] = {
  { HUE_NONE, SAT_BW, VALUE_NORMAL },  // group 0: nominal ("white keys")
  { HUE_INDIGO, SAT_VIVID, VALUE_NORMAL },
  { HUE_RED, SAT_VIVID, VALUE_NORMAL },
  { HUE_GREEN, SAT_VIVID, VALUE_NORMAL },
  { HUE_MAGENTA, SAT_VIVID, VALUE_NORMAL },
  { HUE_CYAN, SAT_VIVID, VALUE_NORMAL },
  { HUE_YELLOW, SAT_VIVID, VALUE_NORMAL },
  { HUE_ORANGE, SAT_VIVID, VALUE_NORMAL },
  { HUE_PURPLE, SAT_VIVID, VALUE_NORMAL },
  { HUE_LIME, SAT_VIVID, VALUE_NORMAL },
  { HUE_BLUE, SAT_VIVID, VALUE_NORMAL },
  { HUE_RED, SAT_DULL, VALUE_NORMAL },
  { HUE_GREEN, SAT_DULL, VALUE_NORMAL },
  { HUE_BLUE, SAT_DULL, VALUE_NORMAL },
  { HUE_YELLOW, SAT_DULL, VALUE_NORMAL },
  { HUE_NONE, SAT_BW, VALUE_SHADE },
};

/*
    The active color table: one color per scale degree. Fillers write
    the whole table; the LED path only reads colorOfDegree[]. The
    Gral context here is independent of the layout's.
  */
class ColorState {
public:
  colorDef colorOfDegree[MAX_SCALE_DIVISIONS];
  GralParams gral;
  uint8_t groupCount = 0;
  uint8_t groupOfDegree[MAX_SCALE_DIVISIONS];
  uint8_t groupSizes[MAX_COLOR_GROUPS];
  colorDef groupColor[MAX_COLOR_GROUPS];

  ColorState() {
    for (int i = 0; i < MAX_COLOR_GROUPS; i++) groupColor[i] = DEFAULT_GROUP_COLORS[i];
    for (int i = 0; i < MAX_SCALE_DIVISIONS; i++) {
      colorOfDegree[i] = { HUE_NONE, SAT_BW, VALUE_NORMAL };
      groupOfDegree[i] = 0;
    }
  }
  void setDegree(uint8_t degree, colorDef c) {
    if (degree < MAX_SCALE_DIVISIONS) colorOfDegree[degree] = c;
  }
  // Split the generator chain into groups and paint each group's color
  // across its degrees. Returns false (table untouched) when the
  // generator is not coprime with the period.
  bool fillFromGral(const GralParams& params, uint16_t tuningDegrees) {
    uint8_t grp[MAX_SCALE_DIVISIONS];
    uint8_t sizes[MAX_COLOR_GROUPS];
    uint8_t n = gral::degreeGroups(params.period, params.generator, params.size, params.offset,
                                   grp, sizes, MAX_COLOR_GROUPS);
    if (n == 0) return false;
    gral = params;
    gral.valid = true;
    groupCount = n;
    for (uint8_t i = 0; i < n; i++) groupSizes[i] = sizes[i];
    // when the color period differs from the tuning size, wrap around it
    for (uint16_t d = 0; d < tuningDegrees && d < MAX_SCALE_DIVISIONS; d++) {
      groupOfDegree[d] = grp[d % params.period];
      colorOfDegree[d] = groupColor[groupOfDegree[d]];
    }
    return true;
  }
  void setGroupColor(uint8_t group, colorDef c, uint16_t tuningDegrees) {
    if (group >= groupCount) return;
    groupColor[group] = c;
    for (uint16_t d = 0; d < tuningDegrees && d < MAX_SCALE_DIVISIONS; d++) {
      if (groupOfDegree[d] == group) colorOfDegree[d] = c;
    }
  }
};
ColorState colorState;

/*
    The active scale: a bitmask over the tuning's degrees. "No scale"
    is the mask with every degree set.
  */
class ScaleState {
public:
  std::string name = "None";  // limit is 17 characters for GEM menu
  uint32_t mask[3] = { 0xFFFFFFFF, 0xFFFFFFFF, 0xFFFFFFFF };
  GralParams gral;

  bool contains(uint8_t degree) const {
    if (degree >= MAX_SCALE_DIVISIONS) return false;
    return mask[degree >> 5] & (1u << (degree & 31));
  }
  void setAll() {
    mask[0] = mask[1] = mask[2] = 0xFFFFFFFF;
    name = "None";
    gral.valid = false;
  }
  void set(uint8_t degree, bool on) {
    if (degree >= MAX_SCALE_DIVISIONS) return;
    if (on) {
      mask[degree >> 5] |= (1u << (degree & 31));
    } else {
      mask[degree >> 5] &= ~(1u << (degree & 31));
    }
  }
  // pattern = successive step counts summing to the tuning size
  // (the factory scaleDef format)
  void setFromPattern(const std::string& givenName, const byte* pattern, uint16_t tuningDegrees) {
    mask[0] = mask[1] = mask[2] = 0;
    name = givenName;
    gral.valid = false;
    uint16_t degree = 0;
    uint16_t i = 0;
    while (degree < tuningDegrees) {
      set(static_cast<uint8_t>(degree), true);
      if (pattern[i] == 0) break;  // malformed pattern; stop rather than loop
      degree += pattern[i];
      i++;
    }
  }
  // in-scale = group 0 (the nominal scale) of a Gral context
  bool setFromGral(const GralParams& params, uint16_t tuningDegrees) {
    uint8_t grp[MAX_SCALE_DIVISIONS];
    uint8_t sizes[MAX_COLOR_GROUPS];
    uint8_t n = gral::degreeGroups(params.period, params.generator, params.size, params.offset,
                                   grp, sizes, MAX_COLOR_GROUPS);
    if (n == 0) return false;
    mask[0] = mask[1] = mask[2] = 0;
    name = "Gral " + std::to_string(params.generator) + "x" + std::to_string(params.size);
    gral = params;
    gral.valid = true;
    for (uint16_t d = 0; d < tuningDegrees && d < MAX_SCALE_DIVISIONS; d++) {
      if (grp[d % params.period] == 0) set(static_cast<uint8_t>(d), true);
    }
    return true;
  }
};
ScaleState scaleState;

/*
    Where the layout is anchored: which physical hex button is the
    root (scale degree 0), what its pitch is, and the transpose in
    scale steps. The defaults reproduce the legacy board exactly
    (button 64 = Wicki-Hayden middle C, key of C, A4 = 440).
  */
struct PerformState {
  uint8_t rootHex = 64;
  float rootFrequencyHz = 261.6255653;  // middle C
  int16_t transposeSteps = 0;
};
PerformState performState;

// @persistenceModel
/*
    Fixed-size serialized images of the musical state. One
    ProfileRecord per profile slot lives in RAM and on disk
    (/profiles/pN.dat, one file per slot so auto-save rewrites ~1 KB
    and a corrupt slot only resets itself). These are raw little-
    endian struct images; the device is the only reader/writer and
    the file version byte gates any layout change.

    The legacy one-byte settings continue to live in
    byteSettings[NUM_SETTINGS] inside the record (including the menu
    preset indices and transpose); the records add names and the
    parametric tuning/layout/color/scale/root state on top.
  */
constexpr uint8_t NAME_MAX = 14;        // usable characters in user-visible names
constexpr uint8_t NAME_FIELD_LEN = 16;  // serialized, zero-padded
// Mirrors SettingKey::NumSettings, which is defined later in the file;
// a static_assert next to that enum keeps the two in sync.
constexpr uint8_t SETTINGS_SLOT_BYTES = 71;
// Mirrors LED_COUNT (defined in @gridSystem), for the same reason.
constexpr uint8_t PLAYABLE_BUTTON_COUNT = 140;

struct GralParamsRec {
  int16_t period, generator, size, offset;
  uint8_t flags;  // bit0 = valid, bit1 = lockToTuning
  uint8_t pad;
};

struct TuningRec {
  char name[NAME_FIELD_LEN];
  uint8_t noteCount;
  int8_t factoryIndex;  // >= 0: regenerate from factoryTunings[]
  uint8_t flags;        // bit0 = isEqual
  uint8_t pad;
  float etStepCents;
  float cents[MAX_SCALE_DIVISIONS];  // cents[i] = degree i+1 above root
};

struct LayoutRec {
  char name[NAME_FIELD_LEN];
  int16_t acrossSteps, dnLeftSteps;
  uint8_t flags;  // bit0 = isPortrait
  uint8_t pad;
  GralParamsRec gral;
};

struct ColorRec {
  uint8_t flags;  // reserved
  uint8_t groupCount;
  uint16_t hueTenths[MAX_SCALE_DIVISIONS];  // hue * 10, 0..3599
  uint8_t sat[MAX_SCALE_DIVISIONS];
  uint8_t val[MAX_SCALE_DIVISIONS];
  uint8_t groupOfDegree[MAX_SCALE_DIVISIONS];
  uint8_t pad;
  GralParamsRec gral;
  uint16_t groupHueTenths[MAX_COLOR_GROUPS];
  uint8_t groupSat[MAX_COLOR_GROUPS];
  uint8_t groupVal[MAX_COLOR_GROUPS];
};

// Combined layout preset: one library entry captures the whole
// tuning + lattice + color picture for one-click recall from the
// Layouts menu.
struct LayoutPresetRec {
  TuningRec tuning;
  LayoutRec layout;
  ColorRec colors;
};

struct ScaleRec {
  char name[NAME_FIELD_LEN];
  uint8_t mask[11];  // 87 degree bits
  uint8_t flags;     // reserved
  GralParamsRec gral;
};

struct ProfileRecord {
  char name[NAME_FIELD_LEN];
  uint8_t rootHex;
  uint8_t slotUsed;  // 0 = never saved by the user (default name shown)
  uint8_t pad[2];
  float rootFrequencyHz;
  TuningRec tuning;
  LayoutRec layout;
  ColorRec color;
  ScaleRec scale;
  uint8_t byteSettings[SETTINGS_SLOT_BYTES];
};

static void packGralRec(const GralParams& g, GralParamsRec& r) {
  r.period = g.period;
  r.generator = g.generator;
  r.size = g.size;
  r.offset = g.offset;
  r.flags = (g.valid ? 1 : 0) | (g.lockToTuning ? 2 : 0);
  r.pad = 0;
}
static void unpackGralRec(const GralParamsRec& r, GralParams& g) {
  g.period = r.period;
  g.generator = r.generator;
  g.size = r.size;
  g.offset = r.offset;
  g.valid = r.flags & 1;
  g.lockToTuning = r.flags & 2;
}
static void packName(const std::string& s, char* field) {
  memset(field, 0, NAME_FIELD_LEN);
  strncpy(field, s.c_str(), NAME_FIELD_LEN - 1);
}
static std::string unpackName(const char* field) {
  char buf[NAME_FIELD_LEN];
  memcpy(buf, field, NAME_FIELD_LEN);
  buf[NAME_FIELD_LEN - 1] = '\0';
  return std::string(buf);
}

// Snapshot / restore helpers, one per state object, so profile
// records and library entries share the same serialization.
void captureTuningRec(TuningRec& t) {
  packName(tuningState.name, t.name);
  t.noteCount = static_cast<uint8_t>(tuningState.degrees);
  t.factoryIndex = tuningState.factoryIndex;
  t.flags = tuningState.isEqual ? 1 : 0;
  t.pad = 0;
  t.etStepCents = tuningState.etStepCents;
  for (int i = 0; i < MAX_SCALE_DIVISIONS; i++) {
    t.cents[i] = (i < tuningState.degrees) ? tuningState.centsAbove[i + 1] : 0.0f;
  }
}
void applyTuningRec(const TuningRec& t) {
  if (t.factoryIndex >= 0 && t.factoryIndex < TUNINGCOUNT) {
    loadFactoryTuning(t.factoryIndex);
  } else if (t.flags & 1) {
    tuningState.setEqualStep(unpackName(t.name), t.noteCount, t.etStepCents);
  } else if (!tuningState.setTable(unpackName(t.name), t.noteCount, t.cents)) {
    loadFactoryTuning(TUNING_12EDO);  // corrupted table; fail safe
  }
}
void captureLayoutRec(LayoutRec& l) {
  packName(layoutState.name, l.name);
  l.acrossSteps = layoutState.acrossSteps;
  l.dnLeftSteps = layoutState.dnLeftSteps;
  l.flags = layoutState.isPortrait ? 1 : 0;
  l.pad = 0;
  packGralRec(layoutState.gral, l.gral);
}
void applyLayoutRec(const LayoutRec& l) {
  layoutState.setSteps(unpackName(l.name), l.acrossSteps, l.dnLeftSteps, l.flags & 1);
  unpackGralRec(l.gral, layoutState.gral);
}
void captureColorRec(ColorRec& c) {
  c.flags = 0;
  c.groupCount = colorState.groupCount;
  for (int i = 0; i < MAX_SCALE_DIVISIONS; i++) {
    const colorDef& col = colorState.colorOfDegree[i];
    c.hueTenths[i] = static_cast<uint16_t>(col.hue * 10.0f) % 3600;
    c.sat[i] = col.sat;
    c.val[i] = col.val;
    c.groupOfDegree[i] = colorState.groupOfDegree[i];
  }
  c.pad = 0;
  packGralRec(colorState.gral, c.gral);
  for (int g = 0; g < MAX_COLOR_GROUPS; g++) {
    const colorDef& col = colorState.groupColor[g];
    c.groupHueTenths[g] = static_cast<uint16_t>(col.hue * 10.0f) % 3600;
    c.groupSat[g] = col.sat;
    c.groupVal[g] = col.val;
  }
}
void applyColorRec(const ColorRec& c) {
  colorState.groupCount = (c.groupCount > MAX_COLOR_GROUPS) ? MAX_COLOR_GROUPS : c.groupCount;
  for (int i = 0; i < MAX_SCALE_DIVISIONS; i++) {
    colorState.colorOfDegree[i] = { c.hueTenths[i] / 10.0f, c.sat[i], c.val[i] };
    colorState.groupOfDegree[i] = c.groupOfDegree[i];
  }
  unpackGralRec(c.gral, colorState.gral);
  for (int g = 0; g < MAX_COLOR_GROUPS; g++) {
    colorState.groupColor[g] = { c.groupHueTenths[g] / 10.0f, c.groupSat[g], c.groupVal[g] };
  }
}
void captureScaleRec(ScaleRec& sc) {
  packName(scaleState.name, sc.name);
  memset(sc.mask, 0, sizeof(sc.mask));
  for (int d = 0; d < MAX_SCALE_DIVISIONS; d++) {
    if (scaleState.contains(d)) sc.mask[d >> 3] |= (1 << (d & 7));
  }
  sc.flags = 0;
  packGralRec(scaleState.gral, sc.gral);
}
void applyScaleRec(const ScaleRec& sc) {
  scaleState.name = unpackName(sc.name);
  scaleState.mask[0] = scaleState.mask[1] = scaleState.mask[2] = 0;
  for (int d = 0; d < MAX_SCALE_DIVISIONS; d++) {
    if (sc.mask[d >> 3] & (1 << (d & 7))) scaleState.set(static_cast<uint8_t>(d), true);
  }
  unpackGralRec(sc.gral, scaleState.gral);
}
void capturePresetRec(LayoutPresetRec& p) {
  captureTuningRec(p.tuning);
  captureLayoutRec(p.layout);
  captureColorRec(p.colors);
}
void applyPresetRec(const LayoutPresetRec& p) {
  applyTuningRec(p.tuning);
  applyLayoutRec(p.layout);
  applyColorRec(p.colors);
}

// Snapshot the live musical state into a record (byteSettings and
// profile name are managed by the caller).
void captureMusicalState(ProfileRecord& r) {
  r.rootHex = performState.rootHex;
  r.rootFrequencyHz = performState.rootFrequencyHz;
  captureTuningRec(r.tuning);
  captureLayoutRec(r.layout);
  captureColorRec(r.color);
  captureScaleRec(r.scale);
}

// Restore the live musical state from a record. The caller follows
// up with the usual refresh chain (updateLayoutAndRotate etc.).
void applyMusicalState(const ProfileRecord& r) {
  applyTuningRec(r.tuning);
  applyLayoutRec(r.layout);
  applyColorRec(r.color);
  applyScaleRec(r.scale);
  performState.rootHex = (r.rootHex < PLAYABLE_BUTTON_COUNT) ? r.rootHex : 64;
  performState.rootFrequencyHz =
    (r.rootFrequencyHz >= 8.0f && r.rootFrequencyHz <= 20000.0f) ? r.rootFrequencyHz : 261.6255653f;
}

enum class LibType : uint8_t { Tuning = 0,
                               Layout = 1,
                               Scale = 2,
                               ColorSet = 3,
                               Preset = 4 };
constexpr uint8_t LIB_TYPE_COUNT = 5;
constexpr uint8_t LIB_MAX_ENTRIES = 32;
constexpr uint8_t LIB_FILE_VERSION = 1;

struct LibEntryHeader {
  char magic[2];         // "HX"
  char type;             // 'T', 'L', 'S', 'C', 'P'
  uint8_t version;       // LIB_FILE_VERSION
  uint32_t crc32;        // CRC of name + payload
  uint32_t payloadSize;  // sizeof the Rec that follows the name
};

struct LibIndexEntry {
  uint8_t fileId;
  char name[NAME_FIELD_LEN];
};
LibIndexEntry libIndex[LIB_TYPE_COUNT][LIB_MAX_ENTRIES];
uint8_t libCount[LIB_TYPE_COUNT] = { 0, 0, 0, 0, 0 };

// Scratch payload shared by save/load/upload paths (one at a time).
union LibPayload {
  TuningRec tuning;
  LayoutRec layout;
  ScaleRec scale;
  ColorRec colors;
  LayoutPresetRec preset;
};
LibPayload libScratch;

// @presets
/*
    This section of the code defines
    a "preset" as a collection of
    parameters that control how the
    hexboard is operating and playing.

    In the long run this will serve as
    a foundation for saving and loading
    preferences / settings through the
    file system.
  */

/*
    Tracks which factory preset entries are selected in the menus.
    The actual musical state lives in the @musicalState objects;
    these indices only drive the menu lists and the (legacy) byte
    settings until the new persistence lands.
  */
class presetDef {
public:
  std::string presetName;
  int tuningIndex;  // instead of using pointers, i chose to store index value of each option, to be saved to a .pref or .ini or something
  int layoutIndex;
  int scaleIndex;
  layoutDef layout() {
    return layoutOptions[layoutIndex];
  }
  scaleDef scale() {
    return scaleOptions[scaleIndex];
  }
  int layoutsBegin() {
    if (tuningIndex == TUNING_12EDO) {
      return 0;
    } else {
      int temp = 0;
      while (layoutOptions[temp].tuning < tuningIndex) {
        temp++;
      }
      return temp;
    }
  }
};

presetDef current = {
  "Default",     // name
  TUNING_12EDO,  // tuning
  0,             // default to the first layout, wicki hayden
  0              // default to using no scale (chromatic)
};

// @diagnostics
/*
    This section of the code handles
    optional sending of log messages
    to the Serial port
  */
bool debugMessages = true;
// Macro avoids constructing std::string arguments when debugMessages is false
#define sendToLog(msg) do { if (debugMessages) { Serial.println((std::string(msg)).c_str()); } } while(0)
/*
    Sanity checks for the @gralMath port, logged over serial when
    debug is enabled. Expected values are cross-checked against the
    factory layout table and the host-side test suite.
  */
/*
    Hard faults on either core stash the faulting PC/LR and core
    number in watchdog scratch registers (which survive reset) and
    reboot, instead of hanging the instrument. reportLastFault()
    prints the stash on the next boot (with serial debug available)
    so the faulting instruction can be decoded from the build ELF
    with addr2line.
  */
constexpr uint32_t FAULT_MAGIC = 0xDEADFA11;
extern "C" void isr_hardfault() {
  uint32_t* stackedFrame;
  __asm volatile("mrs %0, msp" : "=r"(stackedFrame));
  watchdog_hw->scratch[4] = FAULT_MAGIC;
  watchdog_hw->scratch[5] = stackedFrame[6];  // stacked PC at fault time
  watchdog_hw->scratch[6] = stackedFrame[5];  // stacked LR
  watchdog_hw->scratch[7] = sio_hw->cpuid;    // which core faulted
  watchdog_reboot(0, 0, 10);
  while (true) {
    tight_loop_contents();
  }
}
void reportLastFault() {
  if (watchdog_hw->scratch[4] == FAULT_MAGIC) {
    Serial.print("*** HARDFAULT on core ");
    Serial.print(watchdog_hw->scratch[7]);
    Serial.print(" PC=0x");
    Serial.print(watchdog_hw->scratch[5], HEX);
    Serial.print(" LR=0x");
    Serial.println(watchdog_hw->scratch[6], HEX);
    Serial.flush();
    watchdog_hw->scratch[4] = 0;
  }
}

void gralSelfTest() {
  if (!debugMessages) return;
  int fails = 0;
  gral::Vectors v;
  if (!(gral::vectorsForSize(12, 7, 7, v) && v.acrossSteps == 1 && v.dnLeftSteps == -2)) fails++;   // Janko
  if (!(gral::vectorsForSize(12, 7, 12, v) && v.acrossSteps == 1 && v.dnLeftSteps == -1)) fails++;  // chromatic
  if (!(gral::vectorsForSize(22, 13, 7, v) && v.acrossSteps == 1 && v.dnLeftSteps == -4)) fails++;  // superpyth
  if (!(gral::vectorsForSize(22, 3, 7, v) && v.acrossSteps == 4 && v.dnLeftSteps == -3)) fails++;   // porcupine
  uint8_t grp[gral::GRAL_MAX_PERIOD];
  uint8_t gsz[16];
  uint8_t n = gral::degreeGroups(12, 7, 7, 1, grp, gsz, 16);
  if (n != 2 || gsz[0] != 7 || gsz[1] != 5) fails++;
  const uint8_t white[7] = { 0, 2, 4, 5, 7, 9, 11 };  // major scale from offset 1
  for (uint8_t i = 0; i < 7; i++) {
    if (grp[white[i]] != 0) {
      fails++;
      break;
    }
  }
  if (gral::degreeGroups(12, 4, 3, 0, grp, gsz, 16) != 0) fails++;  // non-coprime
  if (gral::chainIndexOfDegree(12, 7, 5) != 11) fails++;
  if (fails == 0) {
    sendToLog("Gral self-test passed.");
  } else {
    sendToLog("Gral self-test FAILED: " + std::to_string(fails) + " checks.");
  }
}
/*
    ISR cycle profiling — lightweight timing measurement for the
    audio poll() interrupt. Tracks min/max/average microseconds
    per ISR invocation. Enabled/disabled at runtime via
    isrProfilingEnabled flag. Stats are read and reset atomically
    from Core 0 via readAndResetISRProfile().
  */
volatile bool isrProfilingEnabled = false;
volatile uint32_t isrCycleMin   = UINT32_MAX;
volatile uint32_t isrCycleMax   = 0;
volatile uint64_t isrCycleSum   = 0;
volatile uint32_t isrCycleCount = 0;
volatile uint32_t isrProfileMinUs  = 0;
volatile uint32_t isrProfileMaxUs  = 0;
volatile uint32_t isrProfileAvgUs  = 0;
volatile uint32_t isrProfileCount  = 0;
volatile uint32_t isrCycleOverrunCount = 0;
volatile uint32_t isrCycleReleaseStartCount = 0;
volatile uint32_t isrCyclePiezoScaleCount = 0;
volatile uint8_t isrCycleMaxVoices = 0;
volatile uint8_t isrCycleMaxFlags = 0;
volatile uint32_t isrProfileOverrunCount = 0;
volatile uint32_t isrProfileReleaseStartCount = 0;
volatile uint32_t isrProfilePiezoScaleCount = 0;
volatile uint8_t isrProfileMaxVoices = 0;
volatile uint8_t isrProfileMaxFlags = 0;
constexpr uint8_t ISR_PROFILE_FLAG_RELEASE_START = 0x01;
constexpr uint8_t ISR_PROFILE_FLAG_PIEZO_SCALE = 0x02;
bool isrProfileMenuEnabled = false;

void captureAndResetISRProfile(bool resumeProfiling) {
  // Briefly disable profiling to get a consistent snapshot
  isrProfilingEnabled = false;
  __dmb();  // data memory barrier
  isrProfileMinUs = (isrCycleMin == UINT32_MAX) ? 0 : isrCycleMin;
  isrProfileMaxUs = isrCycleMax;
  isrProfileCount = isrCycleCount;
  isrProfileAvgUs = (isrProfileCount > 0) ? (uint32_t)(isrCycleSum / isrProfileCount) : 0;
  isrProfileOverrunCount = isrCycleOverrunCount;
  isrProfileReleaseStartCount = isrCycleReleaseStartCount;
  isrProfilePiezoScaleCount = isrCyclePiezoScaleCount;
  isrProfileMaxVoices = isrCycleMaxVoices;
  isrProfileMaxFlags = isrCycleMaxFlags;
  // Reset counters
  isrCycleMin = UINT32_MAX;
  isrCycleMax = 0;
  isrCycleSum = 0;
  isrCycleCount = 0;
  isrCycleOverrunCount = 0;
  isrCycleReleaseStartCount = 0;
  isrCyclePiezoScaleCount = 0;
  isrCycleMaxVoices = 0;
  isrCycleMaxFlags = 0;
  __dmb();
  isrProfilingEnabled = resumeProfiling;
}

void readAndResetISRProfile() {
  captureAndResetISRProfile(true);
}

void startISRProfileCapture() {
  captureAndResetISRProfile(true);
  sendToLog("ISR profile started.");
}

void stopISRProfileCaptureAndLog() {
  captureAndResetISRProfile(false);
  std::string maxFlags = "";
  if (isrProfileMaxFlags & ISR_PROFILE_FLAG_RELEASE_START) {
    maxFlags += "release";
  }
  if (isrProfileMaxFlags & ISR_PROFILE_FLAG_PIEZO_SCALE) {
    if (!maxFlags.empty()) {
      maxFlags += "+";
    }
    maxFlags += "piezo";
  }
  if (maxFlags.empty()) {
    maxFlags = "steady";
  }
  sendToLog(
    "ISR profile min/avg/max/count: " +
    std::to_string(isrProfileMinUs) + "/" +
    std::to_string(isrProfileAvgUs) + "/" +
    std::to_string(isrProfileMaxUs) + " us, " +
    std::to_string(isrProfileCount) + " samples, overruns: " +
    std::to_string(isrProfileOverrunCount) + ", release starts: " +
    std::to_string(isrProfileReleaseStartCount) + ", piezo samples: " +
    std::to_string(isrProfilePiezoScaleCount) + ", max voices/flags: " +
    std::to_string(isrProfileMaxVoices) + "/" + maxFlags);
}

// @timing
/*
    This section of the code handles basic
    timekeeping stuff
  */
#include "hardware/timer.h"  // library of code to access the processor's clock functions
uint64_t runTime = 0;        // Program loop consistent variable for time in microseconds since power on
uint64_t lapTime = 0;        // Used to keep track of how long each loop takes. Useful for rate-limiting.
uint64_t loopTime = 0;       // Used to check speed of the loop
uint64_t RAM_FUNC(readClock)() {
  uint64_t temp = timer_hw->timerawh;
  return (temp << 32) | timer_hw->timerawl;
}
void timeTracker() {
  lapTime = runTime - loopTime;
  loopTime = runTime;     // Update previousTime variable to give us a reference point for next loop
  runTime = readClock();  // Store the current time in a uniform variable for this program loop
}

// @gridSystem
/*
    This section of the code handles the hex grid
       Hexagonal coordinates
         https://www.redblobgames.com/grids/hexagons/
         http://ondras.github.io/rot.js/manual/#hex/indexing
    The HexBoard contains a grid of 140 buttons with
    hexagonal keycaps. The processor has 10 pins connected
    to a multiplexing unit, which hotswaps between the 14 rows
    of ten buttons to allow all 140 inputs to be read in one
    program read cycle.
  */
constexpr byte MPLEX_1_PIN = 4;
constexpr byte MPLEX_2_PIN = 5;
constexpr byte MPLEX_4_PIN = 2;
constexpr byte MPLEX_8_PIN = 3;
constexpr byte COLUMN_PIN_0 = 6;
constexpr byte COLUMN_PIN_1 = 7;
constexpr byte COLUMN_PIN_2 = 8;
constexpr byte COLUMN_PIN_3 = 9;
constexpr byte COLUMN_PIN_4 = 10;
constexpr byte COLUMN_PIN_5 = 11;
constexpr byte COLUMN_PIN_6 = 12;
constexpr byte COLUMN_PIN_7 = 13;
constexpr byte COLUMN_PIN_8 = 14;
constexpr byte COLUMN_PIN_9 = 15;
/*
    There are 140 LED pixels on the Hexboard.
    LED instructions all go through the LED_PIN.
    It so happens that each LED pixel corresponds
    to one and only one hex button, so both a LED
    and its button can have the same index from 0-139.
    The scan matrix itself is 16x10, so BTN_COUNT is
    larger than LED_COUNT on purpose. The extra slots
    are used as internal "flag" positions that help
    with hardware detection and bookkeeping.
  */
constexpr byte LED_COUNT = 140;
static_assert(PLAYABLE_BUTTON_COUNT == LED_COUNT,
              "update PLAYABLE_BUTTON_COUNT in @persistenceModel if the grid changes");
constexpr byte COLCOUNT = 10;
constexpr byte ROWCOUNT = 16;
constexpr byte BTN_COUNT = COLCOUNT * ROWCOUNT;
constexpr byte FIRST_FLAG_BUTTON_INDEX = LED_COUNT;
/*
    Of the 140 buttons, 7 are offset to the bottom left
    quadrant of the Hexboard and are reserved as command
    buttons. Their LED reference is pre-defined here.
    If you want those seven buttons remapped to play
    notes, you may wish to change or remove these
    variables and alter the value of CMDCOUNT to agree
    with how many buttons you reserve for non-note use.
  */
constexpr byte CMDBTN_0 = 0;
constexpr byte CMDBTN_1 = 20;
constexpr byte CMDBTN_2 = 40;
constexpr byte CMDBTN_3 = 60;
constexpr byte CMDBTN_4 = 80;
constexpr byte CMDBTN_5 = 100;
constexpr byte CMDBTN_6 = 120;
constexpr byte CMDCOUNT = 7;
/*
    This class defines the hexagon button
    as an object. It stores all real-time
    properties of the button -- its coordinates,
    its current pressed state, the color
    codes to display based on what action is
    taken, what note and frequency is assigned,
    whether the button is a command or not,
    whether the note is in the selected scale,
    whether the button is flagged to be animated,
    and whether the note is currently
    sounding on MIDI / the synth.

    Needless to say, this is an important class.
  */
class buttonDef {
public:
#define BTN_STATE_OFF 0
#define BTN_STATE_NEWPRESS 1
#define BTN_STATE_RELEASED 2
#define BTN_STATE_HELD 3
  byte btnState = BTN_STATE_OFF;  // binary 00 = off, 01 = just pressed, 10 = just released, 11 = held
  void interpBtnPress(bool isPress) {
    btnState = (((btnState << 1) + isPress) & 3);
  }
  int8_t coordRow = 0;       // hex coordinates
  int8_t coordCol = 0;       // hex coordinates
  uint64_t timePressed = 0;  // timecode of last press
  uint32_t LEDcodeAnim = 0;  // calculate it once and store value, to make LED playback snappier
  uint32_t LEDcodePlay = 0;  // calculate it once and store value, to make LED playback snappier
  uint32_t LEDcodeRest = 0;  // calculate it once and store value, to make LED playback snappier
  uint32_t LEDcodeOff = 0;   // calculate it once and store value, to make LED playback snappier
  uint32_t LEDcodeDim = 0;   // calculate it once and store value, to make LED playback snappier
  bool animate = false;      // true when this hex participates in the current animation frame
  int16_t stepsFromRoot = 0;  // scale steps from the root hex in the active tuning
  uint8_t degree = 0;         // scale degree (stepsFromRoot mod tuning size), cached by applyLayout()
  bool isCmd = false;        // true if this slot acts as a command instead of a playable note
  bool inScale = false;      // true when this note belongs to the selected scale
  byte note = UNUSED_NOTE;   // MIDI note or control parameter corresponding to this hex
  int16_t bend = 0;          // in microtonal mode, the pitch bend for this note needed to be tuned correctly
  byte MIDIch = 0;           // what MIDI channel this note is playing on
  byte synthCh = 0;          // what synth polyphony ch this is playing on
  float frequency = 0.0;     // what frequency to ring on the synther
  int16_t jiRetune = 0;
  float jiFrequencyMultiplier = 1.0f;
  uint8_t externalNoteDepth = 0;  // number of active external MIDI notes mapped here
  int32_t midiNoteIndex = 0;      // extended MIDI note number before channel folding
  byte mappedMidiChannel = 0;     // preferred channel when not using MPE
};
/*
    This class is like a virtual wheel.
    It takes references / pointers to
    the state of three command buttons,
    translates presses of those buttons
    into wheel turns, and converts
    these movements into corresponding
    values within a range.

    This lets us generalize the
    behavior of a virtual pitch bend
    wheel or mod wheel using the same
    code, only needing to modify the
    range of output and the connected
    buttons to operate it.
  */
class wheelDef {
public:
  byte* alternateMode;  // two ways to control
  byte* isSticky;       // TRUE if you leave value unchanged when no buttons pressed
  byte* topBtn;         // pointer to the key Status of the button you use as this button
  byte* midBtn;
  byte* botBtn;
  int16_t minValue;
  int16_t maxValue;
  int* stepValue;    // this can be changed via GEM menu
  int16_t defValue;  // snapback value
  int16_t curValue;
  int16_t targetValue;
  uint64_t timeLastChanged;
  void RAM_FUNC(setTargetValue)() {
    if (*alternateMode) {
      if (*midBtn >> 1) {  // middle button toggles target (0) vs. step (1) mode
        int16_t temp = curValue;
        if (*topBtn == 1) { temp += *stepValue; }  // tap button
        if (*botBtn == 1) { temp -= *stepValue; }  // tap button
        if (temp > maxValue) {
          temp = maxValue;
        } else if (temp <= minValue) {
          temp = minValue;
        }
        targetValue = temp;
      } else {
        switch (((*topBtn >> 1) << 1) + (*botBtn >> 1)) {
          case 0b10: targetValue = maxValue; break;
          case 0b11: targetValue = defValue; break;
          case 0b01: targetValue = minValue; break;
          default: targetValue = curValue; break;
        }
      }
    } else {
      switch (((*topBtn >> 1) << 2) + ((*midBtn >> 1) << 1) + (*botBtn >> 1)) {
        case 0b100: targetValue = maxValue; break;
        case 0b110: targetValue = (3 * maxValue + minValue) / 4; break;
        case 0b010:
        case 0b111:
        case 0b101: targetValue = (maxValue + minValue) / 2; break;
        case 0b011: targetValue = (maxValue + 3 * minValue) / 4; break;
        case 0b001: targetValue = minValue; break;
        case 0b000: targetValue = (*isSticky ? curValue : defValue); break;
        default: break;
      }
    }
  }
  bool RAM_FUNC(updateValue)(uint64_t givenTime) {
    int16_t temp = targetValue - curValue;
    if (temp != 0) {
      if ((givenTime - timeLastChanged) >= CC_MSG_COOLDOWN_MICROSECONDS) {
        timeLastChanged = givenTime;
        if (abs(temp) < *stepValue) {
          curValue = targetValue;
        } else {
          curValue = curValue + (*stepValue * (temp / abs(temp)));
        }
        return true;
      } else {
        return false;
      }
    } else {
      return false;
    }
  }
};
const byte mPin[] = {
  MPLEX_1_PIN, MPLEX_2_PIN, MPLEX_4_PIN, MPLEX_8_PIN
};
const byte cPin[] = {
  COLUMN_PIN_0, COLUMN_PIN_1, COLUMN_PIN_2, COLUMN_PIN_3,
  COLUMN_PIN_4, COLUMN_PIN_5, COLUMN_PIN_6,
  COLUMN_PIN_7, COLUMN_PIN_8, COLUMN_PIN_9
};
const byte assignCmd[] = {
  CMDBTN_0, CMDBTN_1, CMDBTN_2, CMDBTN_3,
  CMDBTN_4, CMDBTN_5, CMDBTN_6
};

uint32_t multiplexerMask = 0;
uint32_t rowSelectMask[ROWCOUNT] = { 0 };
uint32_t columnMasks[COLCOUNT] = { 0 };

/*
    define h, which is a collection of all the
    logical scan slots in the matrix. Indices
    0-139 map to visible hexes, while the extra
    slots above LED_COUNT are internal flags.
  */
buttonDef h[BTN_COUNT];

wheelDef modWheel = { &wheelMode, &modSticky,
                      &h[assignCmd[4]].btnState, &h[assignCmd[5]].btnState, &h[assignCmd[6]].btnState,
                      0, 127, &modWheelSpeed, 0, 0, 0, 0 };
wheelDef pbWheel = { &wheelMode, &pbSticky,
                     &h[assignCmd[4]].btnState, &h[assignCmd[5]].btnState, &h[assignCmd[6]].btnState,
                     -8192, 8191, &pbWheelSpeed, 0, 0, 0, 0 };
wheelDef velWheel = { &wheelMode, &velSticky,
                      &h[assignCmd[0]].btnState, &h[assignCmd[1]].btnState, &h[assignCmd[2]].btnState,
                      0, 127, &velWheelSpeed, 96, 96, 96, 0 };

bool toggleWheel = false;  // false = mod wheel, true = pitch bend wheel

// Delegate control is intentionally external-only. It has no menu item and is
// not persisted; a host must enter/exit it via SysEx.
bool delegatedControl = false;
uint32_t delegatedColors[LED_COUNT];
constexpr byte SYSEX_DELEGATED_ENTER = 1;
constexpr byte SYSEX_DELEGATED_EXIT = 2;
constexpr byte SYSEX_LED = 3;
// Library transfer commands (see docs/delegated-control.md).
// Tuning tables (serialized TuningRec images) upload in 7-bit chunks;
// list/delete manage the named user libraries.
constexpr byte SYSEX_XFER_BEGIN = 0x10;
constexpr byte SYSEX_XFER_DATA = 0x11;
constexpr byte SYSEX_XFER_END = 0x12;
constexpr byte SYSEX_LIB_LIST = 0x13;
constexpr byte SYSEX_LIB_DELETE = 0x14;
constexpr byte SYSEX_XFER_ACK = 0x15;

void setupPins() {
  const byte multiplexerPinCount = sizeof(mPin) / sizeof(mPin[0]);
  const byte columnPinCount = sizeof(cPin) / sizeof(cPin[0]);
  multiplexerMask = 0;
  for (byte p = 0; p < multiplexerPinCount; ++p) {
    byte pin = mPin[p];
    pinMode(pin, OUTPUT);
    multiplexerMask |= (1u << pin);
  }
  for (byte r = 0; r < ROWCOUNT; ++r) {
    uint32_t mask = 0;
    for (byte bit = 0; bit < sizeof(mPin); ++bit) {
      if ((r >> bit) & 1) {
        mask |= (1u << mPin[bit]);
      }
    }
    rowSelectMask[r] = mask;
  }
  for (byte p = 0; p < columnPinCount; ++p) {
    byte pin = cPin[p];
    pinMode(pin, INPUT_PULLUP);
    columnMasks[p] = (1u << pin);
  }
  sendToLog("Pins mounted");
}

void setupGrid() {
  for (byte i = 0; i < BTN_COUNT; i++) {
    h[i].coordRow = (i / 10);
    h[i].coordCol = (2 * (i % 10)) + (h[i].coordRow & 1);
    h[i].isCmd = false;
    h[i].note = UNUSED_NOTE;
    h[i].btnState = BTN_STATE_OFF;
    h[i].midiNoteIndex = 0;
    h[i].mappedMidiChannel = 0;
  }
  for (byte c = 0; c < CMDCOUNT; ++c) {
    h[assignCmd[c]].isCmd = 1;
    h[assignCmd[c]].note = CMDB + c;
  }
  // The extra matrix positions above LED_COUNT are never playable notes.
  for (byte i = FIRST_FLAG_BUTTON_INDEX; i < BTN_COUNT; ++i) {
    h[i].isCmd = true;
  }
  // On version 1.2, the first flag input is shorted (always connected).
  h[FIRST_FLAG_BUTTON_INDEX].note = HARDWARE_V1_2;
}

void detectHardwareVersion() {
  constexpr byte hardwareFlagIndex = FIRST_FLAG_BUTTON_INDEX;
  const byte targetRow = hardwareFlagIndex / 10;
  const byte targetColumn = hardwareFlagIndex % 10;
  byte columnPin = cPin[targetColumn];
  sio_hw->gpio_clr = multiplexerMask;
  sio_hw->gpio_set = rowSelectMask[targetRow];
  delayMicroseconds(14);
  bool flagPressed = (digitalRead(columnPin) == LOW);
  Hardware_Version = flagPressed ? HARDWARE_V1_2 : HARDWARE_V1_1;
  sendToLog("Hardware detection: revision " + std::to_string(Hardware_Version));
}

// @LED
/*
    This section of the code handles sending
    color data to the LED pixels underneath
    the hex buttons.
  */
#include <Adafruit_NeoPixel.h>  // library of code to interact with the LED array
#define LED_PIN 22
Adafruit_NeoPixel strip(LED_COUNT, LED_PIN, NEO_GRB + NEO_KHZ800);
int32_t rainbowDegreeTime = 65'536;  // microseconds to go through 1/360 of rainbow
constexpr uint16_t WS2812_IDLE_CURRENT_MA = 1;
constexpr uint16_t WS2812_CHANNEL_MAX_CURRENT_MA = 20;
constexpr byte BOOT_LED_CHECK_FIRST_BOOT_WHITE_VALUE = 120;
constexpr byte BOOT_LED_CHECK_WAVE_VALUE = VALUE_NORMAL;
constexpr byte BOOT_LED_CHECK_TRAIL_VALUE = VALUE_LOW;
constexpr byte BOOT_LED_CHECK_COMMAND_VALUE = VALUE_NORMAL;
constexpr byte BOOT_LED_CHECK_FIRST_BOOT_WHITE_FADE_FRAMES = 8;
constexpr byte BOOT_LED_CHECK_WAVE_FRAMES = 14;
constexpr byte BOOT_LED_CHECK_NORMAL_FADE_FRAMES = 8;
constexpr uint16_t BOOT_LED_CHECK_FIRST_BOOT_WHITE_FADE_MS = 35;
constexpr uint16_t BOOT_LED_CHECK_FIRST_BOOT_WHITE_HOLD_MS = 2000;
constexpr uint16_t BOOT_LED_CHECK_WAVE_MS = 30;
constexpr uint16_t BOOT_LED_CHECK_NORMAL_FADE_MS = 25;
bool settingsFileMissingOnBoot = false;

byte scaleLedChannel(byte channel, uint16_t scale65535) {
  return static_cast<byte>((static_cast<uint32_t>(channel) * scale65535 + 32767u) / 65535u);
}

uint32_t estimateDynamicLedCurrentMilliamps(uint32_t packedColor) {
  uint8_t red = static_cast<uint8_t>(packedColor >> 16);
  uint8_t green = static_cast<uint8_t>(packedColor >> 8);
  uint8_t blue = static_cast<uint8_t>(packedColor);
  uint32_t channelSum = static_cast<uint32_t>(red) + green + blue;
  return (channelSum * WS2812_CHANNEL_MAX_CURRENT_MA + 127u) / 255u;
}

void RAM_FUNC(applyLedCurrentLimitToFrame)() {
  if (ledCurrentLimitMilliamps == 0) {
    return;
  }

  constexpr uint32_t stripIdleCurrentMilliamps = static_cast<uint32_t>(LED_COUNT) * WS2812_IDLE_CURRENT_MA;
  uint32_t dynamicCurrentMilliamps = 0;
  for (byte i = 0; i < LED_COUNT; ++i) {
    dynamicCurrentMilliamps += estimateDynamicLedCurrentMilliamps(strip.getPixelColor(i));
  }

  if (dynamicCurrentMilliamps == 0) {
    return;
  }

  if (ledCurrentLimitMilliamps <= stripIdleCurrentMilliamps) {
    strip.clear();
    return;
  }

  uint32_t allowedDynamicMilliamps = static_cast<uint32_t>(ledCurrentLimitMilliamps) - stripIdleCurrentMilliamps;
  if (dynamicCurrentMilliamps <= allowedDynamicMilliamps) {
    return;
  }

  uint16_t scale65535 = static_cast<uint16_t>((allowedDynamicMilliamps * 65535u) / dynamicCurrentMilliamps);
  for (byte i = 0; i < LED_COUNT; ++i) {
    uint32_t packedColor = strip.getPixelColor(i);
    uint8_t red = scaleLedChannel(static_cast<uint8_t>(packedColor >> 16), scale65535);
    uint8_t green = scaleLedChannel(static_cast<uint8_t>(packedColor >> 8), scale65535);
    uint8_t blue = scaleLedChannel(static_cast<uint8_t>(packedColor), scale65535);
    strip.setPixelColor(i, strip.Color(red, green, blue));
  }
}
/*
    This is actually a hacked together approximation
    of the color space OKLAB. A true conversion would
    take the hue, saturation, and value bits and
    turn them into linear RGB to feed directly into
    the LED class. This conversion is... not very OK...
    but does the job for now. A proper implementation
    of OKLAB is in the works.

    For transforming hues, the okLAB hue degree (0-360) is
    mapped to the RGB hue degree from 0 to 65535, using
    simple linear interpolation I created by hand comparing
    my HexBoard outputs to a Munsell color chip book.
  */
int16_t transformHue(float h) {
  float D = fmod(h, 360);
  if (D < 0) {
    D += 360;  // fmod keeps the dividend's sign; wrap negatives into range
  }
  if (!(D > 0)) {
    return 0;  // hue 0 (and NaN) is red; also guards the hueIn[-1] underflow below
  }
  if (!perceptual) {
    return 65536 * D / 360;
  } else {
    //                red            yellow             green        cyan         blue
    int hueIn[] = { 0, 9, 18, 102, 117, 135, 142, 155, 203, 240, 252, 261, 306, 333, 360 };
    //              #ff0000          #ffff00           #00ff00      #00ffff     #0000ff     #ff00ff
    int hueOut[] = { 0, 3640, 5861, 10922, 12743, 16384, 21845, 27306, 32768, 38229, 43690, 49152, 54613, 58254, 65535 };
    byte B = 0;
    while (D - hueIn[B] > 0) {
      B++;
    }
    float T = (D - hueIn[B - 1]) / (float)(hueIn[B] - hueIn[B - 1]);
    return (hueOut[B - 1] * (1 - T)) + (hueOut[B] * T);
  }
}

namespace incandescence {
/*
  const int fixed_shift = 16;
  const int fixed_scale = (1 << fixed_shift);

  constexpr int32_t lambda_r = 700*256;
  constexpr int32_t lambda_g = 550*256;
  constexpr int32_t lambda_b = 450*256;

  constexpr uint32_t C1 = 374183; // W*m^2
  constexpr uint32_t C2 = 14388;   // m*K

  int32_t fixed_exp(int32_t x)
  {
    return (fixed_scale + x + ((x*x) >> 1) + ((x*x*x)/6));
  }
  int32_t planckRadiation(int32_t lambda, int32_t temp)
  {
    int32_t denom = (C2 / (lambda*temp >> fixed_shift));
    return (C1 / (pow(lambda,5))) / (fixed_exp(denom));
  }
  */

constexpr float lambda_r = 625e-9;  // average wavelengths of LED diodes
constexpr float lambda_g = 525e-9;
constexpr float lambda_b = 460e-9;

constexpr float C1 = 3.74183e-16;  // W*m^2
constexpr float C2 = 1.4388e-2;    // m*K

float maxTemperature = 2400;
float brightnessCoefficient = 745000000.0f;

float planckRadiation(float lambda, float temp) {
  return (C1 / (pow(lambda, 5))) / (exp(C2 / (lambda * temp)) - 1);
}

float getCoefficient(float lambda, float maxTemperature) {
  float radiation = planckRadiation(lambda, maxTemperature);
  return radiation / 256.0f;
}

float getTemperatureFromV(float value) {
  return value;
}

colorDef getColor(int32_t temp) {
  float r = planckRadiation(lambda_r, temp);
  float g = planckRadiation(lambda_g, temp);
  float b = planckRadiation(lambda_b, temp);

  float maxVal = max(max(r, g), b);

  float minVal = min(min(r, g), b);
  float delta = maxVal - minVal;
  float h = 0, s = 0, v = 0;

  if (delta > 0.00001) {
    s = delta / maxVal;
    if (maxVal == r) {
      h = 60.0 * fmodf(((g - b) / delta), 6.0);
      v = r / getCoefficient(lambda_r, maxTemperature);
    } else if (maxVal == g) {
      h = 60.0 * (((g - b) / delta) + 2.0);
      v = g / getCoefficient(lambda_g, maxTemperature);
    } else {
      h = 60.0 * (((g - b) / delta) + 4.0);
      v = b / getCoefficient(lambda_b, maxTemperature);
    }
    v = min(max(v, 0), 255);
  }

  if (h < 0.0) h += 360.0;
  return colorDef{ h, (byte)(s * 255), (byte)(v) };
}
}

/*
    Saturation and Brightness are taken as is (already in a 0-255 range).
    The global brightness / 255 attenuates the resulting color for the
    user's brightness selection. Then the resulting RGB (HSV) color is
    "un-gamma'd" to be converted to the LED strip color.
  */
uint32_t RAM_FUNC(getLEDcode)(colorDef c) {
  return strip.gamma32(strip.ColorHSV(transformHue(c.hue), c.sat, c.val * globalBrightness / 255));
}

byte applyBootLedCheckLevels(byte value) {
  value = applyLEDLevel(value, ledRestBrightness);
  return static_cast<byte>((static_cast<uint16_t>(value) * globalBrightness + 127) / 255);
}

byte interpolateByte(byte lowValue, byte highValue, uint16_t amount255) {
  return static_cast<byte>(lowValue + (((static_cast<uint16_t>(highValue - lowValue) * amount255) + 127) / 255));
}

byte blendByte(byte startValue, byte endValue, uint16_t amount255) {
  int32_t delta = static_cast<int32_t>(endValue) - startValue;
  return static_cast<byte>(startValue + ((delta * amount255 + (delta >= 0 ? 127 : -127)) / 255));
}

byte pulseBootLedValue(byte frame, byte frameCount, byte lowValue, byte highValue) {
  if (frameCount <= 1) {
    return highValue;
  }
  uint16_t phase = (static_cast<uint16_t>(frame) * 510u) / (frameCount - 1);
  uint16_t amount255 = (phase <= 255) ? phase : (510 - phase);
  return interpolateByte(lowValue, highValue, amount255);
}

float safeBootLedHue(float hue) {
  hue = fmodf(hue, 360.0f);
  if (hue < 0.0f) {
    hue += 360.0f;
  } else if (hue <= 0.0f) {
    hue = 0.1f;
  }
  return hue;
}

uint32_t getBootLedCheckColor(float hue, byte sat, byte val) {
  if (val == VALUE_BLACK) {
    return 0;
  }
  return strip.gamma32(strip.ColorHSV(transformHue(safeBootLedHue(hue)),
                                      sat,
                                      applyBootLedCheckLevels(val)));
}

uint32_t getBootLedCheckRgb(byte red, byte green, byte blue) {
  return strip.gamma32(strip.Color(applyBootLedCheckLevels(red),
                                   applyBootLedCheckLevels(green),
                                   applyBootLedCheckLevels(blue)));
}

uint32_t blendPackedColor(uint32_t startColor, uint32_t endColor, uint16_t amount255) {
  return strip.Color(blendByte(static_cast<byte>(startColor >> 16), static_cast<byte>(endColor >> 16), amount255),
                     blendByte(static_cast<byte>(startColor >> 8), static_cast<byte>(endColor >> 8), amount255),
                     blendByte(static_cast<byte>(startColor), static_cast<byte>(endColor), amount255));
}

void setBootCommandButtonFade(uint16_t frameIndex) {
  for (byte cmd = 0; cmd < CMDCOUNT; ++cmd) {
    uint16_t shiftedFrame = (frameIndex + (cmd * 2)) % BOOT_LED_CHECK_WAVE_FRAMES;
    byte value = pulseBootLedValue(static_cast<byte>(shiftedFrame),
                                   BOOT_LED_CHECK_WAVE_FRAMES,
                                   VALUE_BLACK,
                                   BOOT_LED_CHECK_COMMAND_VALUE);
    float hue = (frameIndex * 12.0f) + (cmd * 24.0f) + HUE_ORANGE;
    strip.setPixelColor(assignCmd[cmd], getBootLedCheckColor(hue, SAT_MODERATE, value));
  }
}

void showBootLedCheckFrame(uint16_t holdMilliseconds, uint16_t frameIndex) {
  setBootCommandButtonFade(frameIndex);
  applyLedCurrentLimitToFrame();
  strip.show();
  delay(holdMilliseconds);
}

void showBootLedCheckRawFrame(uint16_t holdMilliseconds) {
  applyLedCurrentLimitToFrame();
  strip.show();
  delay(holdMilliseconds);
}

void fillBootLedCheckFrame(uint32_t color) {
  for (byte i = 0; i < LED_COUNT; ++i) {
    strip.setPixelColor(i, color);
  }
}

void fillBootLedCheckNoteFrame(uint32_t color) {
  for (byte i = 0; i < LED_COUNT; ++i) {
    if (!h[i].isCmd) {
      strip.setPixelColor(i, color);
    }
  }
}

byte hexDistance(byte firstIndex, byte secondIndex) {
  uint8_t dx = abs(h[firstIndex].coordCol - h[secondIndex].coordCol);
  uint8_t dy = abs(h[firstIndex].coordRow - h[secondIndex].coordRow);
  uint8_t horizontalOverhang = (dx > dy) ? ((dx - dy) / 2) : 0;
  return dy + horizontalOverhang;
}

byte bootLedSplashCenterIndex() {
  byte centerIndex = performState.rootHex;
  if (centerIndex >= LED_COUNT) {
    return LED_COUNT / 2;
  }

  int8_t targetRow = h[centerIndex].coordRow;
  int8_t targetCol = h[centerIndex].coordCol + 2;
  for (byte i = 0; i < LED_COUNT; ++i) {
    if (!h[i].isCmd && h[i].coordRow == targetRow && h[i].coordCol == targetCol) {
      return i;
    }
  }
  return centerIndex;
}

void showFirstBootWhiteDiagnostic() {
  for (byte frame = 0; frame < BOOT_LED_CHECK_FIRST_BOOT_WHITE_FADE_FRAMES; ++frame) {
    uint16_t amount255 = (static_cast<uint16_t>(frame + 1) * 255u) / BOOT_LED_CHECK_FIRST_BOOT_WHITE_FADE_FRAMES;
    byte value = interpolateByte(VALUE_BLACK, BOOT_LED_CHECK_FIRST_BOOT_WHITE_VALUE, amount255);
    fillBootLedCheckFrame(getBootLedCheckColor(HUE_NONE, SAT_BW, value));
    showBootLedCheckRawFrame(BOOT_LED_CHECK_FIRST_BOOT_WHITE_FADE_MS);
  }
  delay(BOOT_LED_CHECK_FIRST_BOOT_WHITE_HOLD_MS);
}

void showBootLedCheckSplash(uint16_t& frameIndex) {
  byte centerIndex = bootLedSplashCenterIndex();

  byte maxDistance = 0;
  for (byte i = 0; i < LED_COUNT; ++i) {
    maxDistance = max(maxDistance, hexDistance(centerIndex, i));
  }

  for (byte frame = 0; frame < BOOT_LED_CHECK_WAVE_FRAMES; ++frame) {
    float waveRadius = (BOOT_LED_CHECK_WAVE_FRAMES > 1)
                         ? ((frame * static_cast<float>(maxDistance)) / (BOOT_LED_CHECK_WAVE_FRAMES - 1))
                         : maxDistance;
    for (byte i = 0; i < LED_COUNT; ++i) {
      if (h[i].isCmd) {
        continue;
      }
      byte distance = hexDistance(centerIndex, i);
      float separation = fabsf(distance - waveRadius);
      byte value = VALUE_BLACK;
      if (separation < 1.0f) {
        value = interpolateByte(BOOT_LED_CHECK_TRAIL_VALUE,
                                BOOT_LED_CHECK_WAVE_VALUE,
                                static_cast<uint16_t>((1.0f - separation) * 255.0f));
      } else if (separation < 2.0f) {
        value = interpolateByte(VALUE_BLACK,
                                BOOT_LED_CHECK_TRAIL_VALUE,
                                static_cast<uint16_t>((2.0f - separation) * 255.0f));
      }
      float hue = (frame * 22.0f) + (distance * 24.0f);
      strip.setPixelColor(i, getBootLedCheckColor(hue, SAT_VIVID, value));
    }
    showBootLedCheckFrame(BOOT_LED_CHECK_WAVE_MS, frameIndex++);
  }
}

void captureBootLedFrame(uint32_t* frame) {
  for (byte i = 0; i < LED_COUNT; ++i) {
    frame[i] = strip.getPixelColor(i);
  }
}

void writeNormalLedFrameToStrip() {
  for (byte i = 0; i < LED_COUNT; ++i) {
    if (!h[i].isCmd) {
      strip.setPixelColor(i, applyNotePixelColor(i));
    }
  }
  resetVelocityLEDs();
  resetWheelLEDs();
}

void fadeToNormalLedFrame() {
  uint32_t startFrame[LED_COUNT];
  uint32_t targetFrame[LED_COUNT];

  captureBootLedFrame(startFrame);
  writeNormalLedFrameToStrip();
  applyLedCurrentLimitToFrame();
  captureBootLedFrame(targetFrame);

  for (byte frame = 1; frame <= BOOT_LED_CHECK_NORMAL_FADE_FRAMES; ++frame) {
    uint16_t amount255 = (static_cast<uint16_t>(frame) * 255u) / BOOT_LED_CHECK_NORMAL_FADE_FRAMES;
    for (byte i = 0; i < LED_COUNT; ++i) {
      strip.setPixelColor(i, blendPackedColor(startFrame[i], targetFrame[i], amount255));
    }
    strip.show();
    delay(BOOT_LED_CHECK_NORMAL_FADE_MS);
  }
}

void runBootLedSelfCheck() {
  if (!bootAnimationEnabled) {
    return;
  }

  if (settingsFileMissingOnBoot) {
    showFirstBootWhiteDiagnostic();
  }

  uint16_t frameIndex = 0;
  showBootLedCheckSplash(frameIndex);
  fadeToNormalLedFrame();
}
float ratioToCents(float ratio) {
  return 1200.0 * (std::log(ratio) / std::log(2.0));
}
/*
    This function cycles through each button, and based on what color
    palette is active, it calculates the LED color code in the palette,
    plus its variations for being animated, played, or out-of-scale, and
    stores it for recall during playback and animation. The color
    codes remain in the object until this routine is called again.
  */
/*
    Color-table fillers. Each writes one color per scale degree into
    colorState based on the active color mode and tuning; they run
    once per color refresh. The per-button loop in setLEDcolorCodes()
    then just looks up each button's cached degree. Because they read
    the tuning's cents table rather than a fixed step size, every
    mode generalizes to unequal tunings.
  */
void fillColorsRainbow() {
  int N = tuningState.degrees;
  for (int d = 0; d < N; d++) {
    colorState.setDegree(d, { 360.0f * ((float)d / (float)N), SAT_VIVID, VALUE_NORMAL });
  }
}
/*
    palette[] holds 14 entries; this maps each factory tuning to its
    palette (-1 = none, fall back to rainbow). The old code indexed
    palette[] by tuning index directly, silently reading out of
    bounds for the tunings past 72 EDO.
  */
const int8_t paletteIndexOfTuning[TUNINGCOUNT] = {
  0, 0,        // 12 EDO, 12 TET 34 ZPI
  1, 2, 3, 4,  // 17, 19, 22, 24 EDO
  5, 5,        // 31 EDO, 31 TET 127 ZPI
  6, 7,        // 41, 43 EDO
  -1,          // 46 EDO
  8,           // 53 EDO
  -1, -1,      // 58 EDO, 58 EDO 289 ZPI
  9, 9,        // 72 EDO, 72 EDO 380 ZPI
  -1, -1,      // 80, 87 EDO
  10,          // Bohlen-Pierce
  11, 12, 13   // Carlos Alpha, Beta, Gamma
};
void fillColorsClassic() {  // the factory per-tuning palettes
  int8_t p = (tuningState.factoryIndex < 0) ? -1 : paletteIndexOfTuning[tuningState.factoryIndex];
  if (p < 0) {  // no factory palette exists for this tuning
    fillColorsRainbow();
    return;
  }
  int N = tuningState.degrees;
  for (int d = 0; d < N; d++) {
    colorState.setDegree(d, palette[p].getColor(d));
  }
}
// The scale degree closest to a just perfect fifth (3/2) above the root.
int bestFifthDegree() {
  int N = tuningState.degrees;
  float target = ratioToCents(1.5);
  int best = 0;
  float bestErr = 1.0e9;
  for (int d = 1; d <= N; d++) {
    float err = fabsf(tuningState.centsAbove[d] - target);
    if (err < bestErr) {
      bestErr = err;
      best = d;
    }
  }
  return best % N;  // a fifth equal to the period degenerates to 0
}
/*
    Hue follows the circle of fifths. The modular inverse of the
    best-fit fifth replaces the old hand-picked per-tuning
    "reverseFifth" table; when the fifth shares a factor with the
    tuning size (e.g. 72 EDO = six chains of 12), the inverse is
    taken over the reduced chain, which reproduces the old
    multi-chain values exactly.
  */
void fillColorsFifths() {
  int N = tuningState.degrees;
  int g = bestFifthDegree();
  int k = (g > 0) ? gral::gcdOf(g, N) : 0;
  int inv = (k > 0) ? gral::modInverse(g / k, N / k) : -1;
  if (inv < 0) {  // no usable fifth (e.g. the period IS a fifth): spread by pitch instead
    fillColorsRainbow();
    return;
  }
  for (int d = 0; d < N; d++) {
    int pos = (int)(((long)d * inv) % N);
    colorState.setDegree(d, { 360.0f * ((float)pos / (float)N), SAT_VIVID, VALUE_NORMAL });
  }
}
// Position of a degree within a 12-per-octave piano frame (0..12).
float pianoDegreeOf(int d) {
  float within = fmodf(tuningState.centsAbove[d] + (1200.0f * 256.0f), 1200.0f);
  return 12.0f * within / 1200.0f;
}
bool pianoIsBlack(float keyDegree) {
  int r = (int)round(keyDegree) % 12;
  return (r == 1 || r == 3 || r == 6 || r == 8 || r == 10);
}
void fillColorsPianoAlt() {
  int N = tuningState.degrees;
  for (int d = 0; d < N; d++) {
    float keyDegree = pianoDegreeOf(d);
    // 180 is the opposite tint of 0; 30 is midway between yellow and red
    float deviationFromDiatonic = ((float)((int)round(keyDegree)) - keyDegree) * 180.0f;
    float base = pianoIsBlack(keyDegree) ? 180.0f : 0.0f;
    colorState.setDegree(d, { fmodf(360.0f + base + 30.0f + deviationFromDiatonic, 360.0f),
                              SAT_VIVID, VALUE_NORMAL });
  }
}
void fillColorsPiano() {
  int N = tuningState.degrees;
  for (int d = 0; d < N; d++) {
    float keyDegree = pianoDegreeOf(d);
    float hue = 360.0f * (fmodf(round(keyDegree), 12.0f) / 12.0f);
    colorState.setDegree(d, { hue, SAT_TINT,
                              (byte)(pianoIsBlack(keyDegree) ? VALUE_BLACK : VALUE_NORMAL) });
  }
}
void fillColorsIncandescent() {
  int N = tuningState.degrees;
  for (int d = 0; d < N; d++) {
    float keyDegree = pianoDegreeOf(d);
    float deviationFromDiatonic = fabsf(round(keyDegree) - keyDegree);  // 0 to 0.5
    if (!pianoIsBlack(keyDegree)) {
      deviationFromDiatonic = 1.0f - deviationFromDiatonic;  // 1 to 0.5
    }
    const float baseTemperature = 800.0f;
    float temperature =
      sqrt(deviationFromDiatonic) * (incandescence::maxTemperature - baseTemperature) + baseTemperature;
    colorState.setDegree(d, incandescence::getColor(temperature));
  }
}
void fillColorsKite() {
  // Interval-quality coloring adapted from an algorithm developed by
  // Nicholas Fox and Kite Giedraitis.
  int N = tuningState.degrees;
  for (int d = 0; d < N; d++) {
    float cents = tuningState.centsAbove[d];
    bool perf = 0;
    float center = 0.0;
    if (cents < 50) { perf = 1; center = 0.0; }
    else if ((cents >= 50) && (cents < 250)) { center = 147.1; }
    else if ((cents >= 250) && (cents < 450)) { center = 351.0; }
    else if ((cents >= 450) && (cents < 600)) { perf = 1; center = 498.0; }
    else if ((cents >= 600) && (cents <= 750)) { perf = 1; center = 702.0; }
    else if ((cents > 750) && (cents <= 950)) { center = 849.0; }
    else if ((cents > 950) && (cents <= 1150)) { center = 1053.0; }
    else if ((cents > 1150) && (cents < 1250)) { perf = 1; center = 1200.0; }
    else if ((cents >= 1250) && (cents < 1450)) { center = 1347.1; }
    else if ((cents >= 1450) && (cents < 1650)) { center = 1551.0; }
    else if ((cents >= 1650) && (cents < 1850)) { perf = 1; center = 1698.0; }
    else if ((cents >= 1800) && (cents <= 1950)) { perf = 1; center = 1902.0; }
    float offCenter = cents - center;
    int16_t altHue = positiveMod((int)(150 + (perf * ((offCenter > 0) ? -72 : 72)) - round(1.44 * offCenter)), 360);
    float deSaturate = perf * (abs(offCenter) < 20) * (1 - (0.02 * abs(offCenter)));
    colorState.setDegree(d, { (float)altHue,
                              (byte)(255 - round(255 * deSaturate)),
                              (byte)(cents ? VALUE_SHADE : VALUE_NORMAL) });
  }
}
/*
    Diatonic MOS layers: layer 0 = diatonic naturals (white), positive
    layers = sharp side (warm hues), negative = flat side (cool hues),
    equidistant = purple. The diatonic MOS is the 7-note scale built
    from best-fit fifths.
  */
void fillColorsDiatonic() {
  int N = tuningState.degrees;
  int g = bestFifthDegree();
  int L = positiveMod(2 * g, N);  // whole tone: two fifths reduced by a period
  int sRemainder = N - 5 * L;
  bool evenDivision = (sRemainder >= 0) && (sRemainder % 2 == 0);
  int s = evenDivision ? sRemainder / 2 : 0;
  // L>s = diatonic, L<s = antidiatonic, L==s = degenerate
  bool mosValid = evenDivision && (L != s) && (L > 0) && (s > 0);
  if (!mosValid) {
    fillColorsRainbow();
    return;
  }
  // Ionian (major scale) positions: interval pattern L L s L L L s
  int intervals[7] = { L, L, s, L, L, L, s };
  int diatonic[7];
  diatonic[0] = 0;
  for (int j = 1; j < 7; j++) {
    diatonic[j] = diatonic[j - 1] + intervals[j - 1];
  }
  for (int step = 0; step < N; step++) {
    // find the diatonic note at or just below this step
    int lowerIdx = 0;
    for (int j = 6; j >= 0; j--) {
      if (diatonic[j] <= step) {
        lowerIdx = j;
        break;
      }
    }
    int upperIdx = (lowerIdx + 1) % 7;
    int lowerPos = diatonic[lowerIdx];
    int upperPos = (upperIdx == 0) ? N : diatonic[upperIdx];
    int intervalSize = upperPos - lowerPos;  // L or s
    int kOff = step - lowerPos;              // offset from lower diatonic note
    int kFromUpper = intervalSize - kOff;    // offset from upper diatonic note
    colorDef c;
    if (kOff == 0) {
      c = { HUE_NONE, SAT_BW, VALUE_NORMAL };  // diatonic natural
    } else if (kOff == kFromUpper) {
      c = { HUE_PURPLE, SAT_DULL, VALUE_NORMAL };  // equidistant (e.g. tritone)
    } else if (kOff < kFromUpper) {
      int layer = kOff;  // sharp side
      // positiveMod keeps deep layers (large-step tunings) in hue range
      float hue = positiveMod((int)(HUE_ORANGE - (layer - 1) * 36), 360);
      byte val = (byte)max((int)VALUE_SHADE, (int)VALUE_NORMAL - (layer - 1) * 16);
      c = { hue, SAT_VIVID, val };
    } else {
      int layer = kFromUpper;  // flat side
      float hue = positiveMod((int)(HUE_BLUE + (layer - 1) * 36), 360);
      byte val = (byte)max((int)VALUE_SHADE, (int)VALUE_NORMAL - (layer - 1) * 16);
      c = { hue, SAT_VIVID, val };
    }
    colorState.setDegree(step, c);
  }
}
// Fill the degree color table from the active color mode.
void refreshColorTable() {
  switch (colorMode) {
    case TIERED_COLOR_MODE: fillColorsClassic(); break;
    case RAINBOW_MODE: fillColorsRainbow(); break;
    case RAINBOW_OF_FIFTHS_MODE: fillColorsFifths(); break;
    case PIANO_ALT_COLOR_MODE: fillColorsPianoAlt(); break;
    case PIANO_COLOR_MODE: fillColorsPiano(); break;
    case PIANO_INCANDESCENT_COLOR_MODE: fillColorsIncandescent(); break;
    case ALTERNATE_COLOR_MODE: fillColorsKite(); break;
    case DIATONIC_COLOR_MODE: fillColorsDiatonic(); break;
    case CUSTOM_COLOR_MODE:
    default:
      break;  // the user-edited (or Gral-generated) table is used as-is
  }
}
void setLEDcolorCodes() {
  refreshColorTable();
  for (byte i = 0; i < LED_COUNT; i++) {
    if (!(h[i].isCmd)) {
      colorDef setColor = colorState.colorOfDegree[h[i].degree];
      colorDef restColor = setColor;
      restColor.val = applyLEDLevel(restColor.val, ledRestBrightness);
      h[i].LEDcodeRest = getLEDcode(restColor);
      colorDef playColor = setColor.tint();
      h[i].LEDcodePlay = getLEDcode(playColor);
      colorDef dimColor = setColor.shade();
      dimColor.val = applyLEDLevel(dimColor.val, ledDimBrightness);
      h[i].LEDcodeDim = getLEDcode(dimColor);
      setColor = { HUE_NONE, SAT_BW, VALUE_BLACK };
      h[i].LEDcodeOff = getLEDcode(setColor);  // turn off entirely
      h[i].LEDcodeAnim = h[i].LEDcodePlay;
    }
  }
  sendToLog("LED codes re-calculated.");
}

void RAM_FUNC(resetVelocityLEDs)() {
  byte topValue = byteLerp(0, 255, 85, 127, velWheel.curValue);
  colorDef tempColor = {
    (runTime % (rainbowDegreeTime * 360)) / (float)rainbowDegreeTime,
    SAT_MODERATE,
    applyLEDLevel(topValue, ledRestBrightness)
  };
  strip.setPixelColor(assignCmd[0], getLEDcode(tempColor));

  tempColor.val = applyLEDLevel(byteLerp(0, 255, 42, 85, velWheel.curValue), ledRestBrightness);
  strip.setPixelColor(assignCmd[1], getLEDcode(tempColor));

  tempColor.val = applyLEDLevel(byteLerp(0, 255, 0, 42, velWheel.curValue), ledRestBrightness);
  strip.setPixelColor(assignCmd[2], getLEDcode(tempColor));
}
void RAM_FUNC(resetWheelLEDs)() {
  // middle button
  byte tempSat = SAT_BW;
  byte baseValue = static_cast<byte>(toggleWheel ? VALUE_SHADE : VALUE_LOW);
  colorDef tempColor = { HUE_NONE, tempSat, applyLEDLevel(baseValue, ledRestBrightness) };
  strip.setPixelColor(assignCmd[3], getLEDcode(tempColor));
  if (toggleWheel) {
    // pb red / green
    tempSat = byteLerp(SAT_BW, SAT_VIVID, 0, 8192, abs(pbWheel.curValue));
    tempColor = {
      (float)((pbWheel.curValue > 0) ? HUE_RED : HUE_CYAN),
      tempSat,
      applyLEDLevel(VALUE_FULL, ledRestBrightness)
    };
    strip.setPixelColor(assignCmd[5], getLEDcode(tempColor));

    tempColor.val = applyLEDLevel(static_cast<byte>(tempSat * (pbWheel.curValue > 0)), ledRestBrightness);
    strip.setPixelColor(assignCmd[4], getLEDcode(tempColor));

    tempColor.val = applyLEDLevel(static_cast<byte>(tempSat * (pbWheel.curValue < 0)), ledRestBrightness);
    strip.setPixelColor(assignCmd[6], getLEDcode(tempColor));
  } else {
    // mod blue / yellow
    tempSat = byteLerp(SAT_BW, SAT_VIVID, 0, 64, abs(modWheel.curValue - 63));
    byte brightValue = static_cast<byte>(127 + (tempSat / 2));
    tempColor = {
      (float)((modWheel.curValue > 63) ? HUE_YELLOW : HUE_INDIGO),
      tempSat,
      applyLEDLevel(brightValue, ledRestBrightness)
    };
    strip.setPixelColor(assignCmd[6], getLEDcode(tempColor));

    if (modWheel.curValue <= 63) {
      brightValue = static_cast<byte>(127 - (tempSat / 2));
      tempColor.val = applyLEDLevel(brightValue, ledRestBrightness);
    }
    // when modWheel.curValue > 63, tempColor already holds the proper value
    strip.setPixelColor(assignCmd[5], getLEDcode(tempColor));

    tempColor.val = applyLEDLevel(static_cast<byte>(tempSat * (modWheel.curValue > 63)), ledRestBrightness);
    strip.setPixelColor(assignCmd[4], getLEDcode(tempColor));
  }
}

inline uint8_t RAM_FUNC(scalePackedChannelQ8)(uint8_t component, uint16_t scaleQ8) {
  uint32_t scaled = static_cast<uint32_t>(component) * scaleQ8;
  scaled >>= 8;
  return static_cast<uint8_t>(scaled > 255 ? 255 : scaled);
}

inline uint32_t RAM_FUNC(scalePackedColorQ8)(uint32_t color, uint16_t scaleQ8) {
  return strip.Color(scalePackedChannelQ8(static_cast<uint8_t>(color >> 16), scaleQ8),
                     scalePackedChannelQ8(static_cast<uint8_t>(color >> 8), scaleQ8),
                     scalePackedChannelQ8(static_cast<uint8_t>(color), scaleQ8));
}

void RAM_FUNC(applyMetronomeBrightnessFlash)() {
  if (!metronomeBrightnessSelected()) {
    return;
  }
  constexpr uint16_t METRONOME_BRIGHTNESS_ACCENT_SCALE_Q8 = 256;
  constexpr uint16_t METRONOME_BRIGHTNESS_BEAT_SCALE_Q8 = 200;
  constexpr uint16_t METRONOME_BRIGHTNESS_REST_SCALE_Q8 = 96;
  uint16_t scaleQ8 = metronomeVisualFlashActive()
                       ? (metronomeAccent ? METRONOME_BRIGHTNESS_ACCENT_SCALE_Q8 : METRONOME_BRIGHTNESS_BEAT_SCALE_Q8)
                       : METRONOME_BRIGHTNESS_REST_SCALE_Q8;
  for (byte i = 0; i < LED_COUNT; ++i) {
    strip.setPixelColor(i, scalePackedColorQ8(strip.getPixelColor(i), scaleQ8));
  }
}

void RAM_FUNC(renderMetronomeSideButtonFlash)() {
  if (!(metronomeSideButtonsSelected() && metronomeVisualFlashActive())) {
    return;
  }
  byte value = metronomeAccent ? VALUE_FULL : VALUE_SHADE;
  float hue = metronomeAccent ? HUE_GREEN : HUE_RED;
  colorDef flashColor = {
    hue,
    SAT_VIVID,
    applyLEDLevel(value, ledRestBrightness)
  };
  uint32_t flashCode = getLEDcode(flashColor);
  for (byte cmd = 0; cmd < CMDCOUNT; ++cmd) {
    strip.setPixelColor(assignCmd[cmd], flashCode);
  }
}

uint32_t RAM_FUNC(applyNotePixelColor)(byte x) {
  if (h[x].animate) {
    return h[x].LEDcodeAnim;
  } else if ((animationType != ANIMATE_NONE)
          && (animationType != ANIMATE_MIDI_IN)
          && h[x].MIDIch) {
    return h[x].LEDcodePlay;
  } else if (h[x].inScale) {
    return h[x].LEDcodeRest;
  } else if (scaleLock) {
    return h[x].LEDcodeOff;
  } else {
    return h[x].LEDcodeDim;
  }
}
uint32_t ledTestColorCode() {
  byte value = globalBrightness;
  switch (ledTestMode) {
    case LED_TEST_RED:
      return strip.Color(value, 0, 0);
    case LED_TEST_GREEN:
      return strip.Color(0, value, 0);
    case LED_TEST_BLUE:
      return strip.Color(0, 0, value);
    case LED_TEST_WHITE:
      return strip.Color(value, value, value);
    default:
      return 0;
  }
}
void renderLedTestFrame() {
  uint32_t color = ledTestColorCode();
  for (byte i = 0; i < LED_COUNT; ++i) {
    strip.setPixelColor(i, color);
  }
  applyLedCurrentLimitToFrame();
  strip.show();
}
void setupLEDs() {
  strip.begin();  // INITIALIZE NeoPixel strip object
  strip.show();   // Turn OFF all pixels ASAP
  sendToLog("LEDs started...");
}
void RAM_FUNC(lightUpLEDs)() {
  if (ledTestMode != LED_TEST_OFF) {
    renderLedTestFrame();
    return;
  }
  if (delegatedControl) {
    for (byte i = 0; i < LED_COUNT; i++) {
      strip.setPixelColor(i, delegatedColors[i]);
    }
  } else {
    for (byte i = 0; i < LED_COUNT; i++) {
      if (!(h[i].isCmd)) {
        strip.setPixelColor(i, applyNotePixelColor(i));
      }
    }
      resetVelocityLEDs();
      resetWheelLEDs();
      renderMetronomeSideButtonFlash();
    applyMetronomeBrightnessFlash();
    }
  if (keyCaptureOverlayActive()) {
    // dim everything and blink the root-key candidate white (~4 Hz)
    for (byte i = 0; i < LED_COUNT; i++) {
      if (!(h[i].isCmd)) {
        strip.setPixelColor(i, h[i].LEDcodeDim);
      }
    }
    int16_t candidate = keyCaptureOverlayHex();
    if (candidate >= 0 && candidate < LED_COUNT) {
      bool blinkOn = (runTime >> 18) & 1;
      strip.setPixelColor(candidate, blinkOn ? strip.Color(255, 255, 255) : 0);
    }
  }
  applyLedCurrentLimitToFrame();
  // WS2812s latch their last frame, so re-streaming an unchanged frame does
  // nothing visually -- but the data burst and simultaneous PWM-phase restart
  // of all LEDs puts a loop-rate current transient on the supply rail that is
  // audible on the analog outputs. Only push frames that actually changed.
  static uint8_t shownFrame[LED_COUNT * 3];
  static bool shownFrameValid = false;
  const uint8_t* framePixels = strip.getPixels();
  if (shownFrameValid && memcmp(shownFrame, framePixels, sizeof(shownFrame)) == 0) {
    return;
  }
  memcpy(shownFrame, framePixels, sizeof(shownFrame));
  shownFrameValid = true;
  strip.show();
}

// @MIDI
/*
    This section of the code handles all
    things related to MIDI messages.
  */
#include <Adafruit_TinyUSB.h>  // library of code to get the USB port working
#include <MIDI.h>              // library of code to send and receive MIDI messages
/*
    These values support correct MIDI output.
    Note frequencies are converted to MIDI note
    and pitch bend messages assuming note 69
    equals concert A4, as defined below.
  */
constexpr float CONCERT_A_HZ = 440.0f;
constexpr float CONCERT_A_MIDI_NOTE = 69.0f;
/*
    Pitch bend messages are calibrated
    to a pitch bend range where
    -8192 to 8191 = -200 to +200 cents,
    or two semitones.
  */
constexpr byte DEFAULT_PITCH_BEND_RANGE_SEMITONES = 2;
/*
    We use pitch bends to retune notes in MPE mode.
    Some setups can adjust to fit this, but some need us to adjust it.
  */
byte MPEpitchBendSemis = 48;
/*
    Create a new instance of the Arduino MIDI Library,
    and attach usb_midi as the transport.
  */
Adafruit_USBD_MIDI usb_midi;
MIDI_CREATE_INSTANCE(Adafruit_USBD_MIDI, usb_midi, UMIDI);
MIDI_CREATE_INSTANCE(HardwareSerial, Serial1, SMIDI);
// midiD takes the following bitwise flags
constexpr byte MIDID_NONE = 0;
constexpr byte MIDID_USB = 1;
constexpr byte MIDID_SER = 2;
constexpr byte MIDID_BOTH = 3;
// Build with -DNO_SERIAL_MIDI to silence the TRS UART stream (diagnostic:
// serial MIDI traffic can couple audibly into the audio output path).
#ifdef NO_SERIAL_MIDI
byte midiD = MIDID_USB;
#else
byte midiD = MIDID_USB | MIDID_SER;
#endif

// What program change number we last sent (General MIDI/Roland MT-32)
byte programChange = 0;

uint16_t mpeChannelBitmap = 0;  // bitmap of available MPE channels (bit N = channel N+1)
byte MPEpitchBendsNeeded;
bool mpeChannelQueueActive = false;

uint8_t mpePlayableChannelCount() {
  if (mpeHighestChannel < mpeLowestChannel) {
    return 0;
  }
  return static_cast<uint8_t>(mpeHighestChannel - mpeLowestChannel + 1);
}

void resetMPEChannelPool() {
  mpeChannelBitmap = 0;
  for (byte ch = mpeLowestChannel; ch <= mpeHighestChannel; ++ch) {
    mpeChannelBitmap |= (1u << (ch - 1));
    sendToLog("added ch " + std::to_string(ch) + " to the MPE pool");
  }
}

byte RAM_FUNC(takeMPEChannel)() {
  if (mpeChannelBitmap == 0) {
    return 0;
  }
  // Always take lowest available channel (equivalent to sorted front() for low-priority,
  // and a reasonable FIFO-like behavior otherwise)
  byte ch = static_cast<byte>(__builtin_ctz(mpeChannelBitmap) + 1);
  mpeChannelBitmap &= ~(1u << (ch - 1));
  return ch;
}

void RAM_FUNC(releaseMPEChannel)(byte ch) {
  if (ch < mpeLowestChannel || ch > mpeHighestChannel) {
    return;
  }
  mpeChannelBitmap |= (1u << (ch - 1));
  sendToLog("returned ch " + std::to_string(ch) + " to the MPE pool");
}

float freqToMIDI(float Hz) {  // formula to convert from Hz to MIDI note
  return CONCERT_A_MIDI_NOTE + 12.0f * log2f(Hz / CONCERT_A_HZ);
}
float MIDItoFreq(float midi) {  // formula to convert from MIDI note to Hz
  return CONCERT_A_HZ * exp2((midi - CONCERT_A_MIDI_NOTE) / 12.0f);
}
// Do the same thing on each defined MIDI interface. This reduces code
// duplication. Search for withMIDI to see how it's used.
template <class F>
inline void withMIDI(F&& f) {
  if (midiD & MIDID_USB) f(UMIDI);
  if (midiD & MIDID_SER) f(SMIDI);
}

// --- Note display overlay when pressing keys ---
constexpr byte DISPLAYED_NOTES_MAX = 6;
constexpr int16_t DISPLAYED_NOTE_UNUSED = INT16_MIN;
constexpr uint64_t DISPLAYED_NOTES_HOLD_MICROS = 2000000ULL;
constexpr uint64_t DISPLAYED_NOTES_RELEASE_GRACE_MICROS = 80000ULL;
constexpr int PLAYED_NOTE_COLUMN_X[3] = { 0, 44, 88 };
constexpr int PLAYED_CHORD_Y = 92;
constexpr byte CHORD_NAME_MAX = 18;
bool displayPlayedNotes = false;
bool noteOverlayVisible = false;
bool noteOverlayDirty = true;
bool noteOverlayTemporaryWake = false;
bool noteOverlayWokeDisplayFromSleep = false;
uint64_t noteOverlayHoldUntil = 0;
uint64_t noteOverlayReleaseGraceUntil = 0;
int16_t displayedNotes[DISPLAYED_NOTES_MAX] = {
  DISPLAYED_NOTE_UNUSED, DISPLAYED_NOTE_UNUSED, DISPLAYED_NOTE_UNUSED,
  DISPLAYED_NOTE_UNUSED, DISPLAYED_NOTE_UNUSED, DISPLAYED_NOTE_UNUSED
};

const char* const chromaticNames[12] = {
  "C", "C#", "D", "Eb", "E", "F",
  "F#", "G", "G#", "A", "Bb", "B"
};

struct ChordPattern {
  uint16_t intervals;
  const char* suffix;
};

constexpr uint16_t chordIntervalBit(byte interval) {
  return static_cast<uint16_t>(1U << interval);
}

const ChordPattern chordPatterns[] = {
  { chordIntervalBit(0) | chordIntervalBit(2) | chordIntervalBit(4) | chordIntervalBit(7) | chordIntervalBit(9) | chordIntervalBit(11), "maj13" },
  { chordIntervalBit(0) | chordIntervalBit(2) | chordIntervalBit(4) | chordIntervalBit(7) | chordIntervalBit(9) | chordIntervalBit(10), "13" },
  { chordIntervalBit(0) | chordIntervalBit(2) | chordIntervalBit(3) | chordIntervalBit(7) | chordIntervalBit(9) | chordIntervalBit(10), "m13" },
  { chordIntervalBit(0) | chordIntervalBit(2) | chordIntervalBit(4) | chordIntervalBit(5) | chordIntervalBit(7) | chordIntervalBit(10), "11" },
  { chordIntervalBit(0) | chordIntervalBit(2) | chordIntervalBit(3) | chordIntervalBit(5) | chordIntervalBit(7) | chordIntervalBit(10), "m11" },
  { chordIntervalBit(0) | chordIntervalBit(2) | chordIntervalBit(4) | chordIntervalBit(7) | chordIntervalBit(11), "maj9" },
  { chordIntervalBit(0) | chordIntervalBit(2) | chordIntervalBit(4) | chordIntervalBit(7) | chordIntervalBit(10), "9" },
  { chordIntervalBit(0) | chordIntervalBit(2) | chordIntervalBit(3) | chordIntervalBit(7) | chordIntervalBit(10), "m9" },
  { chordIntervalBit(0) | chordIntervalBit(2) | chordIntervalBit(3) | chordIntervalBit(7) | chordIntervalBit(11), "mMaj9" },
  { chordIntervalBit(0) | chordIntervalBit(2) | chordIntervalBit(4) | chordIntervalBit(7) | chordIntervalBit(9), "6/9" },
  { chordIntervalBit(0) | chordIntervalBit(2) | chordIntervalBit(3) | chordIntervalBit(7) | chordIntervalBit(9), "m6/9" },
  { chordIntervalBit(0) | chordIntervalBit(2) | chordIntervalBit(4) | chordIntervalBit(7), "add9" },
  { chordIntervalBit(0) | chordIntervalBit(2) | chordIntervalBit(3) | chordIntervalBit(7), "madd9" },
  { chordIntervalBit(0) | chordIntervalBit(4) | chordIntervalBit(7) | chordIntervalBit(11), "maj7" },
  { chordIntervalBit(0) | chordIntervalBit(4) | chordIntervalBit(7) | chordIntervalBit(10), "7" },
  { chordIntervalBit(0) | chordIntervalBit(3) | chordIntervalBit(7) | chordIntervalBit(10), "m7" },
  { chordIntervalBit(0) | chordIntervalBit(3) | chordIntervalBit(7) | chordIntervalBit(11), "mMaj7" },
  { chordIntervalBit(0) | chordIntervalBit(3) | chordIntervalBit(6) | chordIntervalBit(10), "m7b5" },
  { chordIntervalBit(0) | chordIntervalBit(3) | chordIntervalBit(6) | chordIntervalBit(9), "dim7" },
  { chordIntervalBit(0) | chordIntervalBit(4) | chordIntervalBit(8) | chordIntervalBit(10), "aug7" },
  { chordIntervalBit(0) | chordIntervalBit(4) | chordIntervalBit(8) | chordIntervalBit(11), "augMaj7" },
  { chordIntervalBit(0) | chordIntervalBit(5) | chordIntervalBit(7) | chordIntervalBit(10), "7sus4" },
  { chordIntervalBit(0) | chordIntervalBit(2) | chordIntervalBit(7) | chordIntervalBit(10), "7sus2" },
  { chordIntervalBit(0) | chordIntervalBit(4) | chordIntervalBit(7) | chordIntervalBit(9), "6" },
  { chordIntervalBit(0) | chordIntervalBit(3) | chordIntervalBit(7) | chordIntervalBit(9), "m6" },
  { chordIntervalBit(0) | chordIntervalBit(4) | chordIntervalBit(7), "" },
  { chordIntervalBit(0) | chordIntervalBit(3) | chordIntervalBit(7), "m" },
  { chordIntervalBit(0) | chordIntervalBit(3) | chordIntervalBit(6), "dim" },
  { chordIntervalBit(0) | chordIntervalBit(4) | chordIntervalBit(8), "aug" },
  { chordIntervalBit(0) | chordIntervalBit(2) | chordIntervalBit(7), "sus2" },
  { chordIntervalBit(0) | chordIntervalBit(5) | chordIntervalBit(7), "sus4" }
};
const byte CHORD_PATTERN_COUNT = sizeof(chordPatterns) / sizeof(chordPatterns[0]);

void clearDisplayedNotes(int16_t* notes);
void copyDisplayedNotes(int16_t* destination, const int16_t* source);
byte rebuildDisplayedNotes(int16_t* notes);
byte displayedNoteCount(const int16_t* notes);
bool displayedNotesEqual(const int16_t* first, const int16_t* second);
bool buildDisplayedChordName(const int16_t* notes, byte count, char* chordText, size_t chordTextSize);
void drawPlayedNotesOverlay();
void onToggleDisplayPlayedNotes();
bool setNoteOverlayTemporaryWake(bool enabled);
extern bool screenSaverOn;

void setPitchBendRange(byte Ch, byte semitones) {
  withMIDI([&](auto& M) {
    M.beginRpn(0, Ch);
    M.sendRpnValue(semitones << 7, Ch);
    M.endRpn(Ch);
  });
  sendToLog(
    "set pitch bend range on ch " + std::to_string(Ch) + " to be " + std::to_string(semitones) + " semitones");
}

void setMPEzone(byte masterCh, byte sizeOfZone) {
  withMIDI([&](auto& M) {
    M.beginRpn(6, masterCh);
    M.sendRpnValue(sizeOfZone << 7, masterCh);
    M.endRpn(masterCh);
  });
  sendToLog(
    "tried sending MIDI msg to set MPE zone, master ch " + std::to_string(masterCh) + ", zone of this size: " + std::to_string(sizeOfZone));
}

void resetTuningMIDI() {
  /*
      One of the ways that microtonal MIDI works
      is via MPE (MIDI polyphonic expression).
      This assigns re-tuned notes to an independent channel
      so they can be pitched separately.

      We can now use microtonal tunings without MPE
      by sending standard MIDI note numbers across
      multiple channels to be retuned by other software
      or hardware.

      If operating in a standard 12-EDO tuning, with MPE
      disabled, or in a tuning with steps that are exact
      multiples of 100 cents, then MPE is not necessary.
    */
  standardMidiMicrotonalActive = false;
  bool tuningIsStandardSemitone = (tuningState.isEqual && tuningState.etStepCents == 100.0);
  bool forceMPE = (mpeUserMode == MPE_MODE_FORCE);
  bool disableMPE = (mpeUserMode == MPE_MODE_DISABLE);
  bool mpeOptional = !forceMPE && !useDynamicJustIntonation && !useJustIntonationBPM;

  if (forceMPE) {
    MPEpitchBendsNeeded = 255;
  } else if (disableMPE) {
    standardMidiMicrotonalActive = !tuningIsStandardSemitone;
    MPEpitchBendsNeeded = 1;
  } else if (mpeOptional && tuningIsStandardSemitone) {
    MPEpitchBendsNeeded = 1;  // Standard 12EDO, single-channel mode
  } else {
    MPEpitchBendsNeeded = 255;  // Enables MPE mode when microtonal needs per-note pitch bends
  }
  clampMPEChannelRange();

  uint8_t playableChannels = mpePlayableChannelCount();
  if (playableChannels == 0) {
    mpeLowestChannel = MPE_CHANNEL_MIN;
    mpeHighestChannel = MPE_CHANNEL_MIN;
    playableChannels = mpePlayableChannelCount();
  }

  bool mpeEnabled = (MPEpitchBendsNeeded > 1);

  if (mpeEnabled) {
    byte zoneSize = 0;
    if (mpeHighestChannel > 1) {
      zoneSize = static_cast<byte>(mpeHighestChannel - 1);
    }
    setMPEzone(1, zoneSize);  // Advertise the highest channel we plan to use.
  } else {
    setMPEzone(1, 0);
  }

  mpeChannelQueueActive = false;
  mpeChannelBitmap = 0;

  if (mpeEnabled) {
    bool needsQueue = (MPEpitchBendsNeeded > playableChannels) || mpeLowPriorityMode;
    mpeChannelQueueActive = needsQueue;
    if (needsQueue) {
      resetMPEChannelPool();
    }
  }
  // Reset controllers and ensure every channel uses the appropriate pitch-bend range.
  for (byte i = MIDI_CHANNEL_MIN; i <= MIDI_CHANNEL_MAX; ++i) {
    withMIDI([&](auto& M) { M.sendControlChange(123, 0, i); });
    byte range = DEFAULT_PITCH_BEND_RANGE_SEMITONES;
    if (mpeEnabled && i >= mpeLowestChannel && i <= mpeHighestChannel) {
      range = MPEpitchBendSemis;
    }
    setPitchBendRange(i, range);
  }
}

byte primaryMIDIChannel() {
  if (MPEpitchBendsNeeded == 1 && isValidMidiChannel(defaultMidiChannel)) {
    return defaultMidiChannel;
  }
  return MIDI_CHANNEL_MIN;  // In MPE mode, channel 1 is the master channel.
}

void RAM_FUNC(sendMIDImodulationToCh1)() {
  byte targetChannel = primaryMIDIChannel();
  withMIDI([&](auto& M) { M.sendControlChange(1, modWheel.curValue, targetChannel); });
  sendToLog("sent mod value " + std::to_string(modWheel.curValue) + " to ch " + std::to_string(targetChannel));
}

void RAM_FUNC(sendMIDIpitchBendToCh1)() {
  byte targetChannel = primaryMIDIChannel();
  withMIDI([&](auto& M) { M.sendPitchBend(pbWheel.curValue, targetChannel); });
  sendToLog("sent pb wheel value " + std::to_string(pbWheel.curValue) + " to ch " + std::to_string(targetChannel));
}

//////////////////////////////////////////////////////////////////
//  Dynamic just intonation code start

// HOW BPM SYNC WORKS:
// The idea is to round off the note frequency to a certain precision.
// If you round the note frequencies of a C-E-G chord to integer values (261.626Hz / 329.628Hz / 391.995Hz) -
// you'll get a chord with ratio of 262/294/392.
// As a result, because these frequency values are always a multiple of 1 Hz -
// they all will be guaranteed to finish their wave cycle in 1 second.
// Thus, this chord will beat at 1 Hz if not faster.

// By knowing the pressed keys it is possible to pick better ratios, ideally having 262/327.5/393 (4/5/6) in this example

// TODO: make BPM sync work with dynamic just intonation to make pure just intonation achieveable.
// Without it - this implementation provides you with n-EDO-sized independent JI rings, unconnected to eachother;
// TODO: replace floating point math with integer math;
// TODO: replace std::pair<byte,byte> ratios with precomputed floating(or fixed) point ratios;
// TODO: generate the table of ratios with a constexpr function rather than holding a huge block of hardcoded values in the code;
// TODO: It is a good idea to octave-reduce the ratios, and adjust the code to calculate pitchbend against the octave reduced set of ratios for significant performance improvement;
inline float pitchBendToFrequencyMultiplier(int16_t bendValue) {
  if (bendValue == 0) {
    return 1.0f;
  }
  const float semitoneOffset = (static_cast<float>(bendValue) * static_cast<float>(MPEpitchBendSemis)) / 8192.0f;
  return std::exp2(semitoneOffset / 12.0f);
}

int16_t justIntonationRetune(byte x);

inline int16_t combinedPitchBend(byte index) {
  const int32_t combined = static_cast<int32_t>(h[index].bend) + h[index].jiRetune;
  if (combined > 8191) {
    return 8191;
  }
  if (combined < -8192) {
    return -8192;
  }
  return static_cast<int16_t>(combined);
}

// This is a list of ratios sorted from the simplest ones to the most complex ones. The code searches for a first match that's good enough within 1/4 of an EDO step, literally bruteforcing through the list. As a result - the simplest ratio is chosen before more comples ones, prioritising consonant ratios first. In case not a single good ratio is found - the best one found so far is chosen instead

// byte pair was chosen to preserve space. The ratio is "unpacked" later
std::vector<std::pair<byte, byte>> ratios = {
  { 1, 1 },
  { 1, 2 },
  { 2, 1 },
  { 3, 1 },
  { 1, 3 },
  { 1, 4 },
  { 2, 3 },
  { 1, 4 },
  { 4, 1 },
  { 3, 2 },
  { 1, 5 },
  { 5, 1 },
  { 5, 2 },
  { 1, 6 },
  { 3, 4 },
  { 5, 2 },
  { 4, 3 },
  { 6, 1 },
  { 2, 5 },
  { 5, 3 },
  { 1, 7 },
  { 7, 1 },
  { 3, 5 },
  { 2, 7 },
  { 8, 1 },
  { 5, 4 },
  { 1, 8 },
  { 4, 5 },
  { 7, 2 },
  { 9, 1 },
  { 7, 3 },
  { 1, 9 },
  { 3, 7 },
  { 1, 9 },
  { 1, 10 },
  { 10, 1 },
  { 7, 4 },
  { 3, 8 },
  { 8, 3 },
  { 6, 5 },
  { 1, 10 },
  { 8, 3 },
  { 4, 7 },
  { 2, 9 },
  { 9, 2 },
  { 5, 6 },
  { 11, 1 },
  { 7, 5 },
  { 1, 11 },
  { 5, 7 },
  { 5, 8 },
  { 3, 10 },
  { 4, 9 },
  { 3, 10 },
  { 2, 11 },
  { 11, 2 },
  { 12, 1 },
  { 1, 12 },
  { 9, 4 },
  { 5, 8 },
  { 1, 12 },
  { 8, 5 },
  { 10, 3 },
  { 6, 7 },
  { 7, 6 },
  { 12, 1 },
  { 9, 5 },
  { 1, 13 },
  { 3, 11 },
  { 11, 3 },
  { 9, 5 },
  { 5, 9 },
  { 13, 1 },
  { 14, 1 },
  { 13, 2 },
  { 11, 4 },
  { 1, 14 },
  { 2, 13 },
  { 8, 7 },
  { 7, 8 },
  { 4, 11 },
  { 9, 7 },
  { 11, 5 },
  { 7, 9 },
  { 5, 11 },
  { 13, 3 },
  { 3, 13 },
  { 15, 1 },
  { 1, 15 },
  { 4, 13 },
  { 2, 15 },
  { 10, 7 },
  { 2, 15 },
  { 11, 6 },
  { 8, 9 },
  { 16, 1 },
  { 12, 5 },
  { 3, 14 },
  { 7, 10 },
  { 5, 12 },
  { 14, 3 },
  { 9, 8 },
  { 15, 2 },
  { 13, 4 },
  { 1, 16 },
  { 6, 11 },
  { 17, 1 },
  { 1, 17 },
  { 5, 13 },
  { 13, 5 },
  { 4, 15 },
  { 17, 2 },
  { 9, 10 },
  { 2, 17 },
  { 9, 10 },
  { 12, 7 },
  { 10, 9 },
  { 11, 8 },
  { 16, 3 },
  { 3, 16 },
  { 13, 6 },
  { 14, 5 },
  { 15, 4 },
  { 18, 1 },
  { 8, 11 },
  { 1, 18 },
  { 4, 15 },
  { 5, 14 },
  { 6, 13 },
  { 7, 12 },
  { 19, 1 },
  { 11, 9 },
  { 17, 3 },
  { 3, 17 },
  { 9, 11 },
  { 1, 19 },
  { 5, 16 },
  { 20, 1 },
  { 8, 13 },
  { 10, 11 },
  { 20, 1 },
  { 19, 2 },
  { 1, 20 },
  { 11, 10 },
  { 2, 19 },
  { 13, 8 },
  { 17, 4 },
  { 4, 17 },
  { 16, 5 },
  { 1, 20 },
  { 13, 9 },
  { 21, 1 },
  { 7, 15 },
  { 9, 13 },
  { 19, 3 },
  { 17, 5 },
  { 3, 19 },
  { 5, 17 },
  { 15, 7 },
  { 1, 21 },
  { 13, 10 },
  { 3, 20 },
  { 12, 11 },
  { 21, 2 },
  { 18, 5 },
  { 6, 17 },
  { 15, 8 },
  { 3, 20 },
  { 20, 3 },
  { 19, 4 },
  { 5, 18 },
  { 14, 9 },
  { 9, 14 },
  { 8, 15 },
  { 2, 21 },
  { 1, 22 },
  { 17, 6 },
  { 22, 1 },
  { 10, 13 },
  { 11, 12 },
  { 4, 19 },
  { 5, 19 },
  { 1, 23 },
  { 19, 5 },
  { 23, 1 },
  { 18, 7 },
  { 8, 17 },
  { 21, 4 },
  { 22, 3 },
  { 3, 22 },
  { 7, 18 },
  { 6, 19 },
  { 12, 13 },
  { 19, 6 },
  { 2, 23 },
  { 9, 16 },
  { 17, 8 },
  { 24, 1 },
  { 13, 12 },
  { 1, 24 },
  { 23, 2 },
  { 4, 21 },
  { 16, 9 },
  { 9, 17 },
  { 1, 25 },
  { 5, 21 },
  { 25, 1 },
  { 15, 11 },
  { 17, 9 },
  { 3, 23 },
  { 23, 3 },
  { 11, 15 },
  { 21, 5 },
  { 17, 10 },
  { 10, 17 },
  { 19, 8 },
  { 5, 22 },
  { 20, 7 },
  { 22, 5 },
  { 23, 4 },
  { 7, 20 },
  { 1, 26 },
  { 8, 19 },
  { 25, 2 },
  { 26, 1 },
  { 2, 25 },
  { 4, 23 },
  { 5, 23 },
  { 9, 19 },
  { 1, 27 },
  { 13, 15 },
  { 3, 25 },
  { 15, 13 },
  { 23, 5 },
  { 19, 9 },
  { 27, 1 },
  { 25, 3 },
  { 25, 4 },
  { 14, 15 },
  { 27, 2 },
  { 9, 20 },
  { 2, 27 },
  { 26, 3 },
  { 20, 9 },
  { 17, 12 },
  { 1, 28 },
  { 24, 5 },
  { 10, 19 },
  { 12, 17 },
  { 23, 6 },
  { 21, 8 },
  { 11, 18 },
  { 19, 10 },
  { 5, 24 },
  { 4, 25 },
  { 5, 24 },
  { 3, 26 },
  { 18, 11 },
  { 28, 1 },
  { 8, 21 },
  { 6, 23 },
  { 15, 14 },
  { 1, 29 },
  { 29, 1 },
  { 23, 8 },
  { 24, 7 },
  { 7, 24 },
  { 6, 25 },
  { 10, 21 },
  { 30, 1 },
  { 5, 26 },
  { 25, 6 },
  { 11, 20 },
  { 30, 1 },
  { 1, 30 },
  { 16, 15 },
  { 8, 23 },
  { 4, 27 },
  { 2, 29 },
  { 26, 5 },
  { 9, 22 },
  { 29, 2 },
  { 27, 4 },
  { 28, 3 },
  { 15, 16 },
  { 20, 11 },
  { 18, 13 },
  { 22, 9 },
  { 21, 10 },
  { 13, 18 },
  { 12, 19 },
  { 19, 12 },
  { 3, 28 },
  { 17, 15 },
  { 15, 17 },
  { 29, 3 },
  { 31, 1 },
  { 27, 5 },
  { 3, 29 },
  { 9, 23 },
  { 23, 9 },
  { 1, 31 },
  { 5, 27 },
  { 13, 20 },
  { 2, 31 },
  { 28, 5 },
  { 1, 32 },
  { 29, 4 },
  { 25, 8 },
  { 20, 13 },
  { 4, 29 },
  { 8, 25 },
  { 23, 10 },
  { 10, 23 },
  { 5, 28 },
  { 31, 2 },
  { 32, 1 },
  { 33, 1 },
  { 3, 31 },
  { 1, 33 },
  { 5, 29 },
  { 15, 19 },
  { 9, 25 },
  { 31, 3 },
  { 19, 15 },
  { 25, 9 },
  { 29, 5 },
  { 33, 2 },
  { 6, 29 },
  { 17, 18 },
  { 34, 1 },
  { 2, 33 },
  { 32, 3 },
  { 26, 9 },
  { 31, 4 },
  { 27, 8 },
  { 1, 34 },
  { 4, 31 },
  { 18, 17 },
  { 29, 6 },
  { 8, 27 },
  { 12, 23 },
  { 11, 24 },
  { 3, 32 },
  { 9, 26 },
  { 23, 12 },
  { 24, 11 },
  { 5, 31 },
  { 31, 5 },
  { 35, 1 },
  { 1, 35 },
  { 1, 36 },
  { 30, 7 },
  { 24, 13 },
  { 18, 19 },
  { 36, 1 },
  { 6, 31 },
  { 28, 9 },
  { 34, 3 },
  { 36, 1 },
  { 15, 22 },
  { 7, 30 },
  { 8, 29 },
  { 1, 36 },
  { 17, 20 },
  { 29, 8 },
  { 4, 33 },
  { 12, 25 },
  { 10, 27 },
  { 32, 5 },
  { 20, 17 },
  { 3, 34 },
  { 25, 12 },
  { 5, 32 },
  { 2, 35 },
  { 33, 4 },
  { 22, 15 },
  { 9, 28 },
  { 13, 24 },
  { 27, 10 },
  { 35, 2 },
  { 19, 18 },
  { 31, 6 },
  { 9, 29 },
  { 35, 3 },
  { 29, 9 },
  { 5, 33 },
  { 23, 15 },
  { 33, 5 },
  { 15, 23 },
  { 37, 1 },
  { 3, 35 },
  { 1, 37 },
  { 10, 29 },
  { 31, 8 },
  { 5, 34 },
  { 4, 35 },
  { 1, 38 },
  { 35, 4 },
  { 29, 10 },
  { 34, 5 },
  { 37, 2 },
  { 2, 37 },
  { 19, 20 },
  { 8, 31 },
  { 20, 19 },
  { 38, 1 },
  { 31, 9 },
  { 39, 1 },
  { 37, 3 },
  { 3, 37 },
  { 9, 31 },
  { 1, 39 },
  { 38, 3 },
  { 11, 30 },
  { 9, 32 },
  { 26, 15 },
  { 31, 10 },
  { 29, 12 },
  { 32, 9 },
  { 20, 21 },
  { 2, 39 },
  { 35, 6 },
  { 33, 8 },
  { 5, 36 },
  { 37, 4 },
  { 21, 20 },
  { 15, 26 },
  { 40, 1 },
  { 8, 33 },
  { 10, 31 },
  { 30, 11 },
  { 12, 29 },
  { 23, 18 },
  { 17, 24 },
  { 36, 5 },
  { 40, 1 },
  { 1, 40 },
  { 4, 37 },
  { 24, 17 },
  { 39, 2 },
  { 6, 35 },
  { 18, 23 },
  { 3, 38 },
  { 41, 1 },
  { 37, 5 },
  { 5, 37 },
  { 1, 41 },
  { 33, 10 },
  { 3, 40 },
  { 4, 39 },
  { 1, 42 },
  { 37, 6 },
  { 13, 30 },
  { 12, 31 },
  { 42, 1 },
  { 10, 33 },
  { 7, 36 },
  { 36, 7 },
  { 9, 34 },
  { 41, 2 },
  { 35, 8 },
  { 40, 3 },
  { 8, 35 },
  { 5, 38 },
  { 2, 41 },
  { 39, 4 },
  { 38, 5 }
};

int16_t centsToRelativePitchBend(float cents) {
  return round(cents * (8192.0 / (100.0 * MPEpitchBendSemis)));
}

int16_t justIntonationRetune(byte x) {
  if (useDynamicJustIntonation == false && useJustIntonationBPM == false) {
    h[x].jiRetune = 0;
    h[x].jiFrequencyMultiplier = 1.0f;
    return 0;
  }
  int16_t pitchAdjustment = 0;
  float pitchAdjustmentCents = 0;
  float basePitchOffset = 0;
  if (useJustIntonationBPM) {
    // It was planned to use integer math but floating point arithmetics works fast enough so far
    float rounding = ((float)justIntonationBPM / 60.0 * justIntonationBPM_Multiplier);
    // cents from this button down to concert A, taken from the assigned
    // frequency so it holds for unequal tunings and any root frequency
    float buttonCentsBelowA = -ratioToCents(h[x].frequency / CONCERT_A_HZ);
    pitchAdjustmentCents = buttonCentsBelowA - ratioToCents(round(440.0 / rounding) / round(h[x].frequency / rounding));

    if (pressedKeyIDs.size() > 1 && useDynamicJustIntonation) {
      basePitchOffset = (-ratioToCents(h[pressedKeyIDs[0]].frequency / CONCERT_A_HZ)) - ratioToCents(round(440.0 / rounding) / round(h[pressedKeyIDs[0]].frequency / rounding));
    } else {
      pitchAdjustment += centsToRelativePitchBend(pitchAdjustmentCents);
    }
  }
  if (useDynamicJustIntonation && pressedKeyIDs.size() > 1) {
    //bool ratioFound = false;  // I might need this one later
    bool preferSmallRatios = true;  // if false - the closest found ratio will be chosen from the ratio table

    // detune within a 1/4 of a step, avoid wild detuning but cover the entire pitch range
    float errorThreshold = tuningState.etStepCents / 4.0;
    float deviation = INFINITY;
      float EDOCents = ratioToCents(h[pressedKeyIDs[0]].frequency / h[x].frequency);
    std::pair<byte, byte> selectedRatio;

    for (int i = 0; i < ratios.size(); i++) {
      auto ratio = ratios[i];
      float ratio0 = ratio.first;
      float ratio1 = ratio.second;
      //if(h[pressedKeyIDs[0]].note < h[x].note)
      //{
      //  std::swap(ratio1,ratio0);
      //}
      float ratioCents = ratioToCents(ratio0 / ratio1);

      if (std::abs(deviation) > std::abs(ratioCents - EDOCents)) {
        deviation = (EDOCents - ratioCents);
        selectedRatio.first = ratio0;
        selectedRatio.second = ratio1;
        if (preferSmallRatios && std::abs(deviation) < errorThreshold) {
          //ratioFound = true;
            break;
          }
        }
      }
    //if(ratioFound)
    {
    pitchAdjustment += centsToRelativePitchBend(deviation + basePitchOffset);
    }
  }
  h[x].jiRetune = pitchAdjustment;
  h[x].jiFrequencyMultiplier = pitchBendToFrequencyMultiplier(pitchAdjustment);
  return pitchAdjustment;
}

void RAM_FUNC(tryMIDInoteOn)(byte x) {
  if (displayPlayedNotes && screenSaverOn) {
    setNoteOverlayTemporaryWake(true);
    noteOverlayDirty = true;
  }

  // This gets called on any non-command hex that is not scale-locked.
  if (h[x].note >= 128) {
    return;
  }
  if (!(h[x].MIDIch)) {
    if (MPEpitchBendsNeeded == 1) {
      if (standardMidiMicrotonalActive) {
        h[x].MIDIch = h[x].mappedMidiChannel ? h[x].mappedMidiChannel : defaultMidiChannel;
      } else {
        h[x].MIDIch = defaultMidiChannel;
      }
    } else {
      uint8_t availableChannels = mpePlayableChannelCount();
      if (availableChannels == 0) {
        sendToLog("No MPE channels configured; skipped MIDI note");
      } else if (mpeChannelQueueActive) {
        byte channel = takeMPEChannel();
        if (!channel) {
          sendToLog("MPE pool was empty so did not play a MIDI note");
        } else {
          h[x].MIDIch = channel;
          sendToLog("Assigned MPE ch " + std::to_string(h[x].MIDIch) + " from pool");
        }
      } else {
        h[x].MIDIch = static_cast<byte>(mpeLowestChannel + positiveMod(h[x].stepsFromRoot, availableChannels));
      }
    }

    if (h[x].MIDIch) {
      pressedKeyIDs.push_back(x);  // Dynamic JI pressed key tracking
      justIntonationRetune(x);
      int16_t pitchBendValue = 0;
      // First, send the pitch bend (if applicable)
      if (MPEpitchBendsNeeded != 1) {
        pitchBendValue = combinedPitchBend(x);
        withMIDI([&](auto& M) { M.sendPitchBend(pitchBendValue, h[x].MIDIch); });  // ch 1-16
        if (extraMPE) { // if the extra MPE messages are enabled
          withMIDI([&](auto& M) {
            M.sendAfterTouch(velWheel.curValue, h[x].MIDIch);  // Channel Pressure
            M.sendControlChange(74, CC74value, h[x].MIDIch);   // CC74 (Timbre)
          });
        }
      }
      // Then, send the note-on message
      withMIDI([&](auto& M) { M.sendNoteOn(h[x].note, velWheel.curValue, h[x].MIDIch); });  // ch 1-16
      noteOverlayReleaseGraceUntil = 0;
      noteOverlayDirty = true;

      sendToLog(
        "Sent MIDI pitch bend: " + std::to_string(pitchBendValue) + " to ch " + std::to_string(h[x].MIDIch));
      sendToLog(
        "Sent MIDI noteOn: " + std::to_string(h[x].note) + " vel " + std::to_string(velWheel.curValue) + " ch " + std::to_string(h[x].MIDIch));
    }
  }
}

void RAM_FUNC(tryMIDInoteOff)(byte x) {
  // this gets called on any non-command hex
  // that is not scale-locked.
  if (h[x].MIDIch) {  // but just in case, check
    withMIDI([&](auto& M) { M.sendNoteOff(h[x].note, velWheel.curValue, h[x].MIDIch); });
    pressedKeyIDs.pop_back();  // Dynamic JI pressed key tracking
    h[x].jiRetune = 0;
    h[x].jiFrequencyMultiplier = 1.0f;
    sendToLog(
      "sent note off: " + std::to_string(h[x].note) + " vel " + std::to_string(velWheel.curValue) + " ch " + std::to_string(h[x].MIDIch));
    if (mpeChannelQueueActive && h[x].MIDIch >= mpeLowestChannel && h[x].MIDIch <= mpeHighestChannel) {
      if (extraMPE) { //if the extra MPE messages are enabled
        withMIDI([&](auto& M) {
          M.sendAfterTouch(0, h[x].MIDIch);                 // Channel Pressure
          M.sendControlChange(74, CC74value, h[x].MIDIch);  // CC74 (Timbre)
        });
      }
      releaseMPEChannel(h[x].MIDIch);
    }
    noteOverlayReleaseGraceUntil = runTime + DISPLAYED_NOTES_RELEASE_GRACE_MICROS;
    noteOverlayDirty = true;
    h[x].MIDIch = 0;
  }
}

/*
    Eight voice polyphony can be simulated.
    Any more voices and the
    resolution is too low to distinguish;
    also, the code becomes too slow to keep
    up with the poll interval. This value
    can be safely reduced below eight if
    there are issues.

    Note this is NOT the same as the MIDI
    polyphony limit, which is 15 (based
    on using channel 2 through 16 for
    polyphonic expression mode).
  */
#define POLYPHONY_LIMIT 8

void setupMIDI() {
  usb_midi.setStringDescriptor("HexBoard MIDI");  // Initialize MIDI, and listen to all MIDI channels
  UMIDI.begin(MIDI_CHANNEL_OMNI);                 // This will also call usb_midi's begin()
  SMIDI.begin(MIDI_CHANNEL_OMNI);
  UMIDI.turnThruOff();                            // prevent echoing incoming MIDI back out
  SMIDI.turnThruOff();                            // disable thru on DIN as well
  sendToLog("setupMIDI okay");
}

// @synth
/*
    This section of the code handles audio
    output via the piezo buzzer and/or the
    headphone jack (on hardware v1.2 only)
  */
#include "hardware/pwm.h"  // library of code to access the processor's built in pulse wave modulation features
#include "hardware/irq.h"  // library of code to let you interrupt code execution to run something of higher priority
/*
    It is more convenient to pre-define the correct
    pulse wave modulation slice and channel associated
    with the PIEZO_PIN on this processor (see RP2040
    manual) than to have it looked up each time.
  */
constexpr byte PIEZO_PIN = 23;
constexpr byte PIEZO_SLICE = 3;
constexpr byte PIEZO_CHNL = 1;
constexpr byte AJACK_PIN = 25;
constexpr byte AJACK_SLICE = 4;
constexpr byte AJACK_CHNL = 1;
// midiD takes the following bitwise flags
constexpr byte AUDIO_NONE = 0;
constexpr byte AUDIO_PIEZO = 1;
constexpr byte AUDIO_AJACK = 2;
constexpr byte AUDIO_BOTH = 3;
byte audioD = AUDIO_AJACK;
bool synthBuzzerEnabled = false;

inline bool audioJackAvailable() {
  return Hardware_Version == HARDWARE_V1_2;
}

inline bool decodeStoredBuzzerEnabled(uint8_t storedValue) {
  if (!audioJackAvailable()) {
    return true;
  }
  return (storedValue & AUDIO_PIEZO) != 0;
}

inline byte runtimeAudioDestination(bool buzzerEnabled) {
  if (!audioJackAvailable()) {
    return AUDIO_PIEZO;
  }
  return buzzerEnabled ? AUDIO_BOTH : AUDIO_AJACK;
}

inline void syncAudioDestinationToRuntime() {
  audioD = runtimeAudioDestination(synthBuzzerEnabled);
}

// ============================================================
// PWM AUDIO CONFIG
// ============================================================
// Set PWM_BITS to 8, 9, or 10 to control PWM resolution.
// 8-bit: wrap=254 (the 1.2-era default, and the safer fallback if the current
//         synth path sounds too harsh in the upper registers)
// 9-bit: wrap=511 (middle-ground test mode: lower quantization noise than 8-bit
//        while keeping the carrier about an octave higher than 10-bit)
// 10-bit: wrap=1023 (the default compromise: lower quantization noise, but a
//         much lower PWM carrier)
//
// At the project's 133MHz build target with clkdiv=1 and phase-correct PWM,
// carriers are roughly half the values below (e.g. 8-bit ~= 261kHz). At the
// former 250MHz target:
// - 8-bit carrier is about 488kHz
// - 9-bit carrier is about 244kHz
// - 10-bit carrier is about 122kHz
//
// High notes, especially sine waves, can sound noticeably harsher with 10-bit
// PWM on typical output stages because the PWM residue sits much closer to the
// audio band. We still keep 10-bit as the default compromise, but 8-bit
// remains a one-line fallback if the jack path gets too "screamy."
#ifndef PWM_BITS
#define PWM_BITS 10
#endif

#if (PWM_BITS == 8)
  constexpr uint16_t PWM_WRAP = 254;
  constexpr int32_t  PWM_MID  = 127;
  constexpr int32_t  SHAPE_CLAMP = 127;
  constexpr int      OUTPUT_SHIFT = 8;   // derived above
  constexpr int      ENV_TO_A_SHIFT = 9; // 65535 >> 9 ~= 127
#elif (PWM_BITS == 10)
  constexpr uint16_t PWM_WRAP = 1023;
  constexpr int32_t  PWM_MID  = 512;
  constexpr int32_t  SHAPE_CLAMP = 511;
  constexpr int      OUTPUT_SHIFT = 6;   // derived above
  constexpr int      ENV_TO_A_SHIFT = 7; // 65535 >> 7 ~= 512
#elif (PWM_BITS == 9)
  constexpr uint16_t PWM_WRAP = 511;
  constexpr int32_t  PWM_MID  = 256;
  constexpr int32_t  SHAPE_CLAMP = 255;
  constexpr int      OUTPUT_SHIFT = 7;   // midway between 8-bit and 10-bit gain staging
  constexpr int      ENV_TO_A_SHIFT = 8; // 65535 >> 8 ~= 256
#else
  #error "PWM_BITS must be 8, 9, or 10"
#endif
constexpr uint16_t PIEZO_OFF_THRESHOLD = (PWM_BITS == 8) ? 1 : ((PWM_BITS == 9) ? 2 : 4);
constexpr int32_t METRONOME_BEEP_LEVEL = SHAPE_CLAMP / 3;

inline void RAM_FUNC(writeAudioOutputLevels)(uint16_t piezoLevel, uint16_t jackLevel) {
  if (audioD & AUDIO_PIEZO) {
    pwm_set_chan_level(PIEZO_SLICE, PIEZO_CHNL, piezoLevel);
  } else {
    pwm_set_chan_level(PIEZO_SLICE, PIEZO_CHNL, 0);
  }

  if (audioD & AUDIO_AJACK) {
    pwm_set_chan_level(AJACK_SLICE, AJACK_CHNL, jackLevel);
  } else {
    pwm_set_chan_level(AJACK_SLICE, AJACK_CHNL, static_cast<uint16_t>(PWM_MID));
  }
}

inline int32_t RAM_FUNC(scalePiezoSample)(int32_t sample, uint16_t amplitude) {
  const int32_t product = sample * static_cast<int32_t>(amplitude);
  const bool negative = product < 0;
  const uint32_t magnitude = negative ? static_cast<uint32_t>(-product) : static_cast<uint32_t>(product);
#if (PWM_BITS == 8)
  uint32_t scaled = ((magnitude * 516u) + (1u << 15)) >> 16;  // ~= /127
#elif (PWM_BITS == 9)
  uint32_t scaled = ((magnitude * 257u) + (1u << 15)) >> 16;  // ~= /255
#else
  uint32_t scaled = (magnitude * 257u) >> 17;                 // ~= /511
#endif
  if (scaled > amplitude) {
    scaled = amplitude;
  }
  return negative ? -static_cast<int32_t>(scaled) : static_cast<int32_t>(scaled);
}

inline int32_t RAM_FUNC(applySynthDrive)(int32_t sample) {
  uint16_t gainQ8 = 256;
  switch (synthDrive) {
    case SYNTH_DRIVE_WARM: gainQ8 = 256; break;
    case SYNTH_DRIVE_EDGE: gainQ8 = 384; break;
    case SYNTH_DRIVE_DIRTY: gainQ8 = 640; break;
    case SYNTH_DRIVE_OFF:
    default:
      return sample;
  }

  int32_t x = (sample * static_cast<int32_t>(gainQ8)) >> 8;
  if (x > SHAPE_CLAMP) x = SHAPE_CLAMP;
  if (x < -SHAPE_CLAMP) x = -SHAPE_CLAMP;

  const bool negative = x < 0;
  const uint32_t mag = negative ? static_cast<uint32_t>(-x) : static_cast<uint32_t>(x);
#if (PWM_BITS == 8)
  constexpr uint8_t DRIVE_CLAMP_SHIFT = 7;
#elif (PWM_BITS == 9)
  constexpr uint8_t DRIVE_CLAMP_SHIFT = 8;
#else
  constexpr uint8_t DRIVE_CLAMP_SHIFT = 9;
#endif
  uint32_t cubeTerm = (((mag * mag) >> DRIVE_CLAMP_SHIFT) * mag) >> DRIVE_CLAMP_SHIFT;
  int32_t shaped = ((3 * static_cast<int32_t>(mag)) - static_cast<int32_t>(cubeTerm)) >> 1;
  if (shaped > SHAPE_CLAMP) shaped = SHAPE_CLAMP;
  return negative ? -shaped : shaped;
}
/*
    These definitions provide 8-bit samples to emulate.
    You can add your own as desired; it must
    be an array of 256 values, each from 0 to 255.
    Ideally the waveform is normalized so that the
    peaks are at 0 to 255, with 127 representing
    no wave movement.
  */
byte sine[] = {
  0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 2, 3, 3,
  4, 5, 6, 7, 8, 9, 10, 12, 13, 15, 16, 18, 19, 21, 23, 25,
  27, 29, 31, 33, 35, 37, 39, 42, 44, 46, 49, 51, 54, 56, 59, 62,
  64, 67, 70, 73, 76, 79, 81, 84, 87, 90, 93, 96, 99, 103, 106, 109,
  112, 115, 118, 121, 124, 127, 131, 134, 137, 140, 143, 146, 149, 152, 156, 159,
  162, 165, 168, 171, 174, 176, 179, 182, 185, 188, 191, 193, 196, 199, 201, 204,
  206, 209, 211, 213, 216, 218, 220, 222, 224, 226, 228, 230, 232, 234, 236, 237,
  239, 240, 242, 243, 245, 246, 247, 248, 249, 250, 251, 252, 252, 253, 254, 254,
  255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 255, 254, 254, 253, 252, 252,
  251, 250, 249, 248, 247, 246, 245, 243, 242, 240, 239, 237, 236, 234, 232, 230,
  228, 226, 224, 222, 220, 218, 216, 213, 211, 209, 206, 204, 201, 199, 196, 193,
  191, 188, 185, 182, 179, 176, 174, 171, 168, 165, 162, 159, 156, 152, 149, 146,
  143, 140, 137, 134, 131, 127, 124, 121, 118, 115, 112, 109, 106, 103, 99, 96,
  93, 90, 87, 84, 81, 79, 76, 73, 70, 67, 64, 62, 59, 56, 54, 51,
  49, 46, 44, 42, 39, 37, 35, 33, 31, 29, 27, 25, 23, 21, 19, 18,
  16, 15, 13, 12, 10, 9, 8, 7, 6, 5, 4, 3, 3, 2, 1, 1
};
byte strings[] = {
  0, 0, 0, 1, 3, 6, 10, 14, 20, 26, 33, 41, 50, 59, 68, 77,
  87, 97, 106, 115, 124, 132, 140, 146, 152, 157, 161, 164, 166, 167, 167, 167,
  165, 163, 160, 157, 153, 149, 144, 140, 135, 130, 126, 122, 118, 114, 111, 109,
  106, 104, 103, 101, 101, 100, 100, 100, 100, 101, 101, 102, 103, 103, 104, 105,
  106, 107, 108, 109, 110, 111, 113, 114, 115, 116, 117, 119, 120, 121, 123, 124,
  126, 127, 129, 131, 132, 134, 135, 136, 138, 139, 140, 141, 142, 144, 145, 146,
  147, 148, 149, 150, 151, 152, 152, 153, 154, 154, 155, 155, 155, 155, 154, 154,
  152, 151, 149, 146, 144, 140, 137, 133, 129, 125, 120, 115, 111, 106, 102, 98,
  95, 92, 90, 88, 88, 88, 89, 91, 94, 98, 103, 109, 115, 123, 131, 140,
  149, 158, 168, 178, 187, 196, 205, 214, 222, 229, 235, 241, 245, 249, 252, 254,
  255, 255, 255, 254, 253, 250, 248, 245, 242, 239, 236, 233, 230, 227, 224, 222,
  220, 218, 216, 215, 214, 213, 212, 211, 210, 210, 209, 208, 207, 206, 205, 203,
  201, 199, 197, 194, 191, 188, 184, 180, 175, 171, 166, 161, 156, 150, 145, 139,
  133, 127, 122, 116, 110, 105, 99, 94, 89, 84, 80, 75, 71, 67, 64, 61,
  58, 56, 54, 52, 50, 49, 48, 47, 46, 45, 45, 44, 43, 42, 41, 40,
  39, 37, 35, 33, 31, 28, 25, 22, 19, 16, 13, 10, 7, 5, 2, 1
};
byte clarinet[] = {
  0,
  0,
  2,
  7,
  14,
  21,
  30,
  38,
  47,
  54,
  61,
  66,
  70,
  72,
  73,
  74,
  73,
  73,
  72,
  71,
  70,
  71,
  72,
  74,
  76,
  80,
  84,
  88,
  93,
  97,
  101,
  105,
  109,
  111,
  113,
  114,
  114,
  114,
  113,
  112,
  111,
  110,
  109,
  109,
  109,
  110,
  112,
  114,
  116,
  118,
  121,
  123,
  126,
  127,
  128,
  129,
  128,
  127,
  126,
  123,
  121,
  118,
  116,
  114,
  112,
  110,
  109,
  109,
  109,
  110,
  111,
  112,
  113,
  114,
  114,
  114,
  113,
  111,
  109,
  105,
  101,
  97,
  93,
  88,
  84,
  80,
  76,
  74,
  72,
  71,
  70,
  71,
  72,
  73,
  73,
  74,
  73,
  72,
  70,
  66,
  61,
  54,
  47,
  38,
  30,
  21,
  14,
  7,
  2,
  0,
  0,
  2,
  9,
  18,
  31,
  46,
  64,
  84,
  105,
  127,
  150,
  171,
  191,
  209,
  224,
  237,
  246,
  252,
  255,
  255,
  253,
  248,
  241,
  234,
  225,
  217,
  208,
  201,
  194,
  189,
  185,
  183,
  182,
  181,
  182,
  182,
  183,
  184,
  185,
  184,
  183,
  181,
  179,
  175,
  171,
  167,
  162,
  158,
  154,
  150,
  146,
  144,
  142,
  141,
  141,
  141,
  142,
  143,
  144,
  145,
  146,
  146,
  146,
  145,
  143,
  141,
  139,
  136,
  134,
  132,
  129,
  128,
  127,
  126,
  127,
  128,
  129,
  132,
  134,
  136,
  139,
  141,
  143,
  145,
  146,
  146,
  146,
  145,
  144,
  143,
  142,
  141,
  141,
  141,
  142,
  144,
  146,
  150,
  154,
  158,
  162,
  167,
  171,
  175,
  179,
  181,
  183,
  184,
  185,
  184,
  183,
  182,
  182,
  181,
  182,
  183,
  185,
  189,
  194,
  201,
  208,
  217,
  225,
  234,
  241,
  248,
  253,
  255,
  255,
  252,
  246,
  237,
  224,
  209,
  191,
  171,
  150,
  127,
  105,
  84,
  64,
  46,
  31,
  18,
  9,
  2,
};
/*
    The sine wavetable benefits the most from
    interpolation because it has the fewest
    intentional harmonics to mask staircase
    artifacts in the upper registers.

    The phase accumulator already runs at 16-bit
    precision. This helper uses the low 8 phase
    bits as a fractional weight between adjacent
    8-bit table entries and returns a 16-bit
    sample in the same 0..65535 range used by
    the rest of the synth path.
  */
inline uint16_t interpolatedWaveSample(const byte* table, uint16_t phase) {
  uint8_t index = phase >> 8;
  uint8_t frac = phase & 0xFF;
  int32_t sampleA = table[index];
  int32_t sampleB = table[static_cast<uint8_t>(index + 1)];
  return static_cast<uint16_t>((sampleA << 8) + ((sampleB - sampleA) * static_cast<int32_t>(frac)));
}
/*
    The hybrid synth sound blends between
    square, saw, and triangle waveforms
    at different frequencies. Said frequencies
    are controlled via constants here.
  */
#define TRANSITION_SQUARE 220.0
#define TRANSITION_SAW_LOW 440.0
#define TRANSITION_SAW_HIGH 880.0
#define TRANSITION_TRIANGLE 1760.0
/*
    The poll interval represents how often a
    new sample value is emulated on the PWM
    hardware. It is the inverse of the digital
    audio sample rate. 24 microseconds has been
    determined to be the sweet spot, and corresponds
    to approximately 41 kHz, which is close to
    CD-quality (44.1 kHz). A shorter poll interval
    may produce more pleasant tones, but if the
    poll is too short then the code will not have
    enough time to calculate the new sample and
    the resulting audio becomes unstable and
    inaccurate.
  */
#define POLL_INTERVAL_IN_MICROSECONDS 24
constexpr uint8_t SYNTH_PITCH_SMOOTH_SHIFT = 9;
constexpr uint8_t SYNTH_MOD_SMOOTH_SHIFT = 9;
constexpr uint32_t audioPhaseIncrementFromHz(uint16_t hz) {
  return static_cast<uint32_t>((static_cast<uint64_t>(hz) * POLL_INTERVAL_IN_MICROSECONDS * 4294967296ULL) / 1000000ULL);
}
constexpr std::array<uint32_t, 12> synthVibratoPhaseIncrementOptions = {
  audioPhaseIncrementFromHz(1),
  audioPhaseIncrementFromHz(2),
  audioPhaseIncrementFromHz(3),
  audioPhaseIncrementFromHz(4),
  audioPhaseIncrementFromHz(5),
  audioPhaseIncrementFromHz(6),
  audioPhaseIncrementFromHz(7),
  audioPhaseIncrementFromHz(8),
  audioPhaseIncrementFromHz(9),
  audioPhaseIncrementFromHz(10),
  audioPhaseIncrementFromHz(11),
  audioPhaseIncrementFromHz(12)
};
constexpr uint16_t METRONOME_BEEP_SAMPLE_COUNT = (40000 + POLL_INTERVAL_IN_MICROSECONDS - 1) / POLL_INTERVAL_IN_MICROSECONDS;
constexpr uint32_t METRONOME_BEEP_NORMAL_INCREMENT = audioPhaseIncrementFromHz(1200);
constexpr uint32_t METRONOME_BEEP_ACCENT_INCREMENT = audioPhaseIncrementFromHz(1800);

inline void RAM_FUNC(recordISRProfileSample)(uint32_t startTime, uint8_t voices, uint8_t flags) {
  uint32_t dt = timer_hw->timerawl - startTime;
  if (dt < isrCycleMin) {
    isrCycleMin = dt;
  }
  if (dt > isrCycleMax) {
    isrCycleMax = dt;
    isrCycleMaxVoices = voices;
    isrCycleMaxFlags = flags;
  }
  if (dt > POLL_INTERVAL_IN_MICROSECONDS) {
    isrCycleOverrunCount++;
  }
  if (flags & ISR_PROFILE_FLAG_PIEZO_SCALE) {
    isrCyclePiezoScaleCount++;
  }
  isrCycleSum += dt;
  isrCycleCount++;
}

inline uint32_t oscillatorIncrementFromFrequency(float frequency) {
  if (frequency <= 0.0f) {
    return 0;
  }
  constexpr float incrementScale = static_cast<float>(POLL_INTERVAL_IN_MICROSECONDS) * 4294.967296f;  // 2^32 / 1,000,000
  float increment = frequency * incrementScale;
  const float maxIncrement = static_cast<float>(std::numeric_limits<uint32_t>::max());
  if (increment >= maxIncrement) {
    return std::numeric_limits<uint32_t>::max();
  }
  return static_cast<uint32_t>(round(increment));
}

inline void smoothUint32Toward(uint32_t& current, uint32_t target, uint8_t shift) {
  if (current == target) {
    return;
  }
  if (target > current) {
    uint32_t step = (target - current) >> shift;
    if (step == 0) {
      step = 1;
    }
    current += step;
    if (current > target) {
      current = target;
    }
  } else {
    uint32_t step = (current - target) >> shift;
    if (step == 0) {
      step = 1;
    }
    current -= step;
    if (current < target) {
      current = target;
    }
  }
}

inline void smoothUint16Toward(uint16_t& current, uint16_t target, uint8_t shift) {
  if (current == target) {
    return;
  }
  if (target > current) {
    uint16_t step = (target - current) >> shift;
    if (step == 0) {
      step = 1;
    }
    current += step;
    if (current > target) {
      current = target;
    }
  } else {
    uint16_t step = (current - target) >> shift;
    if (step == 0) {
      step = 1;
    }
    current -= step;
    if (current < target) {
      current = target;
    }
  }
}

inline uint32_t ticksFromMicros(uint32_t micros) {
  if (micros == 0) {
    return 0;
  }
  return (micros + POLL_INTERVAL_IN_MICROSECONDS - 1) / POLL_INTERVAL_IN_MICROSECONDS;
}

inline uint32_t RAM_FUNC(envelopeAudioLevel)(uint32_t level) {
  if (level > envelopeMaxLevel) {
    level = envelopeMaxLevel;
  }
  return level >> ENVELOPE_LEVEL_SCALE_SHIFT;
}

inline uint16_t RAM_FUNC(releaseIncrementForLevel)(uint32_t level) {
  if (level == 0) {
    return 1;
  }
  uint32_t bucket = (level - 1) >> ENVELOPE_RELEASE_INCREMENT_SHIFT;
  if (bucket >= envelopeReleaseIncrementByLevel.size()) {
    bucket = envelopeReleaseIncrementByLevel.size() - 1;
  }
  uint16_t increment = envelopeReleaseIncrementByLevel[bucket];
  return increment ? increment : 1;
}

inline uint16_t RAM_FUNC(effectReleaseIncrementForLevel)(uint8_t envelopeIndex, uint32_t level) {
  if (level == 0) {
    return 1;
  }
  uint32_t bucket = (level - 1) >> ENVELOPE_RELEASE_INCREMENT_SHIFT;
  if (bucket >= effectEnvelopeReleaseIncrementByLevel[envelopeIndex].size()) {
    bucket = effectEnvelopeReleaseIncrementByLevel[envelopeIndex].size() - 1;
  }
  uint16_t increment = effectEnvelopeReleaseIncrementByLevel[envelopeIndex][bucket];
  return increment ? increment : 1;
}

struct EnvelopeState {
  uint32_t level = 0;
  uint16_t releaseIncrement = 0;
  uint32_t holdTicksRemaining = 0;
  EnvelopeStage stage = EnvelopeStage::Idle;
};

inline void RAM_FUNC(resetEnvelopeState)(EnvelopeState& env) {
  env.level = 0;
  env.releaseIncrement = 0;
  env.holdTicksRemaining = 0;
  env.stage = EnvelopeStage::Idle;
}

std::array<EnvelopeState, POLYPHONY_LIMIT> envelopeStates;
std::array<std::array<EnvelopeState, POLYPHONY_LIMIT>, SYNTH_FX_ENVELOPE_COUNT> effectEnvelopeStates;
enum class EnvelopeCommand : uint8_t {
  None,
  StartAttack,
  StartRelease,
  Reset
};

// Core 0 publishes the latest envelope command for each voice, and the audio
// ISR on core 1 consumes it. The sequence byte tells the consumer whether a
// newer command has arrived since the last poll.
volatile uint8_t envelopeCommandValues[POLYPHONY_LIMIT] = {};
volatile uint8_t envelopeCommandPublishedSeq[POLYPHONY_LIMIT] = {};
std::array<uint8_t, POLYPHONY_LIMIT> envelopeCommandConsumedSeq = {};

// The opposite direction is simpler: core 1 only needs to tell core 0 that a
// voice has fully finished and can return to the free list. A sequence byte is
// enough because "voice finished" is an idempotent event.
volatile uint8_t voiceFreedPublishedSeq[POLYPHONY_LIMIT] = {};
std::array<uint8_t, POLYPHONY_LIMIT> voiceFreedConsumedSeq = {};
std::array<std::atomic<bool>, POLYPHONY_LIMIT> channelInUse = {};
std::array<std::atomic<uint32_t>, POLYPHONY_LIMIT> voiceGenerations;
std::array<std::atomic<int16_t>, POLYPHONY_LIMIT> synthChannelOwners;
std::atomic<uint32_t> nextVoiceGeneration = 1;
// Flag set by Core 0 before flash writes. When true, poll() outputs silence
// so the audio ISR resumes cleanly after flash operations (which disable all
// interrupts on both cores of the RP2040).
std::atomic<bool> flashWriteInProgress = false;
constexpr int16_t NO_SYNTH_OWNER = -1;
float pitchBendFactor = 1.0f;
std::array<uint8_t, POLYPHONY_LIMIT> releaseRetries = {};
std::array<uint8_t, POLYPHONY_LIMIT> releaseRetryCountdown = {};

constexpr uint8_t releaseRetryLimit = 2;
constexpr uint8_t releaseRetryDelayLoops = 2;

// Publish the newest command for one voice. The command byte is written first,
// then a memory barrier makes sure core 1 cannot observe the new sequence
// number before the matching command value is visible.
inline void publishEnvelopeCommand(uint8_t channel, EnvelopeCommand command) {
  envelopeCommandValues[channel] = static_cast<uint8_t>(command);
  __dmb();
  envelopeCommandPublishedSeq[channel] = static_cast<uint8_t>(envelopeCommandPublishedSeq[channel] + 1);
}

// Read the newest command once. Returning None means nothing new arrived since
// the last ISR iteration for this voice.
inline EnvelopeCommand consumeEnvelopeCommand(uint8_t channel) {
  uint8_t publishedSeq = envelopeCommandPublishedSeq[channel];
  if (publishedSeq == envelopeCommandConsumedSeq[channel]) {
    return EnvelopeCommand::None;
  }
  __dmb();
  EnvelopeCommand command = static_cast<EnvelopeCommand>(envelopeCommandValues[channel]);
  envelopeCommandConsumedSeq[channel] = publishedSeq;
  return command;
}

// Core 1 uses this when a release truly reaches zero. Core 0 later consumes
// the event and pushes the voice back into the available-channel queue.
inline void RAM_FUNC(publishVoiceFreed)(uint8_t channel) {
  __dmb();
  voiceFreedPublishedSeq[channel] = static_cast<uint8_t>(voiceFreedPublishedSeq[channel] + 1);
}

// Core 0 checks whether core 1 has published a newer "voice finished" event.
inline bool consumeVoiceFreed(uint8_t channel) {
  uint8_t publishedSeq = voiceFreedPublishedSeq[channel];
  if (publishedSeq == voiceFreedConsumedSeq[channel]) {
    return false;
  }
  __dmb();
  voiceFreedConsumedSeq[channel] = publishedSeq;
  return true;
}

// When core 0 immediately reuses a voice, any older pending "voice finished"
// event for that same channel must be ignored so it cannot free the new note.
inline void clearPendingVoiceFreed(uint8_t channel) {
  __dmb();
  voiceFreedConsumedSeq[channel] = voiceFreedPublishedSeq[channel];
}

void updateEnvelopeReleaseIncrementTable(EnvelopeParams& params, std::array<uint16_t, ENVELOPE_RELEASE_INCREMENT_BUCKETS>& releaseTable) {
  for (size_t bucket = 0; bucket < releaseTable.size(); ++bucket) {
    uint32_t bucketLevel = static_cast<uint32_t>(bucket + 1) << ENVELOPE_RELEASE_INCREMENT_SHIFT;
    if (bucketLevel > envelopeMaxLevel) {
      bucketLevel = envelopeMaxLevel;
    }
    uint32_t increment = (params.releaseTicks == 0)
                           ? std::numeric_limits<uint16_t>::max()
                           : std::max<uint32_t>(
                               1,
                               (bucketLevel + (params.releaseTicks >> 1)) / params.releaseTicks);
    if (increment > std::numeric_limits<uint16_t>::max()) {
      increment = std::numeric_limits<uint16_t>::max();
    }
    releaseTable[bucket] = static_cast<uint16_t>(increment);
  }
}

void updateEnvelopeParamsFromValues(EnvelopeParams& params,
                                    uint8_t& attackIndex,
                                    uint8_t& holdIndex,
                                    uint8_t& decayIndex,
                                    uint8_t& sustainLevel,
                                    uint8_t& releaseIndex,
                                    std::array<uint16_t, ENVELOPE_RELEASE_INCREMENT_BUCKETS>& releaseTable) {
  auto clampIndex = [](uint8_t& index) {
    if (index >= envelopeTimeMicrosOptions.size()) {
      index = static_cast<uint8_t>(envelopeTimeMicrosOptions.size() - 1);
    }
  };

  clampIndex(attackIndex);
  clampIndex(holdIndex);
  clampIndex(decayIndex);
  clampIndex(releaseIndex);

  uint32_t attackMicros = envelopeTimeMicrosOptions[attackIndex];
  params.attackTicks = ticksFromMicros(attackMicros);
  params.attackIncrement = (params.attackTicks == 0)
                             ? envelopeMaxLevel
                             : std::max<uint32_t>(1, (envelopeMaxLevel + params.attackTicks - 1) / params.attackTicks);

  uint32_t holdMicros = envelopeTimeMicrosOptions[holdIndex];
  params.holdTicks = ticksFromMicros(holdMicros);

  sustainLevel = std::min<uint8_t>(127, sustainLevel);
  params.sustainLevel = (static_cast<uint32_t>(sustainLevel) * envelopeMaxLevel) / 127;

  uint32_t decayMicros = envelopeTimeMicrosOptions[decayIndex];
  params.decayTicks = ticksFromMicros(decayMicros);
  if (params.decayTicks == 0 || params.sustainLevel >= envelopeMaxLevel) {
    params.decayIncrement = envelopeMaxLevel;
  } else {
    uint32_t difference = envelopeMaxLevel - params.sustainLevel;
    params.decayIncrement = std::max<uint32_t>(1, (difference + params.decayTicks - 1) / params.decayTicks);
  }

  uint32_t releaseMicros = envelopeTimeMicrosOptions[releaseIndex];
  params.releaseTicks = ticksFromMicros(releaseMicros);
  updateEnvelopeReleaseIncrementTable(params, releaseTable);
}

void updateEnvelopeParamsFromSettings() {
  updateEnvelopeParamsFromValues(envelopeParams,
                                 envelopeAttackIndex,
                                 envelopeHoldIndex,
                                 envelopeDecayIndex,
                                 envelopeSustainLevel,
                                 envelopeReleaseIndex,
                                 envelopeReleaseIncrementByLevel);
}

std::array<bool, SYNTH_FX_ENVELOPE_COUNT> synthEffectEnvelopeActive = { false, false };

inline int16_t synthEffectAmountDepth(uint8_t amountSetting) {
  return static_cast<int16_t>(amountSetting) - static_cast<int16_t>(SYNTH_FX_AMOUNT_OFF);
}

inline void RAM_FUNC(advanceEnvelopeFromAttackPeak)(const EnvelopeParams& params, EnvelopeState& env) {
  env.level = envelopeMaxLevel;
  if (params.holdTicks != 0) {
    env.stage = EnvelopeStage::Hold;
    env.holdTicksRemaining = params.holdTicks;
  } else if (params.decayTicks == 0 || params.sustainLevel >= envelopeMaxLevel) {
    env.stage = EnvelopeStage::Sustain;
    env.level = params.sustainLevel;
    env.holdTicksRemaining = 0;
  } else {
    env.stage = EnvelopeStage::Decay;
    env.holdTicksRemaining = 0;
  }
}

inline void RAM_FUNC(updateEnvelopeHoldStage)(const EnvelopeParams& params, EnvelopeState& env) {
  env.level = envelopeMaxLevel;
  if (env.holdTicksRemaining > 1) {
    --env.holdTicksRemaining;
    return;
  }
  env.holdTicksRemaining = 0;
  if (params.decayTicks == 0 || params.sustainLevel >= envelopeMaxLevel) {
    env.stage = EnvelopeStage::Sustain;
    env.level = params.sustainLevel;
  } else {
    env.stage = EnvelopeStage::Decay;
  }
}

void updateEffectEnvelopeParamsFromSettings(uint8_t envelopeIndex) {
  if (envelopeIndex >= SYNTH_FX_ENVELOPE_COUNT) {
    return;
  }
  updateEnvelopeParamsFromValues(effectEnvelopeParams[envelopeIndex],
                                 effectEnvelopeAttackIndex[envelopeIndex],
                                 effectEnvelopeHoldIndex[envelopeIndex],
                                 effectEnvelopeDecayIndex[envelopeIndex],
                                 effectEnvelopeSustainLevel[envelopeIndex],
                                 effectEnvelopeReleaseIndex[envelopeIndex],
                                 effectEnvelopeReleaseIncrementByLevel[envelopeIndex]);
  bool envelopeShapeActive = (effectEnvelopeAttackIndex[envelopeIndex] != 0)
                          || (effectEnvelopeHoldIndex[envelopeIndex] != 0)
                          || (effectEnvelopeDecayIndex[envelopeIndex] != 0)
                          || (effectEnvelopeSustainLevel[envelopeIndex] != 0)
                          || (effectEnvelopeReleaseIndex[envelopeIndex] != 0);
  synthEffectEnvelopeActive[envelopeIndex] = envelopeShapeActive && synthEffectAmountDepth(effectEnvelopeAmount[envelopeIndex]) != 0;
}

void updateEffectEnvelopeParamsFromSettings() {
  for (uint8_t envelopeIndex = 0; envelopeIndex < SYNTH_FX_ENVELOPE_COUNT; ++envelopeIndex) {
    updateEffectEnvelopeParamsFromSettings(envelopeIndex);
  }
}
/*
    This defines which hardware alarm
    and interrupt address are used
    to time the call of the poll() function.
  */
#define ALARM_NUM 2
#define ALARM_IRQ TIMER_IRQ_2
/*
    A basic EQ level can be stored to perform
    simple loudness adjustments at certain
    frequencies where human hearing is sensitive.

    By default it's off but you can change this
    flag to "true" to enable it. This may also
    be moved to a Advanced menu option.
  */
#define EQUAL_LOUDNESS_ADJUST true
/*
    This class defines a virtual oscillator.
    It stores an oscillation frequency in
    the form of an increment value, which is
    how much a counter would have to be increased
    every time the poll() interval is reached,
    such that the high 16 bits of the phase counter
    loop across the waveform at the right frequency.

    The value of the counter is useful for reading
    a waveform sample, so that an analog signal
    can be emulated by reading the sample at each
    poll() based on how far the phase has moved
    through one waveform cycle.
  */
class oscillator {
public:
  uint32_t increment = 0;        // current Q16.16 phase increment smoothed by the audio ISR
  uint32_t targetIncrement = 0;  // target Q16.16 phase increment from the control path
  uint32_t counter = 0;          // Q16.16 phase accumulator; high 16 bits are the waveform phase
  byte a = 127;
  byte b = 128;
  byte c = 255;
  uint16_t ab = 0;
  uint16_t cd = 0;
  byte eq = 0;
};
oscillator synth[POLYPHONY_LIMIT];  // maximum polyphony
std::queue<byte> synthChQueue;
byte attenuation[] = { 64, 24, 17, 14, 12, 11, 10, 9, 8 };  // RAM-resident; read by poll() every audio tick.
uint16_t synthModValueQ8 = 0;
uint32_t synthVibratoPhase = 0;
uint32_t synthVibratoPhaseIncrement = synthVibratoPhaseIncrementOptions[SYNTH_VIBRATO_SPEED_DEFAULT];
volatile uint16_t metronomeBeepSamplesRemaining = 0;
volatile uint32_t metronomeBeepPhaseIncrement = METRONOME_BEEP_NORMAL_INCREMENT;
uint32_t metronomeBeepPhase = 0;

byte arpeggiatingNow = UNUSED_NOTE;  // if this is 255, set to off (0% duty cycle)
uint64_t arpeggiateTime = 0;         // Used to keep track of when this note started playing in ARPEG mode
uint64_t arpeggiateLength = 62500;   // default: 1/32 note at 120 BPM

inline uint8_t RAM_FUNC(smoothedSynthModValue)() {
  int16_t targetValue = modWheel.curValue;
  if (targetValue < 0) {
    targetValue = 0;
  } else if (targetValue > 127) {
    targetValue = 127;
  }
  const uint16_t targetQ8 = static_cast<uint16_t>(targetValue) << 8;
  smoothUint16Toward(synthModValueQ8, targetQ8, SYNTH_MOD_SMOOTH_SHIFT);
  return static_cast<uint8_t>((synthModValueQ8 + 128u) >> 8);
}

void updateSynthVibratoParams() {
  if (synthModTarget > SYNTH_MOD_TARGET_PITCH) {
    synthModTarget = SYNTH_MOD_TARGET_TONE;
  }
  if (synthModAmount > SYNTH_MOD_AMOUNT_FULL) {
    synthModAmount = SYNTH_MOD_AMOUNT_FULL;
  }
  for (uint8_t envelopeIndex = 0; envelopeIndex < SYNTH_FX_ENVELOPE_COUNT; ++envelopeIndex) {
    if (effectEnvelopeTarget[envelopeIndex] > SYNTH_MOD_TARGET_PITCH) {
      effectEnvelopeTarget[envelopeIndex] = SYNTH_MOD_TARGET_TONE;
    }
    if (effectEnvelopeAmount[envelopeIndex] > SYNTH_FX_AMOUNT_FULL) {
      effectEnvelopeAmount[envelopeIndex] = SYNTH_FX_AMOUNT_FULL;
    }
  }
  if (synthVibratoSpeed >= synthVibratoPhaseIncrementOptions.size()) {
    synthVibratoSpeed = SYNTH_VIBRATO_SPEED_DEFAULT;
  }
  synthVibratoPhaseIncrement = synthVibratoPhaseIncrementOptions[synthVibratoSpeed];
}

inline uint8_t RAM_FUNC(scaleSynthModAmount)(uint8_t modValue) {
  if (synthModAmount >= SYNTH_MOD_AMOUNT_FULL) {
    return modValue;
  }
  return static_cast<uint8_t>((static_cast<uint16_t>(modValue) * static_cast<uint16_t>(synthModAmount) + 64u) >> 7);
}

inline int16_t RAM_FUNC(effectEnvelopeModValue)(uint8_t envelopeIndex, uint8_t target, const EnvelopeState& env) {
  int16_t depth = synthEffectAmountDepth(effectEnvelopeAmount[envelopeIndex]);
  if (depth == 0) {
    return 0;
  }
  bool negativeVibrato = target == SYNTH_MOD_TARGET_VIBRATO && depth < 0;
  if (env.stage == EnvelopeStage::Idle && !negativeVibrato) {
    return 0;
  }

  uint32_t level = env.level;
  if (level > envelopeMaxLevel) {
    level = envelopeMaxLevel;
  }
  uint32_t value = (level + ENVELOPE_MOD_VALUE_ROUND) >> ENVELOPE_MOD_VALUE_SHIFT;
  if (value > 127) {
    value = 127;
  }

  uint16_t absDepth = static_cast<uint16_t>(depth > 0 ? depth : -depth);
  uint16_t scaled = static_cast<uint16_t>((value * (absDepth + 1u)) >> 7);
  if (scaled > 127) {
    scaled = 127;
  }
  if (negativeVibrato) {
    return static_cast<int16_t>(absDepth - scaled);
  }
  int16_t signedValue = static_cast<int16_t>(scaled);
  return (depth < 0) ? -signedValue : signedValue;
}

inline void RAM_FUNC(startEffectEnvelopeAttack)(uint8_t envelopeIndex, EnvelopeState& env) {
  EnvelopeParams& params = effectEnvelopeParams[envelopeIndex];
  env.releaseIncrement = 0;
  env.holdTicksRemaining = 0;
  if (params.attackTicks == 0) {
    advanceEnvelopeFromAttackPeak(params, env);
  } else {
    env.stage = EnvelopeStage::Attack;
    env.level = 0;
  }
}

inline void RAM_FUNC(startEffectEnvelopeRelease)(uint8_t envelopeIndex, EnvelopeState& env) {
  EnvelopeParams& params = effectEnvelopeParams[envelopeIndex];
  if (params.releaseTicks == 0 || env.level == 0) {
    resetEnvelopeState(env);
    return;
  }
  env.stage = EnvelopeStage::Release;
  env.releaseIncrement = effectReleaseIncrementForLevel(envelopeIndex, env.level);
}

inline void RAM_FUNC(updateEffectEnvelopeState)(uint8_t envelopeIndex, EnvelopeState& env) {
  EnvelopeParams& params = effectEnvelopeParams[envelopeIndex];
  switch (env.stage) {
    case EnvelopeStage::Attack: {
      uint32_t nextLevel = env.level + params.attackIncrement;
      if (env.level >= envelopeMaxLevel || nextLevel >= envelopeMaxLevel) {
        advanceEnvelopeFromAttackPeak(params, env);
      } else {
        env.level = nextLevel;
      }
      break;
    }
    case EnvelopeStage::Hold:
      updateEnvelopeHoldStage(params, env);
      break;
    case EnvelopeStage::Decay:
      if (params.decayTicks == 0 || params.sustainLevel >= envelopeMaxLevel) {
        env.stage = EnvelopeStage::Sustain;
        env.level = params.sustainLevel;
      } else if (env.level > params.sustainLevel) {
        uint32_t nextLevel = (env.level > params.decayIncrement) ? (env.level - params.decayIncrement) : 0;
        if (nextLevel <= params.sustainLevel) {
          env.level = params.sustainLevel;
          env.stage = EnvelopeStage::Sustain;
        } else {
          env.level = nextLevel;
        }
      } else {
        env.level = params.sustainLevel;
        env.stage = EnvelopeStage::Sustain;
      }
      break;
    case EnvelopeStage::Sustain:
      env.level = params.sustainLevel;
      break;
    case EnvelopeStage::Release:
      if (params.releaseTicks == 0 || env.releaseIncrement == 0 || env.level <= env.releaseIncrement) {
        resetEnvelopeState(env);
      } else {
        env.level -= env.releaseIncrement;
      }
      break;
    case EnvelopeStage::Idle:
    default:
      env.level = 0;
      break;
  }
}

inline uint32_t RAM_FUNC(applySynthVibrato)(uint32_t increment, int16_t vibratoAmount) {
  if (vibratoAmount == 0) {
    return increment;
  }

  int32_t offset = (static_cast<int32_t>(increment >> 16) * static_cast<int32_t>(vibratoAmount)) >> 2;
  if (offset < 0) {
    uint32_t negativeOffset = static_cast<uint32_t>(-offset);
    return (negativeOffset >= increment) ? 0 : (increment - negativeOffset);
  }

  uint32_t positiveOffset = static_cast<uint32_t>(offset);
  if (std::numeric_limits<uint32_t>::max() - increment < positiveOffset) {
    return std::numeric_limits<uint32_t>::max();
  }
  return increment + positiveOffset;
}

inline uint16_t RAM_FUNC(applySynthTonePhaseWarp)(uint16_t phase, int16_t toneAmount) {
  uint16_t triangle = (phase & 0x8000) ? static_cast<uint16_t>(0xFFFFu - phase) : phase;
  uint16_t depth = static_cast<uint16_t>(toneAmount < 0 ? -toneAmount : toneAmount);
  uint16_t offset = static_cast<uint16_t>(((static_cast<uint32_t>(triangle) * static_cast<uint32_t>(depth)) * 5u) >> 8);
  return (toneAmount < 0) ? static_cast<uint16_t>(phase - offset)
                          : static_cast<uint16_t>(phase + offset);
}

inline uint16_t RAM_FUNC(applySynthSawToneShape)(uint16_t value, int16_t toneAmount) {
  int32_t centered = static_cast<int32_t>(value) - 32768;
  int32_t magnitude = centered < 0 ? -centered : centered;
  if (magnitude > 32767) {
    magnitude = 32767;
  }
  uint16_t depth = static_cast<uint16_t>(toneAmount < 0 ? -toneAmount : toneAmount);
  int32_t curve = (centered * (32767 - magnitude)) >> 15;
  int32_t delta = (curve * static_cast<int32_t>(depth)) >> 4;
  centered = (toneAmount < 0) ? (centered - delta) : (centered + delta);
  if (centered < -32768) {
    centered = -32768;
  } else if (centered > 32767) {
    centered = 32767;
  }
  return static_cast<uint16_t>(centered + 32768);
}

inline void RAM_FUNC(addSynthTargetAmount)(uint8_t target,
                                           int16_t amount,
                                           int16_t& toneAmount,
                                           int16_t& vibratoAmount,
                                           int16_t& pitchAmount) {
  if (amount == 0) {
    return;
  }
  int16_t* destination = nullptr;
  switch (target) {
    case SYNTH_MOD_TARGET_TONE:
      destination = &toneAmount;
      break;
    case SYNTH_MOD_TARGET_VIBRATO:
      destination = &vibratoAmount;
      break;
    case SYNTH_MOD_TARGET_PITCH:
      destination = &pitchAmount;
      break;
    default:
      return;
  }
  int16_t combined = static_cast<int16_t>(*destination + amount);
  if (combined > 127) {
    combined = 127;
  } else if (combined < -127) {
    combined = -127;
  }
  *destination = combined;
}

inline uint32_t RAM_FUNC(saturatingAddU32)(uint32_t value, uint32_t addend) {
  if (std::numeric_limits<uint32_t>::max() - value < addend) {
    return std::numeric_limits<uint32_t>::max();
  }
  return value + addend;
}

inline uint32_t RAM_FUNC(applySynthPitchMod)(uint32_t increment, int16_t pitchAmount) {
  if (pitchAmount == 0) {
    return increment;
  }
  if (pitchAmount > 0) {
    if (pitchAmount >= 127) {
      return saturatingAddU32(increment, increment);
    }
    uint32_t offset = (increment >> 7) * static_cast<uint32_t>(pitchAmount);
    return saturatingAddU32(increment, offset);
  }

  uint16_t depth = static_cast<uint16_t>(-pitchAmount);
  if (depth >= 127) {
    return increment >> 1;
  }
  uint32_t offset = (increment >> 8) * static_cast<uint32_t>(depth);
  return (offset >= increment) ? 0 : (increment - offset);
}

inline int32_t RAM_FUNC(readMetronomeBeepSample)() {
  uint16_t remaining = metronomeBeepSamplesRemaining;
  if (remaining == 0) {
    return 0;
  }

  metronomeBeepSamplesRemaining = remaining - 1;
  metronomeBeepPhase += metronomeBeepPhaseIncrement;
  int32_t sample = (metronomeBeepPhase & 0x80000000u) ? METRONOME_BEEP_LEVEL : -METRONOME_BEEP_LEVEL;
  return (sample * static_cast<int32_t>(velWheel.curValue)) >> 7;
}

inline bool RAM_FUNC(metronomeBrightnessSelected)() {
  return metronomeMode == METRONOME_MODE_BRIGHTNESS;
}

inline bool RAM_FUNC(metronomeSideButtonsSelected)() {
  return metronomeMode == METRONOME_MODE_SIDE_BUTTONS;
}

inline bool metronomeBeepSelected() {
  return metronomeMode == METRONOME_MODE_BEEP;
}

inline bool metronomeEnabled() {
  return metronomeMode != METRONOME_MODE_OFF;
}

inline bool RAM_FUNC(metronomeVisualFlashActive)() {
  return (metronomeBrightnessSelected() || metronomeSideButtonsSelected()) && runTime < metronomeVisualFlashUntil;
}

void resetMetronomeState() {
  metronomeBeatCursor = 0;
  metronomeNextBeatTime = 0;
  metronomeVisualFlashUntil = 0;
  metronomeAccent = false;
  metronomeBeepSamplesRemaining = 0;
}

void updateMetronomeTiming() {
  if (metronomeMode > METRONOME_MODE_SIDE_BUTTONS) {
    metronomeMode = METRONOME_MODE_OFF;
  }
  if (metronomeSignatureIndex >= METRONOME_SIGNATURE_COUNT) {
    metronomeSignatureIndex = 0;
  }

  const MetronomeSignature& signature = metronomeSignatures[metronomeSignatureIndex];
  metronomeBeatsPerMeasure = signature.beats ? signature.beats : 1;
  uint8_t noteValue = signature.noteValue ? signature.noteValue : 4;

  uint32_t bpm = synthBPM;
  if (bpm == 0) {
    bpm = 1;
  }
  uint64_t wholeNoteMicros = (240000000ULL + (bpm / 2)) / bpm;
  metronomeBeatIntervalMicros = (wholeNoteMicros + (noteValue / 2)) / noteValue;
  if (metronomeBeatIntervalMicros == 0) {
    metronomeBeatIntervalMicros = 1;
  }
  resetMetronomeState();
}

void triggerMetronomeBeat(bool accent) {
  constexpr uint64_t METRONOME_VISUAL_FLASH_MICROS = 125000;
  metronomeAccent = accent;

  if (metronomeBrightnessSelected() || metronomeSideButtonsSelected()) {
    metronomeVisualFlashUntil = runTime + METRONOME_VISUAL_FLASH_MICROS;
  }
  if (metronomeBeepSelected()) {
    metronomeBeepPhaseIncrement = accent ? METRONOME_BEEP_ACCENT_INCREMENT : METRONOME_BEEP_NORMAL_INCREMENT;
    metronomeBeepSamplesRemaining = METRONOME_BEEP_SAMPLE_COUNT;
  }
}

void runMetronome() {
  if (!metronomeEnabled() || delegatedControl) {
    return;
  }

  if (metronomeNextBeatTime == 0) {
    metronomeNextBeatTime = runTime;
  }

  while (runTime >= metronomeNextBeatTime) {
    bool accent = (metronomeBeatCursor == 0);
    triggerMetronomeBeat(accent);
    metronomeBeatCursor = static_cast<uint8_t>((metronomeBeatCursor + 1) % metronomeBeatsPerMeasure);
    metronomeNextBeatTime += metronomeBeatIntervalMicros;
  }
}

void metronomeModeChanged() {
  resetMetronomeState();
}

void updateArpeggiatorTiming() {
  uint32_t bpm = synthBPM;
  if (bpm == 0) {
    bpm = 1;
  }
  uint32_t division = arpeggiatorDivision;
  if (division == 0) {
    division = 1;
  }

  const uint64_t wholeNoteMicros = (240000000ULL + (bpm / 2)) / bpm;  // four quarter notes in microseconds
  arpeggiateLength = (wholeNoteMicros + (division / 2)) / division;
  if (arpeggiateLength == 0) {
    arpeggiateLength = 1;
  }
  updateMetronomeTiming();
}

// RUN ON CORE 2
void RAM_FUNC(poll)() {
  hw_clear_bits(&timer_hw->intr, 1u << ALARM_NUM);
  timer_hw->alarm[ALARM_NUM] = readClock() + POLL_INTERVAL_IN_MICROSECONDS;
  // While flash is being written, interrupts are disabled on both cores.
  // When the ISR resumes afterward, output silence to avoid glitch artifacts.
  if (flashWriteInProgress.load(std::memory_order_relaxed)) {
    writeAudioOutputLevels(0, static_cast<uint16_t>(PWM_MID));
    return;
  }
  uint32_t _isrStart = isrProfilingEnabled ? timer_hw->timerawl : 0;
  int32_t mix = 0;    // signed accumulator stays well within int32_t bounds
  const int32_t metronomeSample = readMetronomeBeepSample();
  const bool metronomeAudible = metronomeSample != 0;
  const uint8_t synthModValue = scaleSynthModAmount(smoothedSynthModValue());
  int16_t wheelToneModValue = 0;
  int16_t wheelVibratoModValue = 0;
  int16_t wheelPitchModValue = 0;
  addSynthTargetAmount(synthModTarget, synthModValue, wheelToneModValue, wheelVibratoModValue, wheelPitchModValue);
  int16_t synthVibratoSample = 0;
  bool synthVibratoSampleReady = false;
  // ============================================================
  // Smooth poly loudness normalization
  // Old behavior: scale by integer "voices" count.
  // Problem: when a voice fades out and becomes inactive, voices--
  // causes a sudden gain jump (audible).
  //
  // New behavior: compute an "effective voice count" from the sum of
  // envelope levels. As a voice releases, its envelope contribution
  // smoothly approaches 0, so the normalization changes smoothly too.
  // ============================================================
  uint32_t envSum = 0;   // sum of audible envelope levels across active voices (0..8*65535)
  byte voices = 0;
  uint8_t profileFlags = 0;

  uint16_t p;
  byte t;
  for (byte i = 0; i < POLYPHONY_LIMIT; i++) {
    EnvelopeState& env = envelopeStates[i];

    EnvelopeCommand pendingCommand = consumeEnvelopeCommand(i);
    switch (pendingCommand) {
      case EnvelopeCommand::StartAttack: {
        env.releaseIncrement = 0;
        env.holdTicksRemaining = 0;
        if (envelopeParams.attackTicks == 0) {
          advanceEnvelopeFromAttackPeak(envelopeParams, env);
        } else {
          env.stage = EnvelopeStage::Attack;
          env.level = 0;
        }
        for (uint8_t envelopeIndex = 0; envelopeIndex < SYNTH_FX_ENVELOPE_COUNT; ++envelopeIndex) {
          EnvelopeState& effectEnv = effectEnvelopeStates[envelopeIndex][i];
          if (synthEffectEnvelopeActive[envelopeIndex]) {
            startEffectEnvelopeAttack(envelopeIndex, effectEnv);
          } else {
            resetEnvelopeState(effectEnv);
          }
        }
        break;
      }
      case EnvelopeCommand::StartRelease: {
        if (envelopeParams.releaseTicks == 0 || env.level == 0) {
          env.level = 0;
          env.stage = EnvelopeStage::Idle;
          synth[i].increment = 0;
          synth[i].targetIncrement = 0;
          synth[i].counter = 0;
          publishVoiceFreed(i);
        } else {
          env.stage = EnvelopeStage::Release;
          profileFlags |= ISR_PROFILE_FLAG_RELEASE_START;
          if (_isrStart) {
            isrCycleReleaseStartCount++;
          }
          env.releaseIncrement = releaseIncrementForLevel(env.level);
        }
        for (uint8_t envelopeIndex = 0; envelopeIndex < SYNTH_FX_ENVELOPE_COUNT; ++envelopeIndex) {
          EnvelopeState& effectEnv = effectEnvelopeStates[envelopeIndex][i];
          if (synthEffectEnvelopeActive[envelopeIndex]) {
            startEffectEnvelopeRelease(envelopeIndex, effectEnv);
          } else {
            resetEnvelopeState(effectEnv);
          }
        }
        break;
      }
      case EnvelopeCommand::Reset: {
        resetEnvelopeState(env);
        for (uint8_t envelopeIndex = 0; envelopeIndex < SYNTH_FX_ENVELOPE_COUNT; ++envelopeIndex) {
          resetEnvelopeState(effectEnvelopeStates[envelopeIndex][i]);
        }
        synth[i].increment = 0;
        synth[i].targetIncrement = 0;
        synth[i].counter = 0;
        channelInUse[i].store(false, std::memory_order_relaxed);
        voiceGenerations[i].store(0, std::memory_order_relaxed);
        break;
      }
      case EnvelopeCommand::None:
      default:
        break;
    }

    if (!synth[i].targetIncrement && env.stage == EnvelopeStage::Idle) {
      continue;
    }

    switch (env.stage) {
      case EnvelopeStage::Attack: {
        uint32_t nextLevel = env.level + envelopeParams.attackIncrement;
        if (env.level >= envelopeMaxLevel || nextLevel >= envelopeMaxLevel) {
          advanceEnvelopeFromAttackPeak(envelopeParams, env);
        } else {
          env.level = nextLevel;
        }
        break;
      }
      case EnvelopeStage::Hold:
        updateEnvelopeHoldStage(envelopeParams, env);
        break;
      case EnvelopeStage::Decay:
        if (envelopeParams.decayTicks == 0 || envelopeParams.sustainLevel >= envelopeMaxLevel) {
          env.stage = EnvelopeStage::Sustain;
          env.level = envelopeParams.sustainLevel;
        } else if (env.level > envelopeParams.sustainLevel) {
          uint32_t nextLevel = (env.level > envelopeParams.decayIncrement) ? (env.level - envelopeParams.decayIncrement) : 0;
          if (nextLevel <= envelopeParams.sustainLevel) {
            env.level = envelopeParams.sustainLevel;
            env.stage = EnvelopeStage::Sustain;
          } else {
            env.level = nextLevel;
          }
        } else {
          env.level = envelopeParams.sustainLevel;
          env.stage = EnvelopeStage::Sustain;
        }
        break;
      case EnvelopeStage::Sustain:
        env.level = envelopeParams.sustainLevel;
        break;
      case EnvelopeStage::Release:
        if (envelopeParams.releaseTicks == 0 || env.releaseIncrement == 0 || env.level <= env.releaseIncrement) {
          env.level = 0;
          env.stage = EnvelopeStage::Idle;
          synth[i].increment = 0;
          synth[i].targetIncrement = 0;
          synth[i].counter = 0;
          publishVoiceFreed(i);
        } else {
          env.level -= env.releaseIncrement;
        }
        break;
      case EnvelopeStage::Idle:
      default:
        env.level = 0;
        synth[i].increment = 0;
        synth[i].targetIncrement = 0;
        synth[i].counter = 0;
        for (uint8_t envelopeIndex = 0; envelopeIndex < SYNTH_FX_ENVELOPE_COUNT; ++envelopeIndex) {
          resetEnvelopeState(effectEnvelopeStates[envelopeIndex][i]);
        }
        continue;
    }

    if (env.stage == EnvelopeStage::Idle || env.level == 0 || !synth[i].targetIncrement) {
      continue;
    }

    int16_t voiceToneModValue = wheelToneModValue;
    int16_t voiceVibratoModValue = wheelVibratoModValue;
    int16_t voicePitchModValue = wheelPitchModValue;
    for (uint8_t envelopeIndex = 0; envelopeIndex < SYNTH_FX_ENVELOPE_COUNT; ++envelopeIndex) {
      EnvelopeState& effectEnv = effectEnvelopeStates[envelopeIndex][i];
      if (synthEffectEnvelopeActive[envelopeIndex]) {
        updateEffectEnvelopeState(envelopeIndex, effectEnv);
        addSynthTargetAmount(effectEnvelopeTarget[envelopeIndex],
                             effectEnvelopeModValue(envelopeIndex, effectEnvelopeTarget[envelopeIndex], effectEnv),
                             voiceToneModValue,
                             voiceVibratoModValue,
                             voicePitchModValue);
      }
    }

    smoothUint32Toward(synth[i].increment, synth[i].targetIncrement, SYNTH_PITCH_SMOOTH_SHIFT);
    uint32_t phaseIncrement = synth[i].increment;
    if (voicePitchModValue != 0) {
      phaseIncrement = applySynthPitchMod(phaseIncrement, voicePitchModValue);
    }
    int16_t voiceVibratoAmount = 0;
    if (voiceVibratoModValue != 0) {
      if (!synthVibratoSampleReady) {
        synthVibratoPhase += synthVibratoPhaseIncrement;
        synthVibratoSample = static_cast<int16_t>(sine[synthVibratoPhase >> 24]) - 128;
        synthVibratoSampleReady = true;
      }
      voiceVibratoAmount = synthVibratoSample * static_cast<int16_t>(voiceVibratoModValue);
    }
    if (voiceVibratoAmount != 0) {
      phaseIncrement = applySynthVibrato(phaseIncrement, voiceVibratoAmount);
    }
    synth[i].counter += phaseIncrement;  // high 16 bits loop from 65535 -> 0
    p = static_cast<uint16_t>(synth[i].counter >> 16);
    if (voiceToneModValue != 0 && currWave != WAVEFORM_SQUARE && currWave != WAVEFORM_SAW) {
      p = applySynthTonePhaseWarp(p, voiceToneModValue);
    }
    t = p >> 8;
    switch (currWave) {
      case WAVEFORM_SAW:
        if (voiceToneModValue != 0) {
          p = applySynthSawToneShape(p, voiceToneModValue);
        }
        break;
      case WAVEFORM_TRIANGLE: p = 2 * ((p >> 15) ? p : (65535 - p)); break;
      case WAVEFORM_SQUARE: p = 0 - (p > (32768 - static_cast<int32_t>(voiceToneModValue) * 14 * 16)); break;
      case WAVEFORM_HYBRID:
        if (t <= synth[i].a) {
          p = 0;
        } else if (t < synth[i].b) {
          p = (t - synth[i].a) * synth[i].ab;
        } else if (t <= synth[i].c) {
          p = 65535;
        } else {
          p = (256 - t) * synth[i].cd;
        }
        break;
      case WAVEFORM_SINE: p = interpolatedWaveSample(sine, p); break;
      case WAVEFORM_STRINGS: p = strings[t] << 8; break;
      case WAVEFORM_CLARINET: p = clarinet[t] << 8; break;
      default: break;
    }

    // Convert unipolar 0..65535 waveform into bipolar signed audio sample.
    // Centering improves headroom and reduces asymmetric clipping.
    int32_t s = (int32_t)p - 32768;  // -32768..+32767

    // Apply crude "equal loudness" compensation.
    // eq is 0..8. Treat 8 as roughly "neutral" gain.
    s = (s * (int32_t)synth[i].eq) >> 3;

    // Apply the audible envelope level (0..65535). The envelope state keeps
    // fractional bits for long times, but the mix multiply stays 32-bit.
    uint32_t envAudio = envelopeAudioLevel(env.level);
    s = (s * static_cast<int32_t>(envAudio)) >> 16;

    // Accumulate signed mix
    mix += s;

    // For Step 1 smooth normalization:
    envSum += envAudio;
    ++voices;
  }

  // Compute effective voices in Q8 (fixed-point, 8 fractional bits).
  // Approximate division by 65535 using >> 8, since 65535 ≈ 65536.
  // Examples:
  //  - 1 full voice: envSum ≈ 65535 => (envSum + 128) >> 8 ≈ 256  => 1.00 voices
  //  - 8 full voices: envSum ≈ 524280 => >> 8 ≈ 2048 => 8.00 voices
  uint16_t effectiveVoicesQ8 = (uint16_t)((envSum + 128u) >> 8);  // 0..2048

  // Convert to table index 0..8 and fractional part for interpolation
  uint8_t vInt = effectiveVoicesQ8 >> 8;          // 0..8
  uint8_t vFrac = effectiveVoicesQ8 & 0xFF;       // 0..255

  if (vInt > 8) vInt = 8;                         // safety

  // Smoothly interpolate attenuation between adjacent entries.
  // attenuation[] is in "64 == full scale" units.
  uint8_t a0 = attenuation[vInt];
  uint8_t a1 = attenuation[(vInt < 8) ? (vInt + 1) : 8];

  // Linear interpolation: a = a0 + (a1 - a0) * frac
  int16_t da = (int16_t)a1 - (int16_t)a0;
  uint16_t attenSmooth = (uint16_t)((int16_t)a0 + ((da * (int16_t)vFrac) >> 8));  // 0..64-ish

  // Only apply this smoothing in poly mode, keep mono behavior the same.
  uint16_t attenFinal = (playbackMode == SYNTH_POLY) ? attenSmooth : attenuation[0];

  // Apply poly/mono attenuation where 64 = unity.
  // Note: mix is bounded by ±(POLYPHONY_LIMIT * ~256) ≈ ±2048 after envelope,
  // attenFinal ≤ 64, velWheel ≤ 127. Worst-case product ≈ 16.6M, well within int32_t.
  int32_t scaled = mix;
  scaled = (scaled * (int32_t)attenFinal) >> 6;     // divide by 64

  // Apply master volume where 127 ~= unity (use >>7 as approx /128)
  scaled = (scaled * (int32_t)velWheel.curValue) >> 7;

  // ============================================================
  // OUTPUT STAGE (JACK + PIEZO)
  //
  // We intentionally drive the two outputs differently:
  //
  // 1) Audio Jack (slice 4): classic centered PWM "DAC"
  //    - Fixed midpoint at PWM_MID (127 for 8-bit, 256 for 9-bit, 512 for 10-bit)
  //    - Symmetric headroom, lowest distortion into an audio path
  //
  // 2) Piezo (slice 3): "moving midpoint" drive
  //    - Midpoint follows the *actual amplitude* derived from envSum
  //    - Prevents the piezo from sitting at half supply when quiet
  //    - Midpoint glides down as the last voice fades (no sudden hiss stop)
  //
  // This keeps jack quality higher while making the piezo less noisy.
  // ============================================================

  // ------------------------------------------------------------
  // 1) Build a normalized signed sample from the mixed signal.
  //
  // "scaled" already includes:
  //   - mix of all voices (signed)
  //   - smooth poly attenuation (attenFinal)
  //   - master volume (velWheel)
  //
  // We still need to convert it to a small signed number suitable for PWM.
  //
  // IMPORTANT: This OUTPUT_SHIFT is the main gain staging control.
  // If output is too quiet, decrease it. If it clips/distorts, increase it.
  // Higher PWM resolutions can typically use slightly smaller shifts.
  // ------------------------------------------------------------
  // JACK idle behavior: stay centered.
  // PIEZO idle behavior: off (0).
  if ((voices == 0 || velWheel.curValue == 0) && !metronomeAudible) {
    writeAudioOutputLevels(0, static_cast<uint16_t>(PWM_MID));
    if (_isrStart) {
      recordISRProfileSample(_isrStart, voices, profileFlags);
    }
    return;
  }

  // Convert scaled mix -> signed sample in [-SHAPE_CLAMP..SHAPE_CLAMP]
  int32_t sample = 0;
  if (voices != 0 && velWheel.curValue != 0) {
    sample = scaled >> OUTPUT_SHIFT;
    if (sample >  SHAPE_CLAMP) sample =  SHAPE_CLAMP;
    if (sample < -SHAPE_CLAMP) sample = -SHAPE_CLAMP;
    if (synthDrive != SYNTH_DRIVE_OFF) {
      sample = applySynthDrive(sample);
    }
  }
  sample += metronomeSample;
  if (sample >  SHAPE_CLAMP) sample =  SHAPE_CLAMP;
  if (sample < -SHAPE_CLAMP) sample = -SHAPE_CLAMP;

  // ----- JACK: fixed midpoint -----
  int32_t jack = PWM_MID + sample;
  if (jack < 0) jack = 0;
  if (jack > (int32_t)PWM_WRAP) jack = PWM_WRAP;
  uint16_t jackLevel = (uint16_t)jack;

  // ----- PIEZO: midpoint follows "actual amplitude" from envSum -----
  //
  // IMPORTANT: envSum is sum of envelopes (0..~524k). We want ONE full voice
  // (envSum ~ 65535) to produce full piezo amplitude. So we shift by 9 (8-bit),
  // 8 (9-bit), or 7 (10-bit). With multiple voices envSum grows, so we clamp.
  //
  // This makes piezo loud enough and ensures it fades smoothly as envSum falls.
  //
  static uint16_t piezoA = 0; // smoothed midpoint/amplitude in PWM units [0..PWM_MID]

  // Map envSum -> A_target in [0..PWM_MID]
  uint32_t A_target = (envSum + (1u << (ENV_TO_A_SHIFT - 1))) >> ENV_TO_A_SHIFT;
  if (A_target > (uint32_t)PWM_MID) A_target = PWM_MID;

  // Apply master volume (0..127, where 127 is full). Keep it consistent with jack scaling.
  A_target = (A_target * (uint32_t)velWheel.curValue) >> 7;
  if (metronomeAudible && A_target < static_cast<uint32_t>(PWM_MID)) {
    // The beep sample is already volume-scaled. Give it full piezo headroom so
    // the moving-midpoint drive does not attenuate it a second time.
    A_target = PWM_MID;
  }

  // Smooth A so the piezo hiss doesn't abruptly stop (and to avoid end-click).
  // Smaller shift = faster response; larger = smoother.
  piezoA += (int16_t)((int32_t)A_target - (int32_t)piezoA) >> 3;

  // If very small, turn fully off (by now it’s near 0 so this won’t click).
  if (piezoA <= PIEZO_OFF_THRESHOLD) piezoA = 0;

  int32_t piezoLevel = 0;
  if (!(audioD & AUDIO_PIEZO)) {
    piezoA = 0;
  } else if (piezoA > 0) {
    // Scale sample [-SHAPE_CLAMP..SHAPE_CLAMP] -> outPiezo [-piezoA..+piezoA].
    // Use a fixed-point reciprocal approximation to avoid a division helper
    // call in the audio ISR.
    profileFlags |= ISR_PROFILE_FLAG_PIEZO_SCALE;
    int32_t outPiezo = scalePiezoSample(sample, piezoA);

    // Midpoint follows amplitude: range [0..2*piezoA]
    piezoLevel = (int32_t)piezoA + outPiezo;
    int32_t piezoMax = (int32_t)piezoA * 2;

    if (piezoLevel < 0) piezoLevel = 0;
    if (piezoLevel > piezoMax) piezoLevel = piezoMax;
    if (piezoLevel > (int32_t)PWM_WRAP) piezoLevel = PWM_WRAP;
  }
  uint16_t piezoOut = (uint16_t)piezoLevel;

  // ----- Write outputs -----
  writeAudioOutputLevels(piezoOut, jackLevel);
  if (_isrStart) {
    recordISRProfileSample(_isrStart, voices, profileFlags);
  }
}
// RUN ON CORE 1
byte isoTwoTwentySix(float f) {
  /*
      a very crude implementation of ISO 226
      equal loudness curves
        Hz dB  Amp ~ sqrt(10^(dB/10))
       200  0  8
       800 -3  6
      1500  0  8
      3250 -6  4
      5000  0  8
    */
  if ((f < 8.0) || (f > 12500.0)) {  // really crude low- and high-pass
    return 0;
  } else {
    if (EQUAL_LOUDNESS_ADJUST) {
      if ((f <= 200.0) || (f >= 5000.0)) {
        return 8;
      } else {
        if (f < 1500.0) {
          return 6 + 2 * (float)(abs(f - 800) / 700);
        } else {
          return 4 + 4 * (float)(abs(f - 3250) / 1750);
        }
      }
    } else {
      return 8;
    }
  }
}
inline void recomputePitchBendFactor() {
  pitchBendFactor = exp2(pbWheel.curValue * DEFAULT_PITCH_BEND_RANGE_SEMITONES / 98304.0f);
}

void RAM_FUNC(setSynthFreq)(float frequency, byte channel, bool resetPhase = false) {
  if (channel == 0) {
    return;
  }
  byte c = channel - 1;
  float tunedFrequency = frequency;
  if ((useDynamicJustIntonation || useJustIntonationBPM) && c < POLYPHONY_LIMIT) {
    int16_t owner = synthChannelOwners[c].load(std::memory_order_relaxed);
    if (owner >= 0 && owner < BTN_COUNT) {
      tunedFrequency *= h[owner].jiFrequencyMultiplier;
    }
  }
  float f = tunedFrequency * pitchBendFactor;
  uint32_t newIncrement = oscillatorIncrementFromFrequency(f);
  if (newIncrement == 0) {
    synth[c].increment = 0;
    synth[c].targetIncrement = 0;
    synth[c].counter = 0;
    synth[c].eq = 0;
    return;
  }
  if (resetPhase || synth[c].increment == 0 || synth[c].targetIncrement == 0) {
    synth[c].counter = 0;
    synth[c].increment = newIncrement;
  }
  synth[c].targetIncrement = newIncrement;
  synth[c].eq = isoTwoTwentySix(f);
  if (currWave == WAVEFORM_HYBRID) {
    if (f < TRANSITION_SQUARE) {
      synth[c].b = 128;
    } else if (f < TRANSITION_SAW_LOW) {
      synth[c].b = (byte)(128 + 127 * (f - TRANSITION_SQUARE) / (TRANSITION_SAW_LOW - TRANSITION_SQUARE));
    } else if (f < TRANSITION_SAW_HIGH) {
      synth[c].b = 255;
    } else if (f < TRANSITION_TRIANGLE) {
      synth[c].b = (byte)(127 + 128 * (TRANSITION_TRIANGLE - f) / (TRANSITION_TRIANGLE - TRANSITION_SAW_HIGH));
    } else {
      synth[c].b = 127;
    }
    if (f < TRANSITION_SAW_LOW) {
      synth[c].a = 255 - synth[c].b;
      synth[c].c = 255;
    } else {
      synth[c].a = 0;
      synth[c].c = synth[c].b;
    }
    if (synth[c].a > 126) {
      synth[c].ab = 65535;
    } else {
      synth[c].ab = 65535 / (synth[c].b - synth[c].a - 1);
    }
    synth[c].cd = 65535 / (256 - synth[c].c);
  }
}

void RAM_FUNC(beginEnvelopeAttack)(uint8_t channel) {
  channelInUse[channel].store(true, std::memory_order_relaxed);
  releaseRetries[channel] = 0;
  releaseRetryCountdown[channel] = 0;
  // Reusing a voice discards any older "voice finished" event that core 1 may
  // have published for the previous note on this channel.
  clearPendingVoiceFreed(channel);
  publishEnvelopeCommand(channel, EnvelopeCommand::StartAttack);
}

void RAM_FUNC(beginEnvelopeRelease)(uint8_t channel) {
  if (channel >= POLYPHONY_LIMIT) {
    return;
  }
  releaseRetries[channel] = releaseRetryLimit;
  releaseRetryCountdown[channel] = 0;
  publishEnvelopeCommand(channel, EnvelopeCommand::StartRelease);
}

// USE THIS IN MONO OR ARPEG MODE ONLY

byte RAM_FUNC(findNextHeldNote)() {
  byte n = UNUSED_NOTE;
  for (byte i = 1; i <= BTN_COUNT; i++) {
    byte j = positiveMod(arpeggiatingNow + i, BTN_COUNT);
    if ((h[j].MIDIch) && (!h[j].isCmd)) {
      n = j;
      break;
    }
  }
  return n;
}
void RAM_FUNC(replaceMonoSynthWith)(byte x) {
  if (arpeggiatingNow == x) return;
  if (arpeggiatingNow != UNUSED_NOTE) {
    h[arpeggiatingNow].synthCh = 0;
  }
  arpeggiatingNow = x;
  if (arpeggiatingNow != UNUSED_NOTE) {
    h[arpeggiatingNow].synthCh = 1;
    synthChannelOwners[0].store(static_cast<int16_t>(arpeggiatingNow), std::memory_order_relaxed);
    voiceGenerations[0].store(nextVoiceGeneration.fetch_add(1, std::memory_order_relaxed), std::memory_order_relaxed);
    beginEnvelopeAttack(0);
    setSynthFreq(h[arpeggiatingNow].frequency, 1, true);
  } else {
    synthChannelOwners[0].store(NO_SYNTH_OWNER, std::memory_order_relaxed);
    beginEnvelopeRelease(0);
  }
}

void RAM_FUNC(resetSynthFreqs)() {
  while (!synthChQueue.empty()) {
    synthChQueue.pop();
  }
  nextVoiceGeneration.store(1, std::memory_order_relaxed);
  for (byte i = 0; i < POLYPHONY_LIMIT; i++) {
    synth[i].increment = 0;
    synth[i].targetIncrement = 0;
    synth[i].counter = 0;
    publishEnvelopeCommand(i, EnvelopeCommand::Reset);
    channelInUse[i].store(false, std::memory_order_relaxed);
    voiceGenerations[i].store(0, std::memory_order_relaxed);
    synthChannelOwners[i].store(NO_SYNTH_OWNER, std::memory_order_relaxed);
    clearPendingVoiceFreed(i);
    releaseRetries[i] = 0;
    releaseRetryCountdown[i] = 0;
  }
  for (byte i = 0; i < BTN_COUNT; i++) {
    h[i].synthCh = 0;
  }
  if (playbackMode == SYNTH_POLY) {
    for (byte i = 0; i < POLYPHONY_LIMIT; i++) {
      synthChQueue.push(i + 1);
    }
  }
}
void sendProgramChange() {
  if (programChange == 0) {
    return;  // 0 indicates "no program" selected yet.
  }
  byte targetChannel = primaryMIDIChannel();
  withMIDI([&](auto& M) { M.sendProgramChange(programChange - 1, targetChannel); });
}

void RAM_FUNC(updateSynthWithNewFreqs)() {
  recomputePitchBendFactor();
  byte targetChannel = primaryMIDIChannel();
  withMIDI([&](auto& M) { M.sendPitchBend(pbWheel.curValue, targetChannel); });
  for (byte i = 0; i < BTN_COUNT; i++) {
    if (!(h[i].isCmd)) {
      if (h[i].synthCh) {
        setSynthFreq(h[i].frequency, h[i].synthCh);  // pass all notes thru synth again if the pitch bend changes
      }
    }
  }
}

void RAM_FUNC(processEnvelopeReleases)() {
  for (uint8_t i = 0; i < POLYPHONY_LIMIT; ++i) {
    if (consumeVoiceFreed(i)) {
      channelInUse[i].store(false, std::memory_order_relaxed);
      voiceGenerations[i].store(0, std::memory_order_relaxed);
      int16_t owner = synthChannelOwners[i].load(std::memory_order_relaxed);
      synthChannelOwners[i].store(NO_SYNTH_OWNER, std::memory_order_relaxed);
      if (owner >= 0 && owner < BTN_COUNT) {
        if (h[owner].synthCh == static_cast<byte>(i + 1)) {
          h[owner].synthCh = 0;
        }
      }
      if (playbackMode == SYNTH_POLY) {
        synthChQueue.push(i + 1);
      }
      releaseRetries[i] = 0;
      releaseRetryCountdown[i] = 0;
    }
  }
}

void RAM_FUNC(retryPendingReleases)() {
  for (uint8_t i = 0; i < POLYPHONY_LIMIT; ++i) {
    uint8_t retries = releaseRetries[i];
    if (retries == 0) {
      continue;
    }
    if (!channelInUse[i].load(std::memory_order_relaxed)) {
      releaseRetries[i] = 0;
      releaseRetryCountdown[i] = 0;
      continue;
    }
    if (releaseRetryCountdown[i] > 0) {
      --releaseRetryCountdown[i];
      continue;
    }
    publishEnvelopeCommand(i, EnvelopeCommand::StartRelease);
    releaseRetryCountdown[i] = releaseRetryDelayLoops;
    releaseRetries[i] = static_cast<uint8_t>(retries - 1);
  }
}

bool RAM_FUNC(stealOldestSynthVoice)(byte& channelOut, int16_t& previousOwner) {
  previousOwner = NO_SYNTH_OWNER;
  uint32_t oldestGeneration = std::numeric_limits<uint32_t>::max();
  int8_t oldestIndex = -1;
  for (uint8_t i = 0; i < POLYPHONY_LIMIT; ++i) {
    if (!channelInUse[i].load(std::memory_order_relaxed)) {
      continue;
    }
    if (synthChannelOwners[i].load(std::memory_order_relaxed) == NO_SYNTH_OWNER) {
      continue;
    }
    uint32_t generation = voiceGenerations[i].load(std::memory_order_relaxed);
    if (generation == 0) {
      continue;
    }
    if (generation < oldestGeneration) {
      oldestGeneration = generation;
      oldestIndex = static_cast<int8_t>(i);
    }
  }
  if (oldestIndex < 0) {
    return false;
  }
  previousOwner = synthChannelOwners[oldestIndex].load(std::memory_order_relaxed);
  channelOut = static_cast<byte>(oldestIndex + 1);
  return true;
}

void RAM_FUNC(trySynthNoteOn)(byte x) {
  if (playbackMode == SYNTH_OFF) {
    return;
  }
  if (playbackMode == SYNTH_POLY) {
    processEnvelopeReleases();
    if (synthChQueue.empty()) {
      byte stolenChannel = 0;
      int16_t previousOwner = NO_SYNTH_OWNER;
      if (!stealOldestSynthVoice(stolenChannel, previousOwner)) {
        sendToLog("synth channels all firing, so did not add one");
        return;
      }
      if (previousOwner >= 0 && previousOwner < BTN_COUNT) {
        if (h[previousOwner].synthCh == stolenChannel) {
          h[previousOwner].synthCh = 0;
        }
      }
      h[x].synthCh = stolenChannel;
      synthChannelOwners[stolenChannel - 1].store(static_cast<int16_t>(x), std::memory_order_relaxed);
      voiceGenerations[stolenChannel - 1].store(nextVoiceGeneration.fetch_add(1, std::memory_order_relaxed), std::memory_order_relaxed);
      beginEnvelopeAttack(stolenChannel - 1);
      setSynthFreq(h[x].frequency, stolenChannel, true);
      sendToLog("stole synth channel " + std::to_string(stolenChannel));
      return;
    }
    byte channel = synthChQueue.front();
    synthChQueue.pop();
    h[x].synthCh = channel;
    synthChannelOwners[channel - 1].store(static_cast<int16_t>(x), std::memory_order_relaxed);
    voiceGenerations[channel - 1].store(nextVoiceGeneration.fetch_add(1, std::memory_order_relaxed), std::memory_order_relaxed);
    beginEnvelopeAttack(channel - 1);
    setSynthFreq(h[x].frequency, channel, true);
    sendToLog("popped " + std::to_string(channel) + " off the synth queue");
  } else {
    if (h[x].MIDIch) {
      replaceMonoSynthWith(x);
    }
  }
}

void RAM_FUNC(trySynthNoteOff)(byte x) {
  if (playbackMode && (playbackMode != SYNTH_POLY)) {
    if (arpeggiatingNow == x) {
      replaceMonoSynthWith(findNextHeldNote());
    }
    return;
  }

  if (playbackMode != SYNTH_POLY) {
    return;
  }

  if (h[x].synthCh) {
    uint8_t channel = h[x].synthCh;
    h[x].synthCh = 0;
    beginEnvelopeRelease(channel - 1);
    return;
  }

  // Fallback: the direct channel assignment was already cleared (e.g., by a voice steal),
  // but the synth voice is still owned by this hex. Look it up by owner.
  for (uint8_t i = 0; i < POLYPHONY_LIMIT; ++i) {
    if (!channelInUse[i].load(std::memory_order_relaxed)) {
      continue;
    }
    if (synthChannelOwners[i].load(std::memory_order_relaxed) == static_cast<int16_t>(x)) {
      synthChannelOwners[i].store(NO_SYNTH_OWNER, std::memory_order_relaxed);
      beginEnvelopeRelease(i);
      break;
    }
  }
}

void panicStopOutput() {
  sendToLog("Panic: stopping all MIDI and synth output.");

  for (byte channel = 1; channel <= 16; ++channel) {
    withMIDI([&](auto& M) {
      M.sendControlChange(120, 0, channel);
      M.sendControlChange(123, 0, channel);
    });
  }

  for (byte i = 0; i < BTN_COUNT; ++i) {
    h[i].MIDIch = 0;
    h[i].synthCh = 0;
    h[i].externalNoteDepth = 0;
    h[i].timePressed = 0;
    h[i].animate = 0;
  }

  pressedKeyIDs.clear();
  arpeggiatingNow = UNUSED_NOTE;
  resetSynthFreqs();
  refreshMidiRouting();
  strip.clear();
  strip.show();
}

void setupSynth(byte pin, byte slice) {
  gpio_set_function(pin, GPIO_FUNC_PWM);          // set that pin as PWM
  pwm_set_phase_correct(slice, true);             // phase correct sounds better
  pwm_set_wrap(slice, PWM_WRAP);                  // essentionally sets the "bit-rate"
  pwm_set_clkdiv(slice, 1.0f);                    // run at full clock speed
  pwm_set_chan_level(slice, PIEZO_CHNL, 0);       // initialize at zero to prevent whining sound
  pwm_set_enabled(slice, true);                   // ENGAGE!
  hw_set_bits(&timer_hw->inte, 1u << ALARM_NUM);  // initialize the timer
  irq_set_exclusive_handler(ALARM_IRQ, poll);     // function to run every interrupt
  irq_set_priority(ALARM_IRQ, 0x00);              // optional: raise priority
  resetSynthFreqs();
  timer_hw->alarm[ALARM_NUM] = readClock() + POLL_INTERVAL_IN_MICROSECONDS;
  irq_set_enabled(ALARM_IRQ, true);               // ENGAGE!
  sendToLog("synth is ready.");
}

void RAM_FUNC(arpeggiate)() {
  if (delegatedControl) {
    return;
  }
  if (playbackMode == SYNTH_ARPEGGIO) {
    if (runTime - arpeggiateTime > arpeggiateLength) {
      arpeggiateTime = runTime;
      replaceMonoSynthWith(findNextHeldNote());
    }
  }
}

// @animate
/*
    This section of the code handles
    LED animation responsive to key
    presses
  */
/*
    The coordinate system used to locate hex buttons
    a certain distance and direction away relies on
    a preset array of coordinate offsets corresponding
    to each of the six linear directions on the hex grid.
    These cardinal directions are enumerated to make
    the code more legible for humans.
  */
constexpr byte HEX_DIRECTION_EAST = 0;
constexpr byte HEX_DIRECTION_NE = 1;
constexpr byte HEX_DIRECTION_NW = 2;
constexpr byte HEX_DIRECTION_WEST = 3;
constexpr byte HEX_DIRECTION_SW = 4;
constexpr byte HEX_DIRECTION_SE = 5;
constexpr byte HEX_DIRECTION_COUNT = 6;
constexpr byte ORBIT_POSITION_COUNT = 12;
constexpr byte MAX_BEAM_LENGTH = 13;
constexpr byte MAX_ANIMATION_RADIUS = 5;
// animation variables  E NE NW  W SW SE
constexpr std::array<int8_t, HEX_DIRECTION_COUNT> hexRowOffsets = { 0, -1, -1, 0, 1, 1 };
constexpr std::array<int8_t, HEX_DIRECTION_COUNT> hexColOffsets = { 2, 1, -1, -2, -1, 1 };

// Precomputed orbit offsets for animateOrbit().
// 12 positions around a hex at radius 2: 6 cardinal + 6 intermediate.
// Generated from: rowOffsets[d*2] = R*vertical[d], colOffsets[d*2] = R*horizontal[d],
//   rowOffsets[d*2+1] = R*(vertical[d]+vertical[(d+1)%6])/2, etc. with R=2.
static const int8_t orbitRowOffsets[ORBIT_POSITION_COUNT] = {  0, -1, -2, -2, -2, -1,  0,  1,  2,  2,  2,  1 };
static const int8_t orbitColOffsets[ORBIT_POSITION_COUNT] = {  4,  3,  2,  0, -2, -3, -4, -3, -2,  0,  2,  3 };

uint64_t animFrame(byte x) {
  if (h[x].timePressed) {  // 2^20 microseconds is close enough to 1 second
    return 1 + (((runTime - h[x].timePressed) * animationFPS) >> 20);
  } else {
    return 0;
  }
}

bool isValidHexCoordinate(int8_t row, int8_t col) {
  return !(row < 0
           || row >= ROWCOUNT
           || col < 0
           || col >= (2 * COLCOUNT)
           || ((col + row) & 1));
}

bool hexAllowsScaleAnimations(byte hexIndex) {
  return !h[hexIndex].isCmd && (h[hexIndex].inScale || !scaleLock);
}

void flagToAnimate(int8_t row, int8_t col) {
  if (!isValidHexCoordinate(row, col)) {
    return;
  }
  h[(COLCOUNT * row) + (col / 2)].animate = true;
}

void animateRing(byte centerIndex, byte radius, byte stepsPerSide) {
  int8_t turtleRow = h[centerIndex].coordRow + (radius * hexRowOffsets[HEX_DIRECTION_SW]);
  int8_t turtleCol = h[centerIndex].coordCol + (radius * hexColOffsets[HEX_DIRECTION_SW]);
  for (byte direction = HEX_DIRECTION_EAST; direction < HEX_DIRECTION_COUNT; ++direction) {
    for (byte step = 0; step < stepsPerSide; ++step) {
      flagToAnimate(turtleRow, turtleCol);
      turtleRow += (hexRowOffsets[direction] * (radius / stepsPerSide));
      turtleCol += (hexColOffsets[direction] * (radius / stepsPerSide));
    }
  }
}

void animateMirror() {
  for (byte i = 0; i < LED_COUNT; ++i) {                     // check every hex
    if (!h[i].isCmd && h[i].MIDIch) {                        // that is a held note
      for (byte j = 0; j < LED_COUNT; ++j) {                 // compare to every hex
        if (!h[j].isCmd && !h[j].MIDIch) {                   // that is a note not being played
          int16_t temp = h[i].stepsFromRoot - h[j].stepsFromRoot;  // look at difference between notes
          if (animationType == ANIMATE_OCTAVE) {             // set octave diff to zero if need be
            temp = positiveMod(temp, tuningState.degrees);
          }
          if (temp == 0) {  // highlight if diff is zero
            h[j].animate = true;
          }
        }
      }
    }
  }
}
void animateOrbit() {
  const byte SLOW_FACTOR = 1;   // Slowdown factor for animation

  for (byte i = 0; i < LED_COUNT; ++i) {   // Check every hex
    if (!hexAllowsScaleAnimations(i) || !h[i].MIDIch) {
      continue;
    }

    byte frame = animFrame(i) / SLOW_FACTOR;               // Slow down the animation
    byte currentStep = frame % ORBIT_POSITION_COUNT;       // Determine position in the orbit

    // orbitRowOffsets/orbitColOffsets already encode a radius-2 orbit.
    int8_t light1Row = h[i].coordRow + orbitRowOffsets[currentStep];
    int8_t light1Col = h[i].coordCol + orbitColOffsets[currentStep];

    byte oppositeStep = (currentStep + (ORBIT_POSITION_COUNT / 2)) % ORBIT_POSITION_COUNT;
    int8_t light2Row = h[i].coordRow + orbitRowOffsets[oppositeStep];
    int8_t light2Col = h[i].coordCol + orbitColOffsets[oppositeStep];

    flagToAnimate(light1Row, light1Col);
    flagToAnimate(light2Row, light2Col);
  }
}

void animateStaticBeams() {
  static byte lastDirection[LED_COUNT] = { 255 };  // Track the last direction for each button (255 = uninitialized)

  for (byte i = 0; i < LED_COUNT; ++i) {  // Check every hex
    if (!hexAllowsScaleAnimations(i)) {
      continue;
    }

    if (h[i].btnState == BTN_STATE_NEWPRESS) {  // Button was just pressed
      uint64_t clockValue = readClock();        // Get system clock

      // Choose a new random direction, excluding the last one
      byte newDirection;
      do {
        newDirection = clockValue % 3;             // Randomly pick 0, 1, or 2
        clockValue /= 3;                           // Update clockValue for a new seed
      } while (newDirection == lastDirection[i]);  // Exclude last direction

      lastDirection[i] = newDirection;  // Store new direction
    }

    if (h[i].btnState == BTN_STATE_HELD || h[i].btnState == BTN_STATE_NEWPRESS) {  // Active button
      byte baseDirection = lastDirection[i] * 2;                                   // Convert to hex direction (0, 2, or 4)
      byte oppositeDirection = (baseDirection + 3) % HEX_DIRECTION_COUNT;          // Opposite direction

      // Light up the entire beam in both directions
      for (byte length = 1; length <= MAX_BEAM_LENGTH; ++length) {
        // Beam in primary direction
        int8_t beam1Row = h[i].coordRow + (length * hexRowOffsets[baseDirection]);
        int8_t beam1Col = h[i].coordCol + (length * hexColOffsets[baseDirection]);

        // Beam in opposite direction
        int8_t beam2Row = h[i].coordRow + (length * hexRowOffsets[oppositeDirection]);
        int8_t beam2Col = h[i].coordCol + (length * hexColOffsets[oppositeDirection]);

        // Flag both beams for animation
        flagToAnimate(beam1Row, beam1Col);
        flagToAnimate(beam2Row, beam2Col);
      }
    }
  }
}

void animateRadial() {
  for (byte i = 0; i < LED_COUNT; ++i) {                  // check every hex
    if (!hexAllowsScaleAnimations(i)) {
      continue;
    }

    uint64_t radius = animFrame(i);
    if ((radius > 0) && (radius < ROWCOUNT)) {                           // played in the last 16 frames
      byte steps = ((animationType == ANIMATE_SPLASH) ? radius : 1);     // star = 1 step to next corner; ring = 1 step per hex
      animateRing(i, static_cast<byte>(radius), steps);
    }
  }
}

void animateRadialReverse() {  //inverted splash/star
  for (byte i = 0; i < LED_COUNT; ++i) {                                          // Check every hex
    if (!hexAllowsScaleAnimations(i)) {
      continue;
    }

    uint64_t frame = animFrame(i);                                                // Current animation frame
    if ((frame > 0) && (frame < MAX_ANIMATION_RADIUS)) {                          // Played in the last X frames
      byte reverseRadius = static_cast<byte>(MAX_ANIMATION_RADIUS - frame);       // Calculate reverse radius
      byte steps = ((animationType == ANIMATE_SPLASH_REVERSE) ? reverseRadius : 1);
      animateRing(i, reverseRadius, steps);
    }
  }
}

constexpr uint64_t MIDI_IN_LED_COALESCE_MICROS = 1000;
constexpr uint64_t MIDI_IN_LED_MAX_DEFER_MICROS = 8000;

bool midiInLedDirty = false;
uint64_t midiInLedFirstDirtyTime = 0;
uint64_t midiInLedLastDirtyTime = 0;

void markMidiInLedDirty() {
  if (animationType != ANIMATE_MIDI_IN) {
    return;
  }
  uint64_t now = readClock();
  if (!midiInLedDirty) {
    midiInLedDirty = true;
    midiInLedFirstDirtyTime = now;
  }
  midiInLedLastDirtyTime = now;
}

bool shouldDeferMidiInLedRefresh() {
  if (!midiInLedDirty || animationType != ANIMATE_MIDI_IN) {
    return false;
  }

  uint64_t now = readClock();
  bool stillCoalescing = (now - midiInLedLastDirtyTime) < MIDI_IN_LED_COALESCE_MICROS;
  bool maxDeferReached = (now - midiInLedFirstDirtyTime) >= MIDI_IN_LED_MAX_DEFER_MICROS;
  if (stillCoalescing && !maxDeferReached) {
    return true;
  }

  midiInLedDirty = false;
  return false;
}

void RAM_FUNC(applyExternalMidiToHex)(byte midiNote, bool noteOn) {
  if (midiNote >= midiNoteToHexIndices.size()) {
    return;
  }
  auto& targets = midiNoteToHexIndices[midiNote];
  bool changed = false;
  for (uint8_t index : targets) {
    buttonDef& hex = h[index];
    if (noteOn) {
      if (hex.externalNoteDepth < 255) {
        hex.externalNoteDepth++;
        changed = true;
      }
    } else if (hex.externalNoteDepth > 0) {
      hex.externalNoteDepth--;
      changed = true;
    }
  }
  if (changed) {
    markMidiInLedDirty();
  }
}

bool reportDeviceIdentity(const uint8_t* data, const unsigned int len) {
  if (len == 6 && data[1] == 0x7E && data[3] == 0x06 && data[4] == 0x01) {
    // Respond to a device identity request.
    // TODO: 7D = educational/dev; replace when a manufacturer ID is assigned.
    static byte deviceIdentity[] = {
      0x7E, 0x00, 0x06, 0x02,             // Device ID response
      0x7D,                               // Educational/dev manufacturer ID
      0x01, 0x00,                         // Family, LSB-first
      0x01, 0x00,                         // Model, LSB-first
      Hardware_Version, 0x00, 0x00, 0x00  // Version, LSB-first
    };
    withMIDI([&](auto& M) { M.sendSysEx(sizeof(deviceIdentity), deviceIdentity); });
    return true;
  }
  return false;
}

void onToggleDelegated() {
  if (delegatedControl) {
    memset(delegatedColors, 0, sizeof(delegatedColors));
    // Reset parser state when entering delegated mode.
    setupMIDI();
  }
  sendToLog("delegated = " + std::to_string(delegatedControl));
}

void toggleDelegated() {
  delegatedControl = !delegatedControl;
  onToggleDelegated();
}

void delegatedButtonEvent(byte x, bool press) {
  byte channel = x / 100;  // 0-based hundreds digit
  byte note = x % 100;
  if (press) {
    withMIDI([&](auto& M) { M.sendNoteOn(note, 127, channel + 1); });
  } else {
    withMIDI([&](auto& M) { M.sendNoteOff(note, 0, channel + 1); });
  }
}

void processLedSysEx(const uint8_t* data, const unsigned int len) {
  // Repeated records: LED number (14 bits), hue (7 bits), saturation (7 bits), value (7 bits).
  for (unsigned int idx = 0; idx + 5 <= len; idx += 5) {
    uint16_t led = (data[idx] << 7) + data[idx + 1];
    if (led >= LED_COUNT) {
      sendToLog("LED SysEx: led " + std::to_string(led) + " is out of range; ignoring");
      continue;
    }
    byte hueData = data[idx + 2] & 0x7F;
    byte satData = data[idx + 3] & 0x7F;
    byte valData = data[idx + 4] & 0x7F;
    colorDef c = {
      static_cast<float>(hueData) * 360.0f / 127.0f,
      static_cast<byte>(2 * satData + (satData > 63 ? 1 : 0)),
      static_cast<byte>(2 * valData + (valData > 63 ? 1 : 0))
    };
    delegatedColors[led] = getLEDcode(c);
  }
}

// @sysexTransfer
/*
    Chunked upload of tuning tables into the user library, plus
    list/delete of library entries, over SysEx (F0 7D <cmd> ... F7).
    The host does all Scala/.scl parsing (tools/hexboard_tuning.py);
    the device only receives serialized TuningRec images, validates
    them, and commits to /lib/t under flashSafeWrite. Every message
    stays within the MIDI library's 128-byte SysEx buffer, so data
    chunks carry at most 84 raw bytes (12 groups of 7, packed
    8-into-7). Stop-and-wait: the host sends chunk N+1 only after the
    ACK for chunk N. Flash-committing commands are refused while
    delegated mode is active (its MIDI runs on core 1; LittleFS
    writes must stay on core 0).
  */
constexpr byte XFER_OK = 0;
constexpr byte XFER_ERR_MODE = 1;      // refused in delegated mode
constexpr byte XFER_ERR_STATE = 2;     // no transfer in progress / already active
constexpr byte XFER_ERR_TYPE = 3;      // unknown entry type
constexpr byte XFER_ERR_NAME = 4;      // bad name
constexpr byte XFER_ERR_SIZE = 5;      // wrong payload size
constexpr byte XFER_ERR_SEQ = 6;       // unexpected sequence number
constexpr byte XFER_ERR_CRC = 7;       // CRC mismatch
constexpr byte XFER_ERR_VALIDATE = 8;  // payload failed validation (e.g. >87 notes)
constexpr byte XFER_ERR_FULL = 9;      // library is full
constexpr byte XFER_ERR_FS = 10;       // filesystem write failed

bool xferActive = false;
uint8_t xferEntryType = 0;
char xferName[NAME_FIELD_LEN];
uint32_t xferExpectedSize = 0;
uint32_t xferExpectedCrc = 0;
uint32_t xferReceived = 0;
uint16_t xferNextSeq = 0;
uint64_t xferLastActivity = 0;
constexpr uint64_t XFER_TIMEOUT_MICROS = 2000000ULL;

void sendXferAck(byte forCommand, uint16_t seq, byte status) {
  byte reply[6] = { 0x7D, SYSEX_XFER_ACK, forCommand,
                    (byte)((seq >> 7) & 0x7F), (byte)(seq & 0x7F), status };
  withMIDI([&](auto& M) { M.sendSysEx(sizeof(reply), reply); });
}

// Decode standard 8-into-7 packing: each group is one MSB septet
// followed by up to 7 low-7-bit bytes. Returns the raw byte count.
unsigned decodeSysEx7(const uint8_t* in, unsigned inLen, uint8_t* out, unsigned outMax) {
  unsigned outLen = 0;
  unsigned idx = 0;
  while (idx < inLen && outLen < outMax) {
    uint8_t msbs = in[idx++];
    for (byte bit = 0; bit < 7 && idx < inLen && outLen < outMax; bit++) {
      out[outLen++] = in[idx++] | ((msbs >> bit) & 1 ? 0x80 : 0);
    }
  }
  return outLen;
}
uint32_t decodeSysEx32(const uint8_t* in) {  // 5 septets, MSB first
  uint32_t v = 0;
  for (byte i = 0; i < 5; i++) {
    v = (v << 7) | (in[i] & 0x7F);
  }
  return v;
}

// Sanity checks shared by SysEx uploads and defensive file loads.
bool validateTuningRec(const TuningRec& t) {
  if (t.noteCount < 1 || t.noteCount > MAX_SCALE_DIVISIONS) return false;
  float prev = 0.0f;
  for (int i = 0; i < t.noteCount; i++) {
    if (!(t.cents[i] > prev)) return false;  // strictly increasing, positive, no NaN
    prev = t.cents[i];
  }
  for (int i = 0; i < NAME_FIELD_LEN && t.name[i] != '\0'; i++) {
    if (t.name[i] < 32 || t.name[i] > 126) return false;
  }
  return true;
}

void abortSysExTransfer() {
  xferActive = false;
  xferReceived = 0;
  xferNextSeq = 0;
}
// Called from loop(): drop a transfer whose host went away.
void checkSysExTransferTimeout() {
  if (xferActive && (runTime - xferLastActivity) > XFER_TIMEOUT_MICROS) {
    sendToLog("SysEx transfer timed out; aborting.");
    abortSysExTransfer();
  }
}

void handleXferBegin(const uint8_t* d, unsigned len) {
  // payload: entryType, nameLen, name..., size(5), crc(5)
  if (len < 2) {
    sendXferAck(SYSEX_XFER_BEGIN, 0, XFER_ERR_SIZE);
    return;
  }
  uint8_t entryType = d[0];
  uint8_t nameLen = d[1];
  if (entryType != 0) {  // only tuning tables for now (1-3 reserved)
    sendXferAck(SYSEX_XFER_BEGIN, 0, XFER_ERR_TYPE);
    return;
  }
  if (nameLen < 1 || nameLen > NAME_MAX || len < 2u + nameLen + 10u) {
    sendXferAck(SYSEX_XFER_BEGIN, 0, XFER_ERR_NAME);
    return;
  }
  memset(xferName, 0, NAME_FIELD_LEN);
  for (byte i = 0; i < nameLen; i++) {
    char c = (char)(d[2 + i] & 0x7F);
    if (c < 32) {
      sendXferAck(SYSEX_XFER_BEGIN, 0, XFER_ERR_NAME);
      return;
    }
    xferName[i] = c;
  }
  uint32_t size = decodeSysEx32(&d[2 + nameLen]);
  uint32_t crc = decodeSysEx32(&d[2 + nameLen + 5]);
  if (size != sizeof(TuningRec)) {
    sendXferAck(SYSEX_XFER_BEGIN, 0, XFER_ERR_SIZE);
    return;
  }
  xferActive = true;
  xferEntryType = entryType;
  xferExpectedSize = size;
  xferExpectedCrc = crc;
  xferReceived = 0;
  xferNextSeq = 0;
  xferLastActivity = runTime;
  sendXferAck(SYSEX_XFER_BEGIN, 0, XFER_OK);
}

void handleXferData(const uint8_t* d, unsigned len) {
  if (!xferActive) {
    sendXferAck(SYSEX_XFER_DATA, 0, XFER_ERR_STATE);
    return;
  }
  if (len < 3) {
    sendXferAck(SYSEX_XFER_DATA, xferNextSeq, XFER_ERR_SIZE);
    return;
  }
  uint16_t seq = ((d[0] & 0x7F) << 7) | (d[1] & 0x7F);
  xferLastActivity = runTime;
  if (seq == (uint16_t)(xferNextSeq - 1)) {  // duplicate of the last chunk
    sendXferAck(SYSEX_XFER_DATA, seq, XFER_OK);
    return;
  }
  if (seq != xferNextSeq) {
    sendXferAck(SYSEX_XFER_DATA, xferNextSeq, XFER_ERR_SEQ);
    return;
  }
  uint8_t* buffer = reinterpret_cast<uint8_t*>(&libScratch);
  unsigned space = (xferExpectedSize > xferReceived) ? (xferExpectedSize - xferReceived) : 0;
  unsigned got = decodeSysEx7(&d[2], len - 2, buffer + xferReceived, space);
  xferReceived += got;
  xferNextSeq++;
  sendXferAck(SYSEX_XFER_DATA, seq, XFER_OK);
}

void handleXferEnd() {
  if (!xferActive) {
    sendXferAck(SYSEX_XFER_END, 0, XFER_ERR_STATE);
    return;
  }
  abortSysExTransfer();  // session over either way
  if (xferReceived != xferExpectedSize) {
    sendXferAck(SYSEX_XFER_END, 0, XFER_ERR_SIZE);
    return;
  }
  uint32_t crc = crc32(reinterpret_cast<const uint8_t*>(&libScratch), xferExpectedSize);
  if (crc != xferExpectedCrc) {
    sendXferAck(SYSEX_XFER_END, 0, XFER_ERR_CRC);
    return;
  }
  if (!validateTuningRec(libScratch.tuning)) {
    sendXferAck(SYSEX_XFER_END, 0, XFER_ERR_VALIDATE);
    return;
  }
  libScratch.tuning.factoryIndex = -1;  // uploaded tables are never factory refs
  if (!commitLibraryEntry(LibType::Tuning, xferName)) {
    sendXferAck(SYSEX_XFER_END, 0, XFER_ERR_FULL);
    return;
  }
  refreshUserLibraryMenuItems();
  sendToLog("SysEx tuning upload committed: " + std::string(xferName));
  sendXferAck(SYSEX_XFER_END, 0, XFER_OK);  // ACK only after the commit succeeded
}

void handleLibList(const uint8_t* d, unsigned len) {
  uint8_t entryType = (len >= 1) ? d[0] : 0;
  if (entryType != 0) {
    sendXferAck(SYSEX_LIB_LIST, 0, XFER_ERR_TYPE);
    return;
  }
  for (uint8_t i = 0; i < libraryCount(LibType::Tuning); i++) {
    const char* name = libraryEntryName(LibType::Tuning, i);
    byte reply[4 + NAME_FIELD_LEN];
    byte nameLen = 0;
    while (name[nameLen] != '\0' && nameLen < NAME_FIELD_LEN - 1) nameLen++;
    reply[0] = 0x7D;
    reply[1] = SYSEX_LIB_LIST;
    reply[2] = i;
    reply[3] = nameLen;
    for (byte c = 0; c < nameLen; c++) {
      reply[4 + c] = name[c] & 0x7F;
    }
    withMIDI([&](auto& M) { M.sendSysEx(4 + nameLen, reply); });
  }
  byte terminator[3] = { 0x7D, SYSEX_LIB_LIST, 0x7F };
  withMIDI([&](auto& M) { M.sendSysEx(sizeof(terminator), terminator); });
}

void handleLibDelete(const uint8_t* d, unsigned len) {
  // payload: entryType, nameLen, name...
  if (len < 2 || d[0] != 0) {
    sendXferAck(SYSEX_LIB_DELETE, 0, XFER_ERR_TYPE);
    return;
  }
  uint8_t nameLen = d[1];
  if (nameLen < 1 || nameLen > NAME_MAX || len < 2u + nameLen) {
    sendXferAck(SYSEX_LIB_DELETE, 0, XFER_ERR_NAME);
    return;
  }
  char name[NAME_FIELD_LEN] = { 0 };
  for (byte i = 0; i < nameLen; i++) {
    name[i] = (char)(d[2 + i] & 0x7F);
  }
  for (uint8_t i = 0; i < libraryCount(LibType::Tuning); i++) {
    if (strncmp(libraryEntryName(LibType::Tuning, i), name, NAME_FIELD_LEN) == 0) {
      deleteLibraryEntry(LibType::Tuning, i);
      refreshUserLibraryMenuItems();
      sendXferAck(SYSEX_LIB_DELETE, 0, XFER_OK);
      return;
    }
  }
  sendXferAck(SYSEX_LIB_DELETE, 0, XFER_ERR_NAME);
}

// Route a library-transfer command. Returns true when handled.
// allowFlash is false in delegated mode (SysEx there runs on core 1,
// where LittleFS writes are not safe).
bool dispatchLibrarySysEx(byte command, const uint8_t* payload, unsigned len, bool allowFlash) {
  switch (command) {
    case SYSEX_XFER_BEGIN:
    case SYSEX_XFER_DATA:
    case SYSEX_XFER_END:
    case SYSEX_LIB_LIST:
    case SYSEX_LIB_DELETE:
      break;
    default:
      return false;
  }
  if (!allowFlash) {
    sendXferAck(command, 0, XFER_ERR_MODE);
    return true;
  }
  switch (command) {
    case SYSEX_XFER_BEGIN: handleXferBegin(payload, len); break;
    case SYSEX_XFER_DATA: handleXferData(payload, len); break;
    case SYSEX_XFER_END: handleXferEnd(); break;
    case SYSEX_LIB_LIST: handleLibList(payload, len); break;
    case SYSEX_LIB_DELETE: handleLibDelete(payload, len); break;
    default: break;
  }
  return true;
}

void processDelegatedSysEx(const uint8_t* data, const unsigned int len) {
  if (len < 1) {
    return;
  }
  if (dispatchLibrarySysEx(data[0], &data[1], len - 1, false)) {
    return;
  }
  switch (data[0]) {
    case SYSEX_DELEGATED_ENTER:
      break;
    case SYSEX_DELEGATED_EXIT:
      toggleDelegated();
      break;
    case SYSEX_LED:
      processLedSysEx(&data[1], len - 1);
      break;
    default:
      sendToLog("ignoring unknown delegated SysEx code " + std::to_string(data[0]));
      break;
  }
}

void processIncomingSysEx(const uint8_t* data, const unsigned int len) {
  if (reportDeviceIdentity(data, len)) {
    return;
  }
  if (len >= 4 && data[0] == 0xF0 && data[1] == 0x7D) {
    if (dispatchLibrarySysEx(data[2], &data[3], len - 4, true)) {
      return;
    }
  }
  if ((len == 4) && (data[1] == 0x7D) && (data[2] == SYSEX_DELEGATED_ENTER)) {
    toggleDelegated();
  }
}

template <class MidiInterface>
void processIncomingMIDIInterface(MidiInterface& M) {
  while (M.read()) {
    const auto type = M.getType();
    if (type == MIDI_NAMESPACE::SystemExclusive) {
      const uint8_t* sysex = M.getSysExArray();
      const unsigned int len = M.getSysExArrayLength();
      processIncomingSysEx(sysex, len);
      continue;
    }

    const byte n    = M.getData1();  // note
    const byte v    = M.getData2();  // velocity

    if (type == MIDI_NAMESPACE::NoteOn) {
      // treat NoteOn vel==0 as NoteOff
      applyExternalMidiToHex(n, v != 0);
    } else if (type == MIDI_NAMESPACE::NoteOff
               || (type == MIDI_NAMESPACE::NoteOn && v == 0)) {
      applyExternalMidiToHex(n, false);
    }
  }
}

void processIncomingMIDIDelegated() {
  withMIDI([&](auto& M) {
    while (M.read()) {
      const auto type = M.getType();
      if (type == MIDI_NAMESPACE::SystemExclusive) {
        const uint8_t* sysex = M.getSysExArray();
        const unsigned int len = M.getSysExArrayLength();
        if (len <= 3 || reportDeviceIdentity(sysex, len)) {
          continue;
        }
        if ((sysex[0] != 0xF0) || (sysex[len - 1] != 0xF7)) {
          sendToLog("invalid delegated SysEx received; ignoring");
          continue;
        }
        if (sysex[1] != 0x7D) {
          sendToLog("delegated incoming: ignoring SysEx vendor " + std::to_string(sysex[1]));
          continue;
        }
        processDelegatedSysEx(&sysex[2], len - 3);
      } else {
        sendToLog("delegated incoming: " + std::to_string(type));
      }
    }
  });
}

void RAM_FUNC(processIncomingMIDI)() {
  if (delegatedControl) {
    return;
  }
  if (midiD & MIDID_USB) processIncomingMIDIInterface(UMIDI);
  if (midiD & MIDID_SER) processIncomingMIDIInterface(SMIDI);
}

void animateLEDs() {
  if (delegatedControl) {
    return;
  }
  for (byte i = 0; i < LED_COUNT; ++i) {
    h[i].animate = false;
  }
  switch (animationType) {
    case ANIMATE_BUTTON:
    case ANIMATE_NONE:
      break;
    case ANIMATE_STAR:
    case ANIMATE_SPLASH:
      animateRadial();
      break;
    case ANIMATE_ORBIT:
      animateOrbit();
      break;
    case ANIMATE_OCTAVE:
    case ANIMATE_BY_NOTE:
      animateMirror();
      break;
    case ANIMATE_BEAMS:
      animateStaticBeams();
      break;
    case ANIMATE_SPLASH_REVERSE:
    case ANIMATE_STAR_REVERSE:
      animateRadialReverse();
      break;
    case ANIMATE_MIDI_IN:
      for (byte i = 0; i < LED_COUNT; ++i) {
        if (h[i].externalNoteDepth > 0) {
          h[i].animate = true;
        }
      }
      break;
    default:
      break;
  }
}

// @assignment
/*
    This section of the code contains broad
    procedures for assigning musical notes
    and related values to each button
    of the hex grid.
  */
// run this if the layout, root, or transposition changes, but not if color or scale changes
void assignPitches() {
  sendToLog("assignPitch was called:");
  for (auto& bucket : midiNoteToHexIndices) {
    bucket.clear();
  }
  // The extended MIDI note index gives every scale step its own slot,
  // anchored so the root hex lands on its nearest MIDI note number.
  int32_t rootMidiIndex = lround(freqToMIDI(performState.rootFrequencyHz));
  int32_t lowestMidiIndex = std::numeric_limits<int32_t>::max();
  for (byte i = 0; i < LED_COUNT; i++) {
    if (!(h[i].isCmd)) {
      // steps reflect transposition, but NOT the key of the scale.
      int32_t steps = h[i].stepsFromRoot + performState.transposeSteps;
      int32_t midiIndex = rootMidiIndex + steps;
      h[i].midiNoteIndex = midiIndex;
      if (standardMidiMicrotonalActive && midiIndex < lowestMidiIndex) {
        lowestMidiIndex = midiIndex;
      }
    }
  }

  if (standardMidiMicrotonalActive && lowestMidiIndex != std::numeric_limits<int32_t>::max()) {
    int32_t offset = midiChannelOffset(lowestMidiIndex);
    int32_t baseIndex = positiveMod(static_cast<int>(defaultMidiChannel - 1 - offset), 16);
    standardMidiBaseChannel = static_cast<byte>(baseIndex + 1);
  } else {
    standardMidiBaseChannel = defaultMidiChannel;
  }

  for (byte i = 0; i < LED_COUNT; i++) {
    if (!(h[i].isCmd)) {
      // pitch = root frequency raised by the tuning-table cents for
      // this button's step count (period wraps included)
      int32_t steps = h[i].stepsFromRoot + performState.transposeSteps;
      float cents = tuningState.centsOfSteps(steps);
      float targetFrequency = performState.rootFrequencyHz * exp2(cents / 1200.0f);
      float N = freqToMIDI(targetFrequency);
      if (standardMidiMicrotonalActive) {
        byte mappedNote = 0;
        byte mappedChannel = 0;
        mapExtendedMidiNote(h[i].midiNoteIndex, standardMidiBaseChannel, mappedNote, mappedChannel);
        h[i].note = mappedNote;
        h[i].bend = 0;
        h[i].frequency = targetFrequency;
        h[i].mappedMidiChannel = mappedChannel;
      } else {
        h[i].mappedMidiChannel = 0;
        if (N < 0 || N >= 128) {
          h[i].note = UNUSED_NOTE;
          h[i].bend = 0;
          h[i].frequency = 0.0;
        } else {
          h[i].note = ((N >= 127) ? 127 : round(N));
          h[i].bend = (ldexp(N - h[i].note, 13) / MPEpitchBendSemis);
          h[i].frequency = targetFrequency;
        }
      }
      h[i].jiRetune = 0;
      h[i].jiFrequencyMultiplier = 1.0f;
      if (h[i].note < 128) {
        midiNoteToHexIndices[h[i].note].push_back(i);
      }
      h[i].externalNoteDepth = 0;
      sendToLog(
        "hex #" + std::to_string(i) + ", " + "steps=" + std::to_string(h[i].stepsFromRoot) + ", " + "isCmd? " + std::to_string(h[i].isCmd) + ", " + "note=" + std::to_string(h[i].note) + ", " + "bend=" + std::to_string(h[i].bend) + ", " + "freq=" + std::to_string(h[i].frequency) + ", " + "inScale? " + std::to_string(h[i].inScale) + ".");
    }
  }
  sendToLog("assignPitches complete.");
}

void refreshMidiRouting() {
  resetTuningMIDI();
  assignPitches();
}

void applyScale() {
  sendToLog("applyScale was called:");
  for (byte i = 0; i < LED_COUNT; ++i) {
    if (!h[i].isCmd) {
      h[i].inScale = scaleState.contains(h[i].degree);
      sendToLog(
        "hex #" + std::to_string(i) + ", " + "steps=" + std::to_string(h[i].stepsFromRoot) + ", " + "isCmd? " + std::to_string(h[i].isCmd) + ", " + "note=" + std::to_string(h[i].note) + ", " + "inScale? " + std::to_string(h[i].inScale) + ".");
    }
  }
  setLEDcolorCodes();
  sendToLog("applyScale complete.");
}
void applyLayout() {  // call this function when the layout, tuning, or root hex changes
  sendToLog("buildLayout was called:");
  ///////////////////////////////////////////////////////////////////////////////////////
  int16_t acrossSteps = layoutState.acrossSteps;  // x
  int16_t dnLeftSteps = layoutState.dnLeftSteps;  // y
  if (mirrorUpDown) {
    dnLeftSteps = -(acrossSteps + dnLeftSteps);  // y = -(x + y)
  }
  if (mirrorLeftRight) {
    dnLeftSteps = acrossSteps + dnLeftSteps;  // y = x + y
    acrossSteps = -acrossSteps;               // x = -x
  }
  for (byte rotations = 0; rotations < layoutRotation; rotations++) {
    // rotate the two lattice vectors by 60 degrees
    int16_t rotatedAcross = acrossSteps + dnLeftSteps;
    int16_t rotatedDnLeft = -acrossSteps;
    acrossSteps = rotatedAcross;
    dnLeftSteps = rotatedDnLeft;
  }
  ////////////////////////////////////////////////////////////////////////////////////////
  byte rootHex = performState.rootHex;
  for (byte i = 0; i < LED_COUNT; i++) {
    if (!(h[i].isCmd)) {
      int8_t distCol = h[i].coordCol - h[rootHex].coordCol;
      int8_t distRow = h[i].coordRow - h[rootHex].coordRow;
      h[i].stepsFromRoot = ((distCol * acrossSteps) + (distRow * (acrossSteps + (2 * dnLeftSteps)))) / 2;
      h[i].degree = tuningState.degreeOfSteps(h[i].stepsFromRoot);
      sendToLog(
        "hex #" + std::to_string(i) + ", " + "steps from root=" + std::to_string(h[i].stepsFromRoot) + ".");
    }
  }
  applyScale();     // when layout changes, have to re-apply scale and re-apply LEDs
  assignPitches();  // same with pitches
  sendToLog("buildLayout complete.");
}
void RAM_FUNC(cmdOn)(byte x) {  // volume and mod wheel read all current buttons
  switch (h[x].note) {
    case CMDB + 3:
      toggleWheel = !toggleWheel;
      break;
    case HARDWARE_V1_2:
      Hardware_Version = h[x].note;
      setupHardware();
      break;
    default:
      // the rest should all be taken care of within the wheelDef structure
      break;
  }
}
void RAM_FUNC(cmdOff)(byte x) {  // pitch bend wheel only if buttons held.
  switch (h[x].note) {
    default:
      break;  // nothing; should all be taken care of within the wheelDef structure
  }
}

// --------------------------------------------------------
// Settings File Header Definition
// --------------------------------------------------------
struct ProfileFileHeader {
  char magic[3];   // "HXP"
  uint8_t version; // profile format version
  uint32_t crc32;  // CRC32 of the ProfileRecord that follows
};

constexpr uint8_t CURRENT_SETTINGS_VERSION = 13;  // 13: PaletteCenterOnKey slot -> ScreenRotation
constexpr uint8_t PROFILE_COUNT = 9;
constexpr uint8_t DEFAULT_PROFILE_INDEX = 0;

// CRC32 computation for settings integrity verification
uint32_t crc32(const uint8_t* data, size_t length) {
  uint32_t crc = 0xFFFFFFFF;
  for (size_t i = 0; i < length; i++) {
    crc ^= data[i];
    for (int j = 0; j < 8; j++) {
      crc = (crc >> 1) ^ (0xEDB88320 & -(crc & 1));
    }
  }
  return ~crc;
}

// ==================================================
// Settings Definitions
// ==================================================
// There are 4 steps to make a new setting work properly.
// I will document each SETTINGS STEP as below to make it easy to find.
// SETTINGS STEP 1 - Define each setting by name.
enum class SettingKey : uint8_t {
  Debug,
  RotaryInvert,
  AutoSave,
  MPEpitchBend,
  MPEMode,
  ExtraMPE,
  MPELowestChannel,
  MPEHighestChannel,
  MPELowPriority,
  DefaultMIDIChannel,
  CC74Value,
  CurrentTuning,
  CurrentLayout,
  CurrentScale,
  CurrentKeyStepsFromA,
  CurrentTransposeSteps,
  LayoutRotation,
  MirrorLeftRight,
  MirrorUpDown,
  ScaleLock,
  ScreenRotation,  // reclaimed slot (was retired PaletteCenterOnKey)
  WheelAltMode,
  PBSticky,
  ModSticky,
  PBWheelSpeed,
  ModWheelSpeed,
  VelWheelSpeed,
  PlaybackMode,
  Waveform,
  AudioDestination,
  ArpeggiatorDivision,
  SynthBPM,
  ColorMode,
  RestLedBrightness,
  DimLedBrightness,
  GlobalBrightness,
  AnimationType,
  ProgramChange,
  JustIntonationBPMSync,
  BeatBPM,
  BPMMultiplier,
  DynamicJI,
  EnvelopeAttackIndex,
  EnvelopeDecayIndex,
  EnvelopeSustainLevel,
  EnvelopeReleaseIndex,
  DisplayPlayedNotes,
  LedCurrentLimitMode,
  SynthDrive,
  SynthModTarget,
  SynthVibratoSpeed,
  MetronomeMode,
  MetronomeSignature,
  EffectEnvelopeAttackIndex,
  EffectEnvelopeDecayIndex,
  EffectEnvelopeSustainLevel,
  EffectEnvelopeReleaseIndex,
  BootAnimationEnabled,
  EffectEnvelopeTarget,
  EffectEnvelopeAmount,
  EffectEnvelope2Target,
  EffectEnvelope2Amount,
  EffectEnvelope2AttackIndex,
  EffectEnvelope2DecayIndex,
  EffectEnvelope2SustainLevel,
  EffectEnvelope2ReleaseIndex,
  SynthAttackEffect,       // Deprecated: hidden and ignored by runtime.
  EnvelopeHoldIndex,
  EffectEnvelopeHoldIndex,
  EffectEnvelope2HoldIndex,
  SynthModAmount,
  // This must remain last – it gives the total number of settings.
  NumSettings
};

// Use a constexpr to get the total number of settings.
constexpr uint8_t NUM_SETTINGS = static_cast<uint8_t>(SettingKey::NumSettings);
static_assert(SETTINGS_SLOT_BYTES == NUM_SETTINGS,
              "update SETTINGS_SLOT_BYTES in @persistenceModel when adding settings");

constexpr uint8_t SYNTH_PRESET_COUNT = 8;
constexpr uint8_t SYNTH_PRESET_FILE_VERSION = 3;
constexpr std::array<SettingKey, 27> synthPresetKeys = {
  SettingKey::PlaybackMode,
  SettingKey::Waveform,
  SettingKey::SynthDrive,
  SettingKey::SynthModTarget,
  SettingKey::SynthModAmount,
  SettingKey::SynthVibratoSpeed,
  SettingKey::ArpeggiatorDivision,
  SettingKey::SynthBPM,
  SettingKey::EnvelopeAttackIndex,
  SettingKey::EnvelopeHoldIndex,
  SettingKey::EnvelopeDecayIndex,
  SettingKey::EnvelopeSustainLevel,
  SettingKey::EnvelopeReleaseIndex,
  SettingKey::EffectEnvelopeTarget,
  SettingKey::EffectEnvelopeAmount,
  SettingKey::EffectEnvelopeAttackIndex,
  SettingKey::EffectEnvelopeHoldIndex,
  SettingKey::EffectEnvelopeDecayIndex,
  SettingKey::EffectEnvelopeSustainLevel,
  SettingKey::EffectEnvelopeReleaseIndex,
  SettingKey::EffectEnvelope2Target,
  SettingKey::EffectEnvelope2Amount,
  SettingKey::EffectEnvelope2AttackIndex,
  SettingKey::EffectEnvelope2HoldIndex,
  SettingKey::EffectEnvelope2DecayIndex,
  SettingKey::EffectEnvelope2SustainLevel,
  SettingKey::EffectEnvelope2ReleaseIndex
};
constexpr size_t SYNTH_PRESET_VALUE_COUNT = synthPresetKeys.size();
constexpr std::array<uint8_t, 4> legacySynthVibratoSpeedIndexToCurrent = {
  3, 5, 7, 9
};

inline uint8_t remapLegacyEnvelopeTimeIndex(uint8_t legacyIndex) {
  if (legacyIndex >= legacyEnvelopeTimeIndexToCurrent.size()) {
    return legacyEnvelopeTimeIndexToCurrent.back();
  }
  return legacyEnvelopeTimeIndexToCurrent[legacyIndex];
}

inline bool isEnvelopeTimeSettingKey(SettingKey key) {
  switch (key) {
    case SettingKey::EnvelopeAttackIndex:
    case SettingKey::EnvelopeHoldIndex:
    case SettingKey::EnvelopeDecayIndex:
    case SettingKey::EnvelopeReleaseIndex:
    case SettingKey::EffectEnvelopeAttackIndex:
    case SettingKey::EffectEnvelopeHoldIndex:
    case SettingKey::EffectEnvelopeDecayIndex:
    case SettingKey::EffectEnvelopeReleaseIndex:
    case SettingKey::EffectEnvelope2AttackIndex:
    case SettingKey::EffectEnvelope2HoldIndex:
    case SettingKey::EffectEnvelope2DecayIndex:
    case SettingKey::EffectEnvelope2ReleaseIndex:
      return true;
    default:
      return false;
  }
}

inline uint8_t remapLegacySynthVibratoSpeedIndex(uint8_t legacyIndex) {
  if (legacyIndex >= legacySynthVibratoSpeedIndexToCurrent.size()) {
    return SYNTH_VIBRATO_SPEED_DEFAULT;
  }
  return legacySynthVibratoSpeedIndexToCurrent[legacyIndex];
}

// ==================================================
// Global Settings Array and Factory Defaults
// ==================================================

ProfileRecord profileRecords[PROFILE_COUNT];
uint8_t* settings = profileRecords[DEFAULT_PROFILE_INDEX].byteSettings;
uint8_t activeProfileIndex = DEFAULT_PROFILE_INDEX;
uint8_t defaultProfileIndex = DEFAULT_PROFILE_INDEX;
extern bool settingsDirty;
void syncSettingsToRuntime();

struct SynthPresetFileHeader {
  char magic[3];     // "SYP"
  uint8_t version;
  uint32_t crc32;
};

struct SynthPresetSlot {
  uint8_t valid = 0;
  uint8_t values[SYNTH_PRESET_VALUE_COUNT] = {};
};

std::array<SynthPresetSlot, SYNTH_PRESET_COUNT> synthPresets = {};

void remapLegacySynthPresetEnvelopeTimes(SynthPresetSlot& preset) {
  if (!preset.valid) {
    return;
  }
  for (size_t i = 0; i < synthPresetKeys.size(); ++i) {
    if (isEnvelopeTimeSettingKey(synthPresetKeys[i])) {
      preset.values[i] = remapLegacyEnvelopeTimeIndex(preset.values[i]);
    }
  }
}

void remapLegacySynthPresetVibratoSpeed(SynthPresetSlot& preset) {
  if (!preset.valid) {
    return;
  }
  for (size_t i = 0; i < synthPresetKeys.size(); ++i) {
    if (synthPresetKeys[i] == SettingKey::SynthVibratoSpeed) {
      preset.values[i] = remapLegacySynthVibratoSpeedIndex(preset.values[i]);
      return;
    }
  }
}

inline uint8_t settingValue(SettingKey key) {
  return settings[static_cast<uint8_t>(key)];
}

inline bool settingEnabled(SettingKey key) {
  return settingValue(key) != 0;
}

inline int decodeBiasedSetting(SettingKey key) {
  return static_cast<int>(settingValue(key)) - 128;
}

// SETTINGS STEP 2 - Define factory defaults (in the same order as the enum).
// Adjust values below to match your desired defaults.
const uint8_t factoryDefaults[NUM_SETTINGS] = {
  /* Debug                        */ 0,
  /* Invert rotary encoder        */ 0,
  /* Auto save settings           */ 1,
  /* MPE pitch bend semitones     */ 48,
  /* MPE Mode                     */ MPE_MODE_AUTO,
  /* Extra MPE Messages           */ 0,
  /* MPE Lowest Channel           */ 2,
  /* MPE Highest Channel          */ 16,
  /* MPE Low Priority Mode        */ 0,
  /* Default MIDI Channel         */ 1,
  /* CC74 value                   */ 0,
  /* CurrentTuning                */ TUNING_12EDO,
  /* CurrentLayout                */ 0,
  /* CurrentScale                 */ 0,
  /* CurrentKeyStepsFromA         */ 119,   // -9 + 128
  /* CurrentTransposeSteps        */ 128,   // 0 + 128
  /* LayoutRotation               */ 0,
  /* MirrorLeftRight              */ 0,
  /* MirrorUpDown                 */ 0,
  /* ScaleLock                    */ 0,
  /* ScreenRotation               */ 0,
  /* WheelAltMode                 */ 0,
  /* PBSticky                     */ 0,
  /* ModSticky                    */ 0,
  /* PBWheelSpeed (2^N)           */ 10,    // 2^10 == 1024
  /* ModWheelSpeed                */ 8,
  /* VelWheelSpeed                */ 8,
  /* PlaybackMode                 */ SYNTH_OFF,
  /* Waveform                     */ WAVEFORM_HYBRID,
  /* AudioDestination             */ 0,
  /* ArpeggiatorDivision          */ 32,
  /* SynthBPM                     */ 120,
  /* ColorMode                    */ RAINBOW_MODE,
  /* Rest LED Brightness          */ 255,
  /* Dim LED Brightness           */ 255,
  /* GlobalBrightness             */ BRIGHT_DIM,
  /* AnimationType                */ ANIMATE_BUTTON,
  /* ProgramChange                */ 0,
  /* JustIntonationBPMSync        */ 0,
  /* BeatBPM                      */ 60,
  /* BPMMultiplier                */ 1,
  /* DynamicJI                    */ 0,
  /* EnvelopeAttackIndex          */ 2,
  /* EnvelopeDecayIndex           */ 4,
  /* EnvelopeSustainLevel         */ 127,
  /* EnvelopeReleaseIndex         */ 4,
  /* Display played notes         */ 1,
  /* LED current limit mode       */ LED_CURRENT_LIMIT_500MA,
  /* SynthDrive                   */ SYNTH_DRIVE_OFF,
  /* SynthModTarget               */ SYNTH_MOD_TARGET_TONE,
  /* SynthVibratoSpeed            */ SYNTH_VIBRATO_SPEED_DEFAULT,
  /* MetronomeMode                */ METRONOME_MODE_OFF,
  /* MetronomeSignature           */ 0,
  /* EffectEnvelopeAttackIndex    */ 0,
  /* EffectEnvelopeDecayIndex     */ 0,
  /* EffectEnvelopeSustainLevel   */ 0,
  /* EffectEnvelopeReleaseIndex   */ 0,
  /* BootAnimationEnabled         */ 1,
  /* EffectEnvelopeTarget         */ SYNTH_MOD_TARGET_VIBRATO,
  /* EffectEnvelopeAmount         */ SYNTH_FX_AMOUNT_FULL,
  /* EffectEnvelope2Target        */ SYNTH_MOD_TARGET_PITCH,
  /* EffectEnvelope2Amount        */ SYNTH_FX_AMOUNT_FULL,
  /* EffectEnvelope2AttackIndex   */ 0,
  /* EffectEnvelope2DecayIndex    */ 0,
  /* EffectEnvelope2SustainLevel  */ 0,
  /* EffectEnvelope2ReleaseIndex  */ 0,
  /* SynthAttackEffect deprecated */ 0,
  /* EnvelopeHoldIndex            */ 0,
  /* EffectEnvelopeHoldIndex      */ 0,
  /* EffectEnvelope2HoldIndex     */ 0,
  /* SynthModAmount               */ SYNTH_MOD_AMOUNT_FULL,
};

// ==================================================
// File System Handling: LittleFS Setup
// ==================================================
bool fileSystemExists = false;

void setupFileSystem() {
  Serial.begin(115200);
  LittleFSConfig cfg;
  cfg.setAutoFormat(true);  // Format automatically if LittleFS cannot be mounted.
  LittleFS.setConfig(cfg);
  fileSystemExists = LittleFS.begin();
  if (!fileSystemExists) {
    // Mount failed (first boot or corrupted FS). USB enumeration guard in
    // setup() already waited up to 2 s, so only a short extra margin here.
    sendToLog("LittleFS mount failed. Formatting after USB settles...");
    delay(500);
    if (LittleFS.format()) {
      sendToLog("LittleFS format succeeded. Mounting...");
      fileSystemExists = LittleFS.begin();
      if (!fileSystemExists) {
        sendToLog("Error: mount failed after format.");
      } else {
        sendToLog("LittleFS mounted successfully after format.");
      }
    } else {
      sendToLog("Error: LittleFS format failed.");
    }
  } else {
    sendToLog("LittleFS mounted successfully.");
  }
  if (fileSystemExists) {
    // one directory per storage family; mkdir is a no-op when present
    LittleFS.mkdir("/profiles");
    LittleFS.mkdir("/lib");
    LittleFS.mkdir("/lib/t");  // user tunings
    LittleFS.mkdir("/lib/l");  // user layouts
    LittleFS.mkdir("/lib/s");  // user scales
    LittleFS.mkdir("/lib/c");  // user color sets
    LittleFS.mkdir("/lib/p");  // combined layout presets
  }
}

// --------------------------------------------------------
// Persistent Settings Functions: Save, Load, Restore
// --------------------------------------------------------
void defaultProfileRecord(ProfileRecord& r, uint8_t slot) {
  memset(&r, 0, sizeof(ProfileRecord));
  if (slot == 0) {
    snprintf(r.name, NAME_FIELD_LEN, "Boot/Auto");
  } else {
    snprintf(r.name, NAME_FIELD_LEN, "Profile %u", slot);
  }
  r.rootHex = 64;                    // Wicki-Hayden anchor hex
  r.rootFrequencyHz = 261.6255653f;  // middle C
  packName("12 EDO (Normal)", r.tuning.name);
  r.tuning.noteCount = 12;
  r.tuning.factoryIndex = TUNING_12EDO;
  r.tuning.flags = 1;  // equal-step
  r.tuning.etStepCents = 100.0f;
  for (int i = 0; i < 12; i++) {
    r.tuning.cents[i] = 100.0f * (i + 1);
  }
  packName("Wicki-Hayden", r.layout.name);
  r.layout.acrossSteps = 2;
  r.layout.dnLeftSteps = -7;
  r.layout.flags = 1;  // portrait
  for (int d = 0; d < MAX_SCALE_DIVISIONS; d++) {
    r.color.hueTenths[d] = 0;
    r.color.sat[d] = SAT_BW;
    r.color.val[d] = VALUE_NORMAL;
  }
  for (int g = 0; g < MAX_COLOR_GROUPS; g++) {
    r.color.groupHueTenths[g] = static_cast<uint16_t>(DEFAULT_GROUP_COLORS[g].hue * 10.0f) % 3600;
    r.color.groupSat[g] = DEFAULT_GROUP_COLORS[g].sat;
    r.color.groupVal[g] = DEFAULT_GROUP_COLORS[g].val;
  }
  packName("None", r.scale.name);
  memset(r.scale.mask, 0xFF, sizeof(r.scale.mask));  // every degree in scale
  memcpy(r.byteSettings, factoryDefaults, NUM_SETTINGS);
  if (Hardware_Version == HARDWARE_V1_2) {
    r.byteSettings[static_cast<uint8_t>(SettingKey::RotaryInvert)] = 1;
  }
}

void applyFactoryDefaultsToSettings() {
  defaultProfileIndex = DEFAULT_PROFILE_INDEX;  // profile 1 is the canonical boot target
  for (uint8_t profile = 0; profile < PROFILE_COUNT; ++profile) {
    defaultProfileRecord(profileRecords[profile], profile);
  }
  activeProfileIndex = defaultProfileIndex;
  settings = profileRecords[activeProfileIndex].byteSettings;
  settingsDirty = false;
}

// --------------------------------------------------------
// Per-slot profile files: /profiles/pN.dat
// --------------------------------------------------------
// Settings format v12 intentionally does NOT migrate from the legacy
// combined /settings.dat (v11 and earlier); that file is deleted on
// boot and factory defaults apply. Add future migrations here
// (v12 -> v13, ...) if the record layout changes again.
void profileSlotPath(uint8_t slot, char* buf, size_t len) {
  snprintf(buf, len, "/profiles/p%u.dat", slot);
}

uint8_t pendingProfileWriteSlot = DEFAULT_PROFILE_INDEX;
void writePendingProfileSlot() {
  char path[24];
  profileSlotPath(pendingProfileWriteSlot, path, sizeof(path));
  File f = LittleFS.open(path, "w");
  if (!f) {
    sendToLog("Error opening profile file for writing.");
    return;
  }
  ProfileFileHeader header;
  memcpy(header.magic, "HXP", 3);
  header.version = CURRENT_SETTINGS_VERSION;
  header.crc32 = crc32(reinterpret_cast<const uint8_t*>(&profileRecords[pendingProfileWriteSlot]),
                       sizeof(ProfileRecord));
  f.write(reinterpret_cast<uint8_t*>(&header), sizeof(header));
  f.write(reinterpret_cast<const uint8_t*>(&profileRecords[pendingProfileWriteSlot]),
          sizeof(ProfileRecord));
  f.close();
}

void writeProfileSlot(uint8_t slot) {
  if (slot >= PROFILE_COUNT) {
    return;
  }
  pendingProfileWriteSlot = slot;
  flashSafeWrite(writePendingProfileSlot);
}

// Read one slot file; on any validation failure only this slot is
// reset to factory defaults (and rewritten so the next boot is clean).
void readProfileSlot(uint8_t slot) {
  char path[24];
  profileSlotPath(slot, path, sizeof(path));
  bool ok = false;
  File f = LittleFS.open(path, "r");
  if (f) {
    ProfileFileHeader header;
    if (f.read(reinterpret_cast<uint8_t*>(&header), sizeof(header)) == sizeof(header)
        && strncmp(header.magic, "HXP", 3) == 0
        && header.version == CURRENT_SETTINGS_VERSION
        && f.read(reinterpret_cast<uint8_t*>(&profileRecords[slot]), sizeof(ProfileRecord))
             == sizeof(ProfileRecord)
        && crc32(reinterpret_cast<const uint8_t*>(&profileRecords[slot]), sizeof(ProfileRecord))
             == header.crc32) {
      ok = true;
    }
    f.close();
  }
  if (!ok) {
    sendToLog("Profile slot " + std::to_string(slot) + " missing or invalid; using defaults.");
    if (slot == DEFAULT_PROFILE_INDEX) {
      settingsFileMissingOnBoot = true;  // drives the first-boot LED diagnostic
    }
    defaultProfileRecord(profileRecords[slot], slot);
    writeProfileSlot(slot);
  }
}

void load_profiles() {
  if (!fileSystemExists) {
    sendToLog("No filesystem. Using default settings.");
    applyFactoryDefaultsToSettings();
    return;
  }
  if (LittleFS.exists("/settings.dat")) {
    LittleFS.remove("/settings.dat");
    sendToLog("Removed legacy /settings.dat (no migration to v12).");
  }
  for (uint8_t slot = 0; slot < PROFILE_COUNT; ++slot) {
    readProfileSlot(slot);
  }
  activeProfileIndex = defaultProfileIndex = DEFAULT_PROFILE_INDEX;
  settings = profileRecords[activeProfileIndex].byteSettings;
  settingsDirty = false;
  rebuildAllLibraryIndexes();
}

// --------------------------------------------------------
// Named user libraries: /lib/<t|l|s|c|p>/NN.dat
// --------------------------------------------------------
// Standalone user-saved tunings, layouts, scales, color sets, and
// combined layout presets (tuning + layout + colors) that appear in
// the menus alongside the factory presets. Each file
// is a LibEntryHeader + a 16-byte display name + one serialized Rec.
// Numbered filenames are used because display names may contain
// characters that are not filesystem-safe. SysEx uploads (see
// docs/delegated-control.md) land in the same tuning library.

const char* libDirOf(LibType t) {
  switch (t) {
    case LibType::Tuning: return "/lib/t";
    case LibType::Layout: return "/lib/l";
    case LibType::Scale: return "/lib/s";
    case LibType::Preset: return "/lib/p";
    default: return "/lib/c";
  }
}
char libTypeCharOf(LibType t) {
  switch (t) {
    case LibType::Tuning: return 'T';
    case LibType::Layout: return 'L';
    case LibType::Scale: return 'S';
    case LibType::Preset: return 'P';
    default: return 'C';
  }
}
size_t libPayloadSizeOf(LibType t) {
  switch (t) {
    case LibType::Tuning: return sizeof(TuningRec);
    case LibType::Layout: return sizeof(LayoutRec);
    case LibType::Scale: return sizeof(ScaleRec);
    case LibType::Preset: return sizeof(LayoutPresetRec);
    default: return sizeof(ColorRec);
  }
}
void libEntryPath(LibType t, uint8_t fileId, char* buf, size_t len) {
  snprintf(buf, len, "%s/%02u.dat", libDirOf(t), fileId);
}

// Scan one library directory and cache entry names for the menus.
void rebuildLibraryIndex(LibType t) {
  uint8_t typeIdx = static_cast<uint8_t>(t);
  libCount[typeIdx] = 0;
  if (!fileSystemExists) return;
  for (uint8_t fileId = 0; fileId < LIB_MAX_ENTRIES; fileId++) {
    char path[24];
    libEntryPath(t, fileId, path, sizeof(path));
    File f = LittleFS.open(path, "r");
    if (!f) continue;
    LibEntryHeader header;
    char name[NAME_FIELD_LEN];
    if (f.read(reinterpret_cast<uint8_t*>(&header), sizeof(header)) == sizeof(header)
        && strncmp(header.magic, "HX", 2) == 0
        && header.type == libTypeCharOf(t)
        && header.version == LIB_FILE_VERSION
        && header.payloadSize == libPayloadSizeOf(t)
        && f.read(reinterpret_cast<uint8_t*>(name), NAME_FIELD_LEN) == NAME_FIELD_LEN) {
      LibIndexEntry& e = libIndex[typeIdx][libCount[typeIdx]++];
      e.fileId = fileId;
      memcpy(e.name, name, NAME_FIELD_LEN);
      e.name[NAME_FIELD_LEN - 1] = '\0';
    }
    f.close();
  }
}
void rebuildAllLibraryIndexes() {
  for (uint8_t t = 0; t < LIB_TYPE_COUNT; t++) {
    rebuildLibraryIndex(static_cast<LibType>(t));
  }
}

uint8_t libraryCount(LibType t) {
  return libCount[static_cast<uint8_t>(t)];
}
const char* libraryEntryName(LibType t, uint8_t index) {
  if (index >= libraryCount(t)) return "";
  return libIndex[static_cast<uint8_t>(t)][index].name;
}

// Read one entry's payload into libScratch, validating the CRC.
bool readLibraryPayload(LibType t, uint8_t index) {
  if (index >= libraryCount(t)) return false;
  char path[24];
  libEntryPath(t, libIndex[static_cast<uint8_t>(t)][index].fileId, path, sizeof(path));
  File f = LittleFS.open(path, "r");
  if (!f) return false;
  LibEntryHeader header;
  char name[NAME_FIELD_LEN];
  size_t payloadSize = libPayloadSizeOf(t);
  bool ok = f.read(reinterpret_cast<uint8_t*>(&header), sizeof(header)) == sizeof(header)
            && f.read(reinterpret_cast<uint8_t*>(name), NAME_FIELD_LEN) == NAME_FIELD_LEN
            && f.read(reinterpret_cast<uint8_t*>(&libScratch), payloadSize) == payloadSize;
  f.close();
  if (!ok) return false;
  // CRC covers name + payload
  uint32_t crc = crc32(reinterpret_cast<const uint8_t*>(name), NAME_FIELD_LEN);
  crc = ~crc;  // continue the running CRC across both spans
  for (size_t i = 0; i < payloadSize; i++) {
    crc ^= reinterpret_cast<const uint8_t*>(&libScratch)[i];
    for (int j = 0; j < 8; j++) {
      crc = (crc >> 1) ^ (0xEDB88320 & -(crc & 1));
    }
  }
  crc = ~crc;
  return crc == header.crc32;
}

// Apply a validated library entry to the running state. The caller
// runs the appropriate refresh chain afterwards.
bool loadLibraryEntry(LibType t, uint8_t index) {
  if (!readLibraryPayload(t, index)) return false;
  switch (t) {
    case LibType::Tuning: applyTuningRec(libScratch.tuning); break;
    case LibType::Layout: applyLayoutRec(libScratch.layout); break;
    case LibType::Scale: applyScaleRec(libScratch.scale); break;
    case LibType::Preset: applyPresetRec(libScratch.preset); break;
    default: applyColorRec(libScratch.colors); break;
  }
  markSettingsDirty();
  return true;
}

// Deferred write state (flashSafeWrite takes a plain function pointer).
LibType pendingLibType = LibType::Tuning;
uint8_t pendingLibFileId = 0;
char pendingLibName[NAME_FIELD_LEN];
void writePendingLibEntry() {
  char path[24];
  libEntryPath(pendingLibType, pendingLibFileId, path, sizeof(path));
  File f = LittleFS.open(path, "w");
  if (!f) {
    sendToLog("Error opening library file for writing.");
    return;
  }
  size_t payloadSize = libPayloadSizeOf(pendingLibType);
  LibEntryHeader header;
  memcpy(header.magic, "HX", 2);
  header.type = libTypeCharOf(pendingLibType);
  header.version = LIB_FILE_VERSION;
  header.payloadSize = payloadSize;
  uint32_t crc = crc32(reinterpret_cast<const uint8_t*>(pendingLibName), NAME_FIELD_LEN);
  crc = ~crc;
  for (size_t i = 0; i < payloadSize; i++) {
    crc ^= reinterpret_cast<const uint8_t*>(&libScratch)[i];
    for (int j = 0; j < 8; j++) {
      crc = (crc >> 1) ^ (0xEDB88320 & -(crc & 1));
    }
  }
  header.crc32 = ~crc;
  f.write(reinterpret_cast<uint8_t*>(&header), sizeof(header));
  f.write(reinterpret_cast<const uint8_t*>(pendingLibName), NAME_FIELD_LEN);
  f.write(reinterpret_cast<const uint8_t*>(&libScratch), payloadSize);
  f.close();
}

// Write libScratch as a named entry: overwrite an existing entry of
// the same name, otherwise take the next free file id. Returns false
// when the library is full.
bool commitLibraryEntry(LibType t, const char* name) {
  if (!fileSystemExists) return false;
  uint8_t typeIdx = static_cast<uint8_t>(t);
  int fileId = -1;
  for (uint8_t i = 0; i < libCount[typeIdx]; i++) {
    if (strncmp(libIndex[typeIdx][i].name, name, NAME_FIELD_LEN) == 0) {
      fileId = libIndex[typeIdx][i].fileId;  // overwrite by name
      break;
    }
  }
  if (fileId < 0) {
    bool used[LIB_MAX_ENTRIES] = { false };
    for (uint8_t i = 0; i < libCount[typeIdx]; i++) {
      used[libIndex[typeIdx][i].fileId] = true;
    }
    for (uint8_t id = 0; id < LIB_MAX_ENTRIES; id++) {
      if (!used[id]) {
        fileId = id;
        break;
      }
    }
  }
  if (fileId < 0) {
    sendToLog("Library is full.");
    return false;
  }
  pendingLibType = t;
  pendingLibFileId = static_cast<uint8_t>(fileId);
  memset(pendingLibName, 0, NAME_FIELD_LEN);
  strncpy(pendingLibName, name, NAME_FIELD_LEN - 1);
  flashSafeWrite(writePendingLibEntry);
  rebuildLibraryIndex(t);
  return true;
}

// Capture the relevant piece of the current state and save it under
// the given name.
bool saveLibraryEntry(LibType t, const char* name) {
  switch (t) {
    case LibType::Tuning: captureTuningRec(libScratch.tuning); break;
    case LibType::Layout: captureLayoutRec(libScratch.layout); break;
    case LibType::Scale: captureScaleRec(libScratch.scale); break;
    case LibType::Preset: capturePresetRec(libScratch.preset); break;
    default: captureColorRec(libScratch.colors); break;
  }
  return commitLibraryEntry(t, name);
}

void deletePendingLibEntry() {
  char path[24];
  libEntryPath(pendingLibType, pendingLibFileId, path, sizeof(path));
  LittleFS.remove(path);
}
bool deleteLibraryEntry(LibType t, uint8_t index) {
  if (index >= libraryCount(t)) return false;
  pendingLibType = t;
  pendingLibFileId = libIndex[static_cast<uint8_t>(t)][index].fileId;
  flashSafeWrite(deletePendingLibEntry);
  rebuildLibraryIndex(t);
  return true;
}

void applyDefaultSynthPresets() {
  for (SynthPresetSlot& preset : synthPresets) {
    preset = SynthPresetSlot{};
  }
}

uint8_t currentSynthPresetValue(SettingKey key) {
  switch (key) {
    case SettingKey::PlaybackMode: return playbackMode;
    case SettingKey::Waveform: return currWave;
    case SettingKey::SynthDrive: return synthDrive;
    case SettingKey::SynthModTarget: return synthModTarget;
    case SettingKey::SynthModAmount: return synthModAmount;
    case SettingKey::SynthVibratoSpeed: return synthVibratoSpeed;
    case SettingKey::ArpeggiatorDivision: return arpeggiatorDivision;
    case SettingKey::SynthBPM: return synthBPM;
    case SettingKey::EnvelopeAttackIndex: return envelopeAttackIndex;
    case SettingKey::EnvelopeHoldIndex: return envelopeHoldIndex;
    case SettingKey::EnvelopeDecayIndex: return envelopeDecayIndex;
    case SettingKey::EnvelopeSustainLevel: return envelopeSustainLevel;
    case SettingKey::EnvelopeReleaseIndex: return envelopeReleaseIndex;
    case SettingKey::EffectEnvelopeTarget: return effectEnvelopeTarget[0];
    case SettingKey::EffectEnvelopeAmount: return effectEnvelopeAmount[0];
    case SettingKey::EffectEnvelopeAttackIndex: return effectEnvelopeAttackIndex[0];
    case SettingKey::EffectEnvelopeHoldIndex: return effectEnvelopeHoldIndex[0];
    case SettingKey::EffectEnvelopeDecayIndex: return effectEnvelopeDecayIndex[0];
    case SettingKey::EffectEnvelopeSustainLevel: return effectEnvelopeSustainLevel[0];
    case SettingKey::EffectEnvelopeReleaseIndex: return effectEnvelopeReleaseIndex[0];
    case SettingKey::EffectEnvelope2Target: return effectEnvelopeTarget[1];
    case SettingKey::EffectEnvelope2Amount: return effectEnvelopeAmount[1];
    case SettingKey::EffectEnvelope2AttackIndex: return effectEnvelopeAttackIndex[1];
    case SettingKey::EffectEnvelope2HoldIndex: return effectEnvelopeHoldIndex[1];
    case SettingKey::EffectEnvelope2DecayIndex: return effectEnvelopeDecayIndex[1];
    case SettingKey::EffectEnvelope2SustainLevel: return effectEnvelopeSustainLevel[1];
    case SettingKey::EffectEnvelope2ReleaseIndex: return effectEnvelopeReleaseIndex[1];
    default:
      return settingValue(key);
  }
}

void captureCurrentSynthPreset(SynthPresetSlot& preset) {
  preset.valid = 1;
  for (size_t i = 0; i < synthPresetKeys.size(); ++i) {
    preset.values[i] = currentSynthPresetValue(synthPresetKeys[i]);
  }
}

void save_synth_presets() {
  if (!fileSystemExists) {
    sendToLog("File system not available.");
    return;
  }
  File f = LittleFS.open("/synth_presets.dat", "w");
  if (!f) {
    sendToLog("Error: Unable to open /synth_presets.dat for writing.");
    return;
  }
  SynthPresetFileHeader header;
  header.magic[0] = 'S'; header.magic[1] = 'Y'; header.magic[2] = 'P';
  header.version = SYNTH_PRESET_FILE_VERSION;
  header.crc32 = crc32(reinterpret_cast<const uint8_t*>(synthPresets.data()), sizeof(SynthPresetSlot) * synthPresets.size());
  f.write(reinterpret_cast<uint8_t*>(&header), sizeof(SynthPresetFileHeader));
  f.write(reinterpret_cast<uint8_t*>(synthPresets.data()), sizeof(SynthPresetSlot) * synthPresets.size());
  f.close();
  sendToLog("Synth presets saved.");
}

void load_synth_presets() {
  applyDefaultSynthPresets();
  if (!fileSystemExists) {
    sendToLog("File system not available. Using empty synth presets.");
    return;
  }
  File f = LittleFS.open("/synth_presets.dat", "r");
  if (!f) {
    sendToLog("Synth preset file not found. Starting with empty preset slots.");
    return;
  }
  SynthPresetFileHeader header;
  if (f.readBytes(reinterpret_cast<char*>(&header), sizeof(SynthPresetFileHeader)) != sizeof(SynthPresetFileHeader)) {
    sendToLog("Error: Failed to read synth preset header.");
    f.close();
    applyDefaultSynthPresets();
    return;
  }
  if (strncmp(header.magic, "SYP", 3) != 0 || header.version == 0 || header.version > SYNTH_PRESET_FILE_VERSION) {
    sendToLog("Invalid synth preset file. Starting with empty preset slots.");
    f.close();
    applyDefaultSynthPresets();
    return;
  }
  size_t presetDataSize = sizeof(SynthPresetSlot) * synthPresets.size();
  size_t bytesRead = f.read(reinterpret_cast<uint8_t*>(synthPresets.data()), presetDataSize);
  f.close();
  if (bytesRead != presetDataSize) {
    sendToLog("Warning: Synth preset data incomplete. Starting with empty preset slots.");
    applyDefaultSynthPresets();
    return;
  }
  uint32_t computed = crc32(reinterpret_cast<const uint8_t*>(synthPresets.data()), presetDataSize);
  if (computed != header.crc32) {
    sendToLog("Synth preset CRC32 mismatch. Starting with empty preset slots.");
    applyDefaultSynthPresets();
    return;
  }
  if (header.version < SYNTH_PRESET_FILE_VERSION) {
    for (SynthPresetSlot& preset : synthPresets) {
      if (header.version < 2) {
        remapLegacySynthPresetEnvelopeTimes(preset);
      }
      if (header.version < 3) {
        remapLegacySynthPresetVibratoSpeed(preset);
      }
    }
    sendToLog("Synth presets migrated from version " + std::to_string(header.version) + " to version " + std::to_string(SYNTH_PRESET_FILE_VERSION) + ".");
    save_synth_presets();
    return;
  }
  sendToLog("Synth presets loaded successfully.");
}

void applySynthPresetToSettings(const SynthPresetSlot& preset) {
  for (size_t i = 0; i < synthPresetKeys.size(); ++i) {
    settings[static_cast<uint8_t>(synthPresetKeys[i])] = preset.values[i];
  }
}

// Wrapper that mutes audio before writing to flash and unmutes afterward.
// On the RP2040 flash writes disable ALL interrupts on BOTH cores, which
// starves the audio ISR.  Muting first ensures a brief silence instead of
// an audible glitch when interrupts resume.
void flashSafeWrite(void (*writeOperation)()) {
  flashWriteInProgress.store(true, std::memory_order_release);
  // Allow a few ISR cycles (~0.5 ms) to output silence before the flash
  // write freezes the timer, so the transition is a clean fade-to-silence
  // rather than a mid-sample cut.
  delayMicroseconds(500);
  writeOperation();
  flashWriteInProgress.store(false, std::memory_order_release);
}

void flashSafeSaveSynthPresets() {
  flashSafeWrite(save_synth_presets);
}

void saveSynthPresetToSlot(uint8_t presetIndex) {
  if (presetIndex >= SYNTH_PRESET_COUNT) {
    return;
  }
  captureCurrentSynthPreset(synthPresets[presetIndex]);
  flashSafeSaveSynthPresets();
  sendToLog("Saved synth preset " + std::to_string(presetIndex + 1));
}

void loadSynthPresetFromSlot(uint8_t presetIndex) {
  if (presetIndex >= SYNTH_PRESET_COUNT) {
    return;
  }
  if (!synthPresets[presetIndex].valid) {
    sendToLog("Synth preset " + std::to_string(presetIndex + 1) + " is empty.");
    return;
  }
  applySynthPresetToSettings(synthPresets[presetIndex]);
  markSettingsDirty();
  syncSettingsToRuntime();
  sendToLog("Loaded synth preset " + std::to_string(presetIndex + 1));
}

// Restore all settings to the factory defaults. User libraries and
// synth presets are left untouched.
void restore_default_settings() {
  applyFactoryDefaultsToSettings();
  sendToLog("Default settings restored.");
  for (uint8_t slot = 0; slot < PROFILE_COUNT; ++slot) {
    writeProfileSlot(slot);
  }
}

// --------------------------------------------------------
// Auto-Save Debouncing Implementation
// --------------------------------------------------------
// When a menu item changes a setting, mark the settings as "dirty" and record the time.
// In the main loop, check if a change has occurred and if enough time (debounceDelay)
// has passed before calling save_settings().

bool settingsDirty = false;
unsigned long lastSettingsChangeTime = 0;
constexpr unsigned long debounceDelay = 10000;  // 10 second delay

void markSettingsDirty() {
  settingsDirty = true;
  lastSettingsChangeTime = millis();
}

bool autoSave = settingEnabled(SettingKey::AutoSave);
// Call this in your main loop to autosave if changes have stabilized.
void checkAndAutoSave() {
  if (!autoSave || !settingsDirty) {
    return;
  }
  if (millis() - lastSettingsChangeTime <= debounceDelay) {
    return;
  }
  // Never flash-write mid-performance: the write mutes the synth and
  // stalls both cores briefly. Wait until no keys are held and no
  // synth voice is still sounding (including release tails).
  if (!pressedKeyIDs.empty()) {
    return;
  }
  for (byte i = 0; i < POLYPHONY_LIMIT; i++) {
    if (channelInUse[i].load(std::memory_order_relaxed)) {
      return;
    }
  }
  // Auto-save always snapshots the current state into slot 0 before writing to disk.
  sendToLog("Auto-save: writing profile slot 0.");
  copyCurrentSettingsToProfile(DEFAULT_PROFILE_INDEX);
  captureMusicalState(profileRecords[DEFAULT_PROFILE_INDEX]);
  writeProfileSlot(DEFAULT_PROFILE_INDEX);
  settingsDirty = false;
  sendToLog("Auto-save: complete.");
}

void copyCurrentSettingsToProfile(uint8_t profileIndex) {
  if (profileIndex >= PROFILE_COUNT) {
    return;
  }
  // When profileIndex matches the active profile we are already editing its backing array.
  if (profileIndex != activeProfileIndex) {
    memcpy(profileRecords[profileIndex].byteSettings, settings, NUM_SETTINGS);
  }
}

void saveProfileToSlot(uint8_t profileIndex) {
  if (profileIndex >= PROFILE_COUNT) {
    return;
  }
  copyCurrentSettingsToProfile(profileIndex);
  captureMusicalState(profileRecords[profileIndex]);
  profileRecords[profileIndex].slotUsed = 1;
  writeProfileSlot(profileIndex);
  if (profileIndex == activeProfileIndex) {
    settingsDirty = false;
  }
  sendToLog("Saved profile " + std::to_string(profileIndex + 1));
}

void setActiveProfile(uint8_t profileIndex) {
  if (profileIndex >= PROFILE_COUNT) {
    return;
  }
  if (profileIndex == activeProfileIndex) {
    settingsDirty = false;
    return;
  }
  clearLoadedPreset();
  // Switching profiles swaps the backing array that the runtime reads
  // from; syncSettingsToRuntime() then applies the record's musical state.
  activeProfileIndex = profileIndex;
  settings = profileRecords[activeProfileIndex].byteSettings;
  settingsDirty = false;
  syncSettingsToRuntime();
  sendToLog("Loaded profile " + std::to_string(profileIndex + 1));
}

// @menu
/*
    This section of the code handles the
    dot matrix screen and, most importantly,
    the menu system display and controls.

    The following library is used: documentation
    is also available here.
      https://github.com/Spirik/GEM
  */
#define GEM_DISABLE_GLCD  // this line is needed to get the B&W display to work
/*
    The GEM menu library accepts initialization
    values to set the width of various components
    of the menu display, as below.
  */
#define MENU_ITEM_HEIGHT 10
#define MENU_PAGE_SCREEN_TOP_OFFSET 10
#define MENU_VALUES_LEFT_OFFSET 78
#define CONTRAST_AWAKE 63
#define CONTRAST_SCREENSAVER 1
// Create an instance of the U8g2 graphics library.
U8G2_SH1107_SEEED_128X128_F_HW_I2C u8g2(U8G2_R2, /* reset=*/U8X8_PIN_NONE);
// Create menu object of class GEM_u8g2. Supply its constructor with reference to u8g2 object we created earlier
GEM_u8g2 menu(
  u8g2, GEM_POINTER_ROW, GEM_ITEMS_COUNT_AUTO,
  MENU_ITEM_HEIGHT, MENU_PAGE_SCREEN_TOP_OFFSET, MENU_VALUES_LEFT_OFFSET);
bool screenSaverOn = 0;
bool audioMenuItemInserted = false;
uint64_t screenTime = 0;                         // GFX timer to count if screensaver should go on
const uint64_t screenSaverTimeout = (1u << 25);  // 2^25 microseconds ~ 33 seconds

bool setNoteOverlayTemporaryWake(bool enabled) {
  noteOverlayTemporaryWake = enabled;
  if (enabled) {
    noteOverlayWokeDisplayFromSleep = screenSaverOn;
    if (screenSaverOn) {
      screenSaverOn = 0;
      u8g2.setContrast(CONTRAST_AWAKE);
    }
    return false;
  }

  bool returnedToSleep = noteOverlayWokeDisplayFromSleep && screenTime > screenSaverTimeout;
  if (returnedToSleep && !screenSaverOn) {
    screenSaverOn = 1;
    u8g2.setContrast(CONTRAST_SCREENSAVER);
    u8g2.clear();
  }
  noteOverlayWokeDisplayFromSleep = false;
  return returnedToSleep;
}

void clearDisplayedNotes(int16_t* notes) {
  for (byte i = 0; i < DISPLAYED_NOTES_MAX; i++) {
    notes[i] = DISPLAYED_NOTE_UNUSED;
  }
}

void copyDisplayedNotes(int16_t* destination, const int16_t* source) {
  for (byte i = 0; i < DISPLAYED_NOTES_MAX; i++) {
    destination[i] = source[i];
  }
}

byte insertDisplayedNoteSorted(int16_t* notes, byte count, int16_t displayedPitch) {
  for (byte i = 0; i < count; i++) {
    if (notes[i] == displayedPitch) {
      return count;
    }
  }

  byte insertAt = 0;
  while (insertAt < count && notes[insertAt] < displayedPitch) {
    insertAt++;
  }

  if (count < DISPLAYED_NOTES_MAX) {
    for (byte i = count; i > insertAt; i--) {
      notes[i] = notes[i - 1];
    }
    notes[insertAt] = displayedPitch;
    return count + 1;
  }

  if (insertAt < DISPLAYED_NOTES_MAX) {
    for (byte i = DISPLAYED_NOTES_MAX - 1; i > insertAt; i--) {
      notes[i] = notes[i - 1];
    }
    notes[insertAt] = displayedPitch;
  }

  return count;
}

byte rebuildDisplayedNotes(int16_t* notes) {
  clearDisplayedNotes(notes);
  byte out = 0;
  for (byte i = 0; i < LED_COUNT; i++) {
    if (h[i].isCmd || h[i].MIDIch == 0) {
      continue;
    }

    int16_t displayedPitch = h[i].stepsFromRoot + performState.transposeSteps;
    out = insertDisplayedNoteSorted(notes, out, displayedPitch);
  }
  return out;
}

byte displayedNoteCount(const int16_t* notes) {
  byte count = 0;
  for (byte i = 0; i < DISPLAYED_NOTES_MAX; i++) {
    if (notes[i] != DISPLAYED_NOTE_UNUSED) {
      count++;
    }
  }
  return count;
}

bool displayedNotesEqual(const int16_t* first, const int16_t* second) {
  for (byte i = 0; i < DISPLAYED_NOTES_MAX; i++) {
    if (first[i] != second[i]) {
      return false;
    }
  }
  return true;
}

uint16_t pitchClassMaskRelativeToRoot(uint16_t pitchClassMask, byte rootPitchClass) {
  uint16_t relativeMask = 0;
  for (byte pitchClass = 0; pitchClass < 12; pitchClass++) {
    if (pitchClassMask & chordIntervalBit(pitchClass)) {
      relativeMask |= chordIntervalBit(positiveMod(pitchClass - rootPitchClass, 12));
    }
  }
  return relativeMask;
}

const char* matchedChordSuffix(uint16_t pitchClassMask, byte rootPitchClass) {
  uint16_t relativeMask = pitchClassMaskRelativeToRoot(pitchClassMask, rootPitchClass);
  for (byte i = 0; i < CHORD_PATTERN_COUNT; i++) {
    if (chordPatterns[i].intervals == relativeMask) {
      return chordPatterns[i].suffix;
    }
  }
  return nullptr;
}

bool writeChordName(uint16_t pitchClassMask, byte rootPitchClass, byte bassPitchClass, char* chordText, size_t chordTextSize) {
  const char* suffix = matchedChordSuffix(pitchClassMask, rootPitchClass);
  if (suffix == nullptr) {
    return false;
  }

  const char* rootName = chromaticNames[rootPitchClass];
  if (bassPitchClass == rootPitchClass) {
    snprintf(chordText, chordTextSize, "%s%s", rootName, suffix);
  } else {
    snprintf(chordText, chordTextSize, "%s%s/%s", rootName, suffix, chromaticNames[bassPitchClass]);
  }
  return true;
}

bool buildDisplayedChordName(const int16_t* notes, byte count, char* chordText, size_t chordTextSize) {
  // chord naming needs standard 12 EDO note identities
  if (tuningState.factoryIndex != TUNING_12EDO || chordTextSize == 0) {
    return false;
  }
  // displayed pitches are root-relative; shift by the root's MIDI note
  // so the pitch classes stay correct for any root frequency
  int rootMidi = lround(freqToMIDI(performState.rootFrequencyHz));

  chordText[0] = '\0';
  uint16_t pitchClassMask = 0;
  byte pitchClassOrder[12];
  byte pitchClassCount = 0;
  byte bassPitchClass = 0;
  bool hasBass = false;

  for (byte i = 0; i < count; i++) {
    if (notes[i] == DISPLAYED_NOTE_UNUSED) {
      continue;
    }

    byte pitchClass = positiveMod(notes[i] + rootMidi, 12);
    if (!hasBass) {
      bassPitchClass = pitchClass;
      hasBass = true;
    }

    uint16_t bit = chordIntervalBit(pitchClass);
    if (!(pitchClassMask & bit)) {
      pitchClassMask |= bit;
      pitchClassOrder[pitchClassCount++] = pitchClass;
    }
  }

  if (pitchClassCount < 3) {
    return false;
  }

  if (writeChordName(pitchClassMask, bassPitchClass, bassPitchClass, chordText, chordTextSize)) {
    return true;
  }

  for (byte i = 0; i < pitchClassCount; i++) {
    if (pitchClassOrder[i] != bassPitchClass &&
        writeChordName(pitchClassMask, pitchClassOrder[i], bassPitchClass, chordText, chordTextSize)) {
      return true;
    }
  }

  return false;
}

void onToggleDisplayPlayedNotes() {
  if (!displayPlayedNotes && noteOverlayVisible) {
    noteOverlayVisible = false;
    noteOverlayDirty = false;
    bool returnedToSleep = setNoteOverlayTemporaryWake(false);
    noteOverlayHoldUntil = 0;
    noteOverlayReleaseGraceUntil = 0;
    clearDisplayedNotes(displayedNotes);
    if (!returnedToSleep) {
      menu.drawMenu();
    }
  } else if (displayPlayedNotes) {
    noteOverlayDirty = true;
  }
}

// @modal
/*
    Modal full-screen editors (name editor, numeric/interval entry,
    root-key capture). GEM has no context-takeover we can rely on, so
    modals are main-loop screens like the played-notes overlay:
    dealWithRotary() feeds them input instead of the menu while one
    is active, drawModalScreen() paints from loop(), and closing a
    modal hands the display back with menu.drawMenu(). The 2-second
    panic hold keeps working inside every modal (it is checked before
    modal input), so modals never use long-press gestures.
  */
enum class ModalKind : uint8_t { None,
                                 NameEditor,
                                 KeyCapture };
ModalKind activeModal = ModalKind::None;
bool modalDirty = false;
constexpr byte MODAL_UP = 0;
constexpr byte MODAL_DOWN = 1;
constexpr byte MODAL_OK = 2;

void modalClose();  // defined after the editors

/*
    Name editor: NAME_MAX character cells plus [OK] and [CANCEL]
    slots. Passive mode scrolls the cursor across cells; clicking a
    cell enters wheel mode where turning cycles the character set and
    clicking commits and advances. The set is ASCII 32..126 reordered
    as capitals A-Z, lowercase z-a, then the remaining symbols in
    ascending order.
  */
char nameCharset[96];
byte nameCharsetLen = 0;
void buildNameCharset() {
  byte n = 0;
  for (char c = 'A'; c <= 'Z'; c++) nameCharset[n++] = c;
  for (char c = 'z'; c >= 'a'; c--) nameCharset[n++] = c;
  for (char c = 32; c < 'A'; c++) nameCharset[n++] = c;              // space .. @
  for (char c = '['; c < 'a'; c++) nameCharset[n++] = c;             // [ .. `
  for (char c = '{'; c <= '~'; c++) nameCharset[n++] = c;            // { .. ~
  nameCharsetLen = n;                                                // 95 characters
}
int8_t nameCharsetIndexOf(char c) {
  for (byte i = 0; i < nameCharsetLen; i++) {
    if (nameCharset[i] == c) return i;
  }
  return -1;
}

char nameBuf[NAME_MAX + 1];
byte nameCursor = 0;         // 0..NAME_MAX-1 cells, NAME_MAX = [OK], NAME_MAX+1 = [CANCEL]
bool nameEditingChar = false;
byte nameCharIdx = 0;
char nameTitle[22];
void (*nameOnDone)(bool accepted, const char* name) = nullptr;

void openNameEditor(const char* title, const char* initial, void (*onDone)(bool, const char*)) {
  if (nameCharsetLen == 0) buildNameCharset();
  snprintf(nameTitle, sizeof(nameTitle), "%s", title);
  memset(nameBuf, ' ', NAME_MAX);
  nameBuf[NAME_MAX] = '\0';
  if (initial != nullptr) {
    for (byte i = 0; i < NAME_MAX && initial[i] != '\0'; i++) {
      if (initial[i] >= 32 && initial[i] <= 126) nameBuf[i] = initial[i];
    }
  }
  nameCursor = 0;
  nameEditingChar = false;
  nameOnDone = onDone;
  activeModal = ModalKind::NameEditor;
  modalDirty = true;
}

void nameEditorHandleKey(byte key) {
  const byte slotCount = NAME_MAX + 2;  // cells + [OK] + [CANCEL]
  if (nameEditingChar) {
    if (key == MODAL_OK) {  // commit character, advance for fast entry
      nameEditingChar = false;
      if (nameCursor < NAME_MAX - 1) nameCursor++;
    } else {
      int step = (key == MODAL_UP) ? 1 : -1;
      nameCharIdx = (byte)((nameCharIdx + nameCharsetLen + step) % nameCharsetLen);
      nameBuf[nameCursor] = nameCharset[nameCharIdx];
    }
  } else {
    if (key == MODAL_OK) {
      if (nameCursor < NAME_MAX) {  // enter wheel mode on this cell
        int8_t idx = nameCharsetIndexOf(nameBuf[nameCursor]);
        nameCharIdx = (idx >= 0) ? idx : 0;
        nameBuf[nameCursor] = nameCharset[nameCharIdx];
        nameEditingChar = true;
      } else {
        bool accepted = (nameCursor == NAME_MAX);  // [OK] vs [CANCEL]
        // trim trailing spaces
        for (int i = NAME_MAX - 1; i >= 0 && nameBuf[i] == ' '; i--) nameBuf[i] = '\0';
        void (*cb)(bool, const char*) = nameOnDone;
        modalClose();
        if (cb != nullptr) cb(accepted, nameBuf);
        return;
      }
    } else {
      int step = (key == MODAL_UP) ? 1 : -1;
      nameCursor = (byte)((nameCursor + slotCount + step) % slotCount);
    }
  }
  modalDirty = true;
}

/*
    Modal screens draw in GEM's visual language so they read as part
    of the menu system: title bar in the small GEM font at (5,0),
    content in the GEM item font on MENU_ITEM_HEIGHT rows, selection
    shown as the same XOR boxes GEM uses for its pointer (full-width
    row) and edit cursor (one character cell).
  */
void drawModalTitleBar(const char* title) {
  u8g2.setFontPosTop();
  u8g2.setFont(u8g2_font_tom_thumb_4x6_tr);  // GEM_FONT_SMALL
  u8g2.setCursor(5, 0);
  u8g2.print(title);
  u8g2.setFont(u8g2_font_6x12_tr);  // GEM_FONT_BIG
}
int modalRowY(byte row) {  // top of a GEM-style item row
  return MENU_PAGE_SCREEN_TOP_OFFSET + row * MENU_ITEM_HEIGHT;
}
void drawModalRowPointer(byte row) {  // GEM's full-width XOR row box
  u8g2.setDrawColor(2);
  u8g2.drawBox(0, modalRowY(row) - 1, u8g2.getDisplayWidth() - 2, MENU_ITEM_HEIGHT + 1);
  u8g2.setDrawColor(1);
}
void drawModalCellCursor(int x, int y) {  // GEM's one-character XOR edit cursor
  u8g2.setDrawColor(2);
  u8g2.drawBox(x - 1, y - 1, 7, MENU_ITEM_HEIGHT + 1);
  u8g2.setDrawColor(1);
}

void drawNameEditor() {
  u8g2.clearBuffer();
  drawModalTitleBar(nameTitle);
  // character cells on one item row, GEM character pitch (6 px)
  const int cellW = 6;
  const int baseX = 5;
  const int cellRow = 2;
  const int cellY = modalRowY(cellRow) + 1;
  for (byte i = 0; i < NAME_MAX; i++) {
    int x = baseX + i * cellW;
    char cell[2] = { nameBuf[i], '\0' };
    u8g2.drawStr(x, cellY, cell);
    if (i == nameCursor) {
      if (nameEditingChar) {
        drawModalCellCursor(x, cellY);  // wheel mode: GEM edit cursor
      } else {
        u8g2.drawHLine(x, cellY + MENU_ITEM_HEIGHT - 1, cellW);  // passive underline
      }
    }
  }
  // OK / CANCEL as GEM-style item rows
  const byte okRow = 5;
  const byte cancelRow = 6;
  u8g2.drawStr(5, modalRowY(okRow) + 1, "OK");
  u8g2.drawStr(5, modalRowY(cancelRow) + 1, "CANCEL");
  if (nameCursor == NAME_MAX) drawModalRowPointer(okRow);
  if (nameCursor == NAME_MAX + 1) drawModalRowPointer(cancelRow);
  // hint line in the small GEM font
  u8g2.setFont(u8g2_font_tom_thumb_4x6_tr);
  u8g2.drawStr(5, 121, nameEditingChar ? "turn: character  click: set" : "turn: move  click: edit");
  // note: GEM runs u8g2 in font-position-top mode permanently; leave it that way
  u8g2.sendBuffer();
}

/*
    Root-key capture: while active, hex presses are swallowed (no
    MIDI or synth output). Pressing a note hex sets the candidate;
    pressing a command hex cancels; turning the knob moves the
    candidate; clicking commits. The candidate blinks white on the
    board (see lightUpLEDs()).
  */
int16_t keyCaptureCandidate = -1;
void (*keyCaptureOnDone)(bool accepted, byte hexIndex) = nullptr;

void openKeyCapture(void (*onDone)(bool, byte)) {
  keyCaptureCandidate = performState.rootHex;
  keyCaptureOnDone = onDone;
  activeModal = ModalKind::KeyCapture;
  modalDirty = true;
}

void keyCaptureFinish(bool accepted) {
  void (*cb)(bool, byte) = keyCaptureOnDone;
  byte hexIndex = (keyCaptureCandidate >= 0) ? (byte)keyCaptureCandidate : performState.rootHex;
  modalClose();
  lightUpLEDs();  // drop the capture overlay immediately
  if (cb != nullptr) cb(accepted, hexIndex);
}

// Called from readHexes() while capture mode is active.
void keyCaptureButtonEvent(byte hexIndex, bool isPress) {
  if (!isPress) return;
  if (h[hexIndex].isCmd) {  // side command button = cancel
    keyCaptureFinish(false);
    return;
  }
  keyCaptureCandidate = hexIndex;
  modalDirty = true;
}

void keyCaptureHandleKey(byte key) {
  if (key == MODAL_OK) {
    keyCaptureFinish(true);
    return;
  }
  int step = (key == MODAL_UP) ? 1 : -1;
  int16_t candidate = keyCaptureCandidate;
  for (int tries = 0; tries < LED_COUNT; tries++) {  // skip command hexes
    candidate = (int16_t)((candidate + LED_COUNT + step) % LED_COUNT);
    if (!h[candidate].isCmd) break;
  }
  keyCaptureCandidate = candidate;
  modalDirty = true;
}

void drawKeyCapture() {
  u8g2.clearBuffer();
  drawModalTitleBar("Set Root Key");
  // one GEM-style item row: label left, value in the values column,
  // with GEM's edit-mode XOR box over the value being adjusted
  const byte hexRow = 1;
  int y = modalRowY(hexRow) + 1;
  char value[8];
  snprintf(value, sizeof(value), "%d", (int)keyCaptureCandidate);
  u8g2.drawStr(5, y, "Root Key");
  u8g2.drawStr(MENU_VALUES_LEFT_OFFSET, y, value);
  u8g2.setDrawColor(2);
  u8g2.drawBox(MENU_VALUES_LEFT_OFFSET - 1, modalRowY(hexRow) - 1,
               u8g2.getDisplayWidth() - MENU_VALUES_LEFT_OFFSET - 1, MENU_ITEM_HEIGHT + 1);
  u8g2.setDrawColor(1);
  u8g2.drawStr(5, modalRowY(3) + 1, "Press a key, or");
  u8g2.drawStr(5, modalRowY(4) + 1, "turn the knob.");
  u8g2.setFont(u8g2_font_tom_thumb_4x6_tr);
  u8g2.drawStr(5, 121, "click: OK  side button: cancel");
  u8g2.sendBuffer();
}

// ---- dispatcher ----
void modalHandleKey(byte key) {
  switch (activeModal) {
    case ModalKind::NameEditor: nameEditorHandleKey(key); break;
    case ModalKind::KeyCapture: keyCaptureHandleKey(key); break;
    default: break;
  }
}

void drawModalScreen() {
  if (activeModal == ModalKind::None || !modalDirty || screenSaverOn) {
    return;
  }
  modalDirty = false;
  switch (activeModal) {
    case ModalKind::NameEditor: drawNameEditor(); break;
    case ModalKind::KeyCapture: drawKeyCapture(); break;
    default: break;
  }
}

void modalClose() {
  activeModal = ModalKind::None;
  modalDirty = false;
  menu.drawMenu();  // hand the display back to GEM
}

// Accessors for code defined earlier in the file (auto-prototyped).
bool modalIsActive() {
  return activeModal != ModalKind::None;
}
bool keyCaptureOverlayActive() {
  return activeModal == ModalKind::KeyCapture;
}
int16_t keyCaptureOverlayHex() {
  return keyCaptureCandidate;
}

void drawPlayedNotesOverlay() {
  if (!displayPlayedNotes) {
    return;
  }
  if (activeModal != ModalKind::None) {
    return;  // never paint over an open modal
  }

  if (screenSaverOn && !noteOverlayTemporaryWake) {
    return;
  }

  int16_t activeDisplayedNotes[DISPLAYED_NOTES_MAX];
  byte activeCount = rebuildDisplayedNotes(activeDisplayedNotes);
  byte countBefore = displayedNoteCount(displayedNotes);
  bool snapshotChanged = false;

  if (activeCount > 0) {
    bool notesChanged = !displayedNotesEqual(displayedNotes, activeDisplayedNotes);
    bool shouldDelayChordShrink = notesChanged &&
                                  activeCount < countBefore &&
                                  countBefore > 0 &&
                                  runTime <= noteOverlayReleaseGraceUntil;

    if (!shouldDelayChordShrink && notesChanged) {
      copyDisplayedNotes(displayedNotes, activeDisplayedNotes);
      snapshotChanged = true;
    }

    noteOverlayHoldUntil = runTime + DISPLAYED_NOTES_HOLD_MICROS;
    if (!shouldDelayChordShrink) {
      noteOverlayReleaseGraceUntil = 0;
    }
  }

  byte count = displayedNoteCount(displayedNotes);

  if (activeCount == 0 && (count == 0 || runTime > noteOverlayHoldUntil)) {
    bool returnedToSleep = setNoteOverlayTemporaryWake(false);
    noteOverlayHoldUntil = 0;
    noteOverlayReleaseGraceUntil = 0;
    clearDisplayedNotes(displayedNotes);
    if (noteOverlayVisible) {
      noteOverlayVisible = false;
      noteOverlayDirty = false;
      if (!returnedToSleep) {
        menu.drawMenu();
      }
    }
    return;
  }

  if (!noteOverlayDirty && noteOverlayVisible && !snapshotChanged) {
    return;
  }

  noteOverlayVisible = true;
  noteOverlayDirty = false;

  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x13_tf);
  u8g2.drawStr(8, 16, "Now Playing");

  for (byte i = 0; i < count; i++) {
    int16_t displayedPitch = displayedNotes[i];
    char noteText[12];

    if (tuningState.factoryIndex == TUNING_12EDO) {
      int midiNote = displayedPitch + lround(freqToMIDI(performState.rootFrequencyHz));
      const char* label = chromaticNames[positiveMod(midiNote, 12)];
      int octave = (midiNote / 12) - 1;
      snprintf(noteText, sizeof(noteText), "%s%d", label, octave);
    } else {  // other tunings display as degree.octave relative to the root
      int cycleLength = tuningState.degrees;
      int step = positiveMod(displayedPitch, cycleLength);
      int octave = ((displayedPitch - step) / cycleLength) + 4;
      snprintf(noteText, sizeof(noteText), "%d.%d", step, octave);
    }

    byte col = i % 3;
    byte row = i / 3;
    int x = PLAYED_NOTE_COLUMN_X[col];
    int y = 34 + (row * 26);

    u8g2.setFont(u8g2_font_logisoso16_tf);
    u8g2.drawStr(x, y, noteText);
  }

  char chordText[CHORD_NAME_MAX];
  if (buildDisplayedChordName(displayedNotes, count, chordText, sizeof(chordText))) {
    u8g2.setFont(u8g2_font_logisoso16_tf);
    int chordWidth = u8g2.getStrWidth(chordText);
    if (chordWidth > u8g2.getDisplayWidth()) {
      u8g2.setFont(u8g2_font_6x13_tf);
      chordWidth = u8g2.getStrWidth(chordText);
    }

    int chordX = (u8g2.getDisplayWidth() - chordWidth) / 2;
    if (chordX < 0) {
      chordX = 0;
    }
    u8g2.drawStr(chordX, PLAYED_CHORD_Y, chordText);
  }

  u8g2.sendBuffer();
}

/*
    Create menu page object of class GEMPage.
    Menu page holds menu items (GEMItem) and represents menu level.
    Menu can have multiple menu pages (linked to each other) with multiple menu items each.

    GEMPage constructor creates each page with the associated label.
    GEMItem constructor can create many different sorts of menu items.
    The items here are navigation links.
    The first parameter is the item label.
    The second parameter is the destination page when that item is selected.
  */
GEMPage menuPageMain("HexBoard MIDI Controller");
// Layouts tree: the top page shows the current state, the combined
// Gral editor, preset save/delete/recall, and the root controls; the
// detail pages (Tuning / Layout / Color) live under More...; Scales
// gains a Create branch of its own.
GEMPage menuPageLayoutCreator("Layouts", menuPageMain);
GEMItem menuGotoLayoutCreator("Layouts", menuPageLayoutCreator);
GEMPage menuPageGralCombo("Gral", menuPageLayoutCreator);
GEMItem menuGotoGralCombo("Gral", menuPageGralCombo);
GEMPage menuPageTuning("Tuning", menuPageLayoutCreator);
GEMItem menuGotoTuning("Tuning", menuPageTuning);
GEMPage menuPageRootFreq("Root Frequency", menuPageLayoutCreator);
// The manual-steps layout page. Titled "Steps": its Across/Dn-Left
// spinners sit directly on it (no extra sub-page), alongside the layout
// presets, Save As, and mirror/rotate. (Variable keeps the Layout name.)
GEMPage menuPageLayout("Steps", menuPageLayoutCreator);
GEMItem menuGotoLayout("Steps", menuPageLayout);
GEMPage menuPageLCColor("Color", menuPageLayoutCreator);
GEMItem menuGotoLCColor("Color", menuPageLCColor);
GEMPage menuPageColorDegrees("Degrees", menuPageLCColor);
GEMItem menuGotoColorDegrees("Degrees", menuPageColorDegrees);
GEMPage menuPageColorEdit("Edit Color", menuPageColorDegrees);
GEMPage menuPageScales("Scales", menuPageMain);
GEMItem menuGotoScales("Scales", menuPageScales);
GEMPage menuPageScaleCreate("Create", menuPageScales);
GEMItem menuGotoScaleCreate("Create", menuPageScaleCreate);
GEMPage menuPageScaleDegrees("Degrees", menuPageScaleCreate);
GEMItem menuGotoScaleDegrees("Degrees", menuPageScaleDegrees);
GEMPage menuPageScaleGral("Gral", menuPageScaleCreate);
GEMItem menuGotoScaleGral("Gral", menuPageScaleGral);
// Global LED settings stay top-level (performance controls); the
// per-degree palette editing lives in Layouts > More > Color.
GEMPage menuPageColors("Colors & LEDs", menuPageMain);
GEMItem menuGotoColors("Colors & LEDs", menuPageColors);
GEMPage menuPageSynth("Synth Options", menuPageMain);
GEMItem menuGotoSynth("Synth Options", menuPageSynth);
GEMPage menuPageSynthFx1("FX Env 1", menuPageSynth);
GEMItem menuGotoSynthFx1("FX Env 1", menuPageSynthFx1);
GEMPage menuPageSynthFx2("FX Env 2", menuPageSynth);
GEMItem menuGotoSynthFx2("FX Env 2", menuPageSynthFx2);
GEMPage menuPageSynthPresetSave("Save Preset", menuPageSynth);
GEMItem menuGotoSynthPresetSave("Save Preset", menuPageSynthPresetSave);
GEMPage menuPageSynthPresetLoad("Load Preset", menuPageSynth);
GEMItem menuGotoSynthPresetLoad("Load Preset", menuPageSynthPresetLoad);
GEMPage menuPageMIDI("MIDI Options", menuPageMain);
GEMItem menuGotoMIDI("MIDI Options", menuPageMIDI);
GEMPage menuPageControl("Control Wheel", menuPageMain);
GEMItem menuGotoControl("Control Wheel", menuPageControl);
GEMPage menuPageAdvanced("Advanced", menuPageMain);
GEMItem menuGotoAdvanced("Advanced", menuPageAdvanced);
GEMPage menuPageSave("Save Profiles", menuPageMain);
GEMItem menuGotoSave("Save", menuPageSave);
GEMPage menuPageLoad("Load Profiles", menuPageMain);
GEMItem menuGotoLoad("Load", menuPageLoad);
GEMPage menuPageReboot("Ready to flash firmware!");

// --------------------------------------------------------
// Helper: Persistent Callback Info
// --------------------------------------------------------
// This helper struct is used to pass both the persistent setting's index
// and the pointer to the variable that is updated via the menu.
using PersistentValueReader = uint8_t (*)(void*);

struct PersistentCallbackInfo {
  uint8_t settingIndex;           // Corresponds to an index in the settings[] array
  void* variablePtr;              // Pointer to the runtime variable (e.g. a bool, byte, etc.)
  PersistentValueReader reader;   // Optional encoder to convert the runtime value to a byte for storage
  void (*postChange)();           // Optional hook invoked after the value is saved
};

// Helper encoders for settings that need translation before being stored.
uint8_t encodePbWheelSpeed(void* variablePtr) {
  int value = *reinterpret_cast<int*>(variablePtr);
  if (value <= 0) {
    return 10;  // Default to 2^10 (1024) if something unexpected happens.
  }
  uint8_t exponent = 0;
  while (value > 1) {
    value >>= 1;
    ++exponent;
  }
  if (exponent < 7) {
    exponent = 7;  // The minimum selectable PB speed is 2^7 (128).
  }
  return exponent;
}

uint8_t encodeMPELowestChannel(void* /*variablePtr*/) {
  clampMPEChannelRange();
  return mpeLowestChannel;
}

uint8_t encodeMPEHighestChannel(void* /*variablePtr*/) {
  clampMPEChannelRange();
  return mpeHighestChannel;
}

// --------------------------------------------------------
// Universal Callback for Persistent Menu Items
// --------------------------------------------------------
// This callback uses GEMCallbackData provided by the GEM library.
// (Do not redefine GEMCallbackData here.)
void universalSaveCallback(GEMCallbackData callbackData) {
  // Retrieve our persistent callback information from the callback union.
  // We stored a pointer to our PersistentCallbackInfo struct in valPointer.
  PersistentCallbackInfo* info = reinterpret_cast<PersistentCallbackInfo*>(callbackData.valPointer);

  // Read the new value from the linked variable.
  // Default behaviour assumes the value fits in a byte; a custom reader can override this.
  uint8_t newValue = info->reader ? info->reader(info->variablePtr)
                                  : *(reinterpret_cast<uint8_t*>(info->variablePtr));

  // Update the persistent settings array.
  settings[info->settingIndex] = newValue;
  sendToLog("Universal callback: Setting " + std::to_string(info->settingIndex) + " updated to " + std::to_string(newValue));

  // Mark the settings as dirty so auto-save occurs.
  markSettingsDirty();

  // Run any post-change hook tied to this setting.
  if (info->postChange) {
    info->postChange();
  }
}
/*
    We haven't written the code for some procedures,
    but the menu item needs to know the address
    of procedures it has to run when it's selected.
    So we forward-declare a placeholder for the
    procedure like this, so that the menu item
    can be built, and then later we will define
    this procedure in full.
  */
void changeTranspose();
void rebootToBootloader();
/*
    These GEMItems are read-only display items.
    They do not change any variable or run any procedure.
  */
/*
    Version scheme for this personal branch: <upstream-base>-vx.<n>.
    Bump the vx number per release of the vitos-mods branch; rebase
    the prefix when tracking a new upstream firmware version.
  */
constexpr char FIRMWARE_VERSION[] = "Firmware 1.3.0-vx.1";
GEMItem menuItemVersion(FIRMWARE_VERSION);
SelectOptionByte optionByteHardware[] = {
  { "V1.1", HARDWARE_UNKNOWN }, { "V1.1", HARDWARE_V1_1 }, { "V1.2", HARDWARE_V1_2 }
};
GEMSelect selectHardware(sizeof(optionByteHardware) / sizeof(SelectOptionByte), optionByteHardware);
GEMItem menuItemHardware("Hardware", Hardware_Version, selectHardware, GEM_READONLY);
/*
    These GEMItems runs a given procedure when you select them.
    We must declare or define that procedure first.
  */
GEMItem menuItemUSBBootloader("Update Firmware", rebootToBootloader);

void syncSettingsToRuntime();
extern bool settingsDirty;

void resetDefaultsMenuCallback() {
  restore_default_settings();
  syncSettingsToRuntime();
  settingsDirty = false;
  sendToLog("Factory defaults loaded from menu.");
}

GEMItem menuItemResetDefaults("Reset Defaults", resetDefaultsMenuCallback);

uint8_t pendingProfileSlot = 0;
void profileSaveNamed(bool accepted, const char* name) {
  if (!accepted) return;
  if (name[0] != '\0') {
    packName(name, profileRecords[pendingProfileSlot].name);
  }
  saveProfileToSlot(pendingProfileSlot);
  refreshProfileMenuLabels();
  menuHome();
}
void saveProfileMenu(GEMCallbackData callbackData) {
  byte slot = callbackData.valByte;
  if (slot == 0) {  // the boot/auto-save slot keeps its fixed name
    saveProfileToSlot(0);
    return;
  }
  pendingProfileSlot = slot;
  openNameEditor("Name Profile", profileRecords[slot].name, profileSaveNamed);
}

void loadProfileMenu(GEMCallbackData callbackData) {
  setActiveProfile(callbackData.valByte);
  refreshLayoutCreatorLabels();
  refreshColorDegreeLabels();
  refreshScaleDegreeLabels();
  menuHome();
}

void saveSynthPresetMenu(GEMCallbackData callbackData) {
  saveSynthPresetToSlot(callbackData.valByte);
  menuSynthOptionsHome();
}

void loadSynthPresetMenu(GEMCallbackData callbackData) {
  loadSynthPresetFromSlot(callbackData.valByte);
  menuSynthOptionsHome();
}

/*
    Tunings, layouts, scales, and keys are defined
    earlier in this code. We should not have to
    manually type in menu objects for those
    pre-loaded values. Instead, we will use routines to
    construct menu items automatically.

    These lines are forward declarations for
    the menu objects we will make later.
    This allocates space in memory with
    enough size to procedurally fill
    the objects based on the contents of
    the pre-loaded tuning/layout/etc. definitions
    we defined above.
  */
GEMItem* menuItemTuning[TUNINGCOUNT];
GEMItem* menuItemLayout[layoutCount];
GEMItem* menuItemScales[scaleCount];
GEMItem* menuItemSaveProfile[PROFILE_COUNT];
GEMItem* menuItemLoadProfile[PROFILE_COUNT];
GEMItem* menuItemSaveSynthPreset[SYNTH_PRESET_COUNT];
GEMItem* menuItemLoadSynthPreset[SYNTH_PRESET_COUNT];
char saveProfileLabels[PROFILE_COUNT][24];
char loadProfileLabels[PROFILE_COUNT][24];
char saveSynthPresetLabels[SYNTH_PRESET_COUNT][16];
char loadSynthPresetLabels[SYNTH_PRESET_COUNT][16];
/*
    We are now creating some GEMItems that let you
    1) select a value from a list of options,
    2) update a given variable based on what was chosen,
    3) if necessary, run a procedure as well once the value's chosen.

    The list of options is in the form of a 2-d array.
    There are A arrays, one for each option.
    Each is 2 entries long. First entry is the label
    for that choice, second entry is the value associated.

    These arrays go into a typedef that depends on the type of the variable
    being selected (i.e. Byte for small positive integers; Int for
    sign-dependent and large integers).

    Then that typeDef goes into a GEMSelect object, with parameters
    equal to the number of entries in the array, and the storage size of one element
    in the array. The GEMSelect object is basically just a pointer to the
    array of choices. The GEMItem then takes the GEMSelect pointer as a parameter.

    The fact that GEM expects pointers and references makes it tricky
    to work with if you are new to C++.
  */
// SETTINGS STEP 4 - Now add the menu item starting with a callback as below.
PersistentCallbackInfo callbackInfoMPE = {
  static_cast<uint8_t>(SettingKey::MPEpitchBend),
  reinterpret_cast<void*>(&MPEpitchBendSemis),
  nullptr,
  assignPitches
};
SelectOptionByte optionByteMPEpitchBend[] = { { "   1", 1 }, { "   2", 2 }, { "   12", 12 }, { "   24", 24 }, { "   48", 48 }, { "   96", 96 } };
GEMSelect selectMPEpitchBend(sizeof(optionByteMPEpitchBend) / sizeof(SelectOptionByte), optionByteMPEpitchBend);
GEMItem menuItemMPEpitchBend("MPE Bend", MPEpitchBendSemis, selectMPEpitchBend, universalSaveCallback,
                             reinterpret_cast<void*>(&callbackInfoMPE));

SelectOptionByte optionByteYesOrNo[] = { { "No", 0 }, { "Yes", 1 } };
GEMSelect selectYesOrNo(sizeof(optionByteYesOrNo) / sizeof(SelectOptionByte), optionByteYesOrNo);
PersistentCallbackInfo callbackInfoScaleLock = {
  static_cast<uint8_t>(SettingKey::ScaleLock),
  reinterpret_cast<void*>(&scaleLock),
  nullptr,
  nullptr
};
GEMItem menuItemScaleLock("Scale Lock", scaleLock, universalSaveCallback, reinterpret_cast<void*>(&callbackInfoScaleLock));

PersistentCallbackInfo callbackInfoWheelAlt = {
  static_cast<uint8_t>(SettingKey::WheelAltMode),
  reinterpret_cast<void*>(&wheelMode),
  nullptr,
  nullptr
};
GEMItem menuItemWheelAlt("Alt Wheel?", wheelMode, selectYesOrNo, universalSaveCallback,
                         reinterpret_cast<void*>(&callbackInfoWheelAlt));

// Create a PersistentCallbackInfo instance for this setting.
PersistentCallbackInfo callbackInfoAutoSave = {
  static_cast<uint8_t>(SettingKey::AutoSave),
  reinterpret_cast<void*>(&autoSave),
  nullptr,
  nullptr
};
// (The GEMItem constructor here accepts a linked value, callback, and our callback info.)
GEMItem menuItemAutoSave("Auto-Save", autoSave, universalSaveCallback, reinterpret_cast<void*>(&callbackInfoAutoSave));

// For "Invert Encoder" which is a bool tick box.
// We want to store its value persistently in the RotaryInvert setting.
// Create a global variable that reflects its current state.
bool rotaryInvert = settingEnabled(SettingKey::RotaryInvert);
// Create a PersistentCallbackInfo instance for this setting.
PersistentCallbackInfo callbackInfoRotary = {
  static_cast<uint8_t>(SettingKey::RotaryInvert),
  reinterpret_cast<void*>(&rotaryInvert),
  nullptr,
  nullptr
};
GEMItem menuItemRotary("Invert Encoder", rotaryInvert, universalSaveCallback, reinterpret_cast<void*>(&callbackInfoRotary));

PersistentCallbackInfo callbackInfoDebug = {
  static_cast<uint8_t>(SettingKey::Debug),
  reinterpret_cast<void*>(&debugMessages),
  nullptr,
  nullptr
};
GEMItem menuItemDebug("Serial Debug", debugMessages, universalSaveCallback, reinterpret_cast<void*>(&callbackInfoDebug));

void isrProfileMenuCallback(GEMCallbackData /*callbackData*/) {
  if (isrProfileMenuEnabled) {
    startISRProfileCapture();
  } else {
    stopISRProfileCaptureAndLog();
  }
}
GEMItem menuItemISRProfile("ISR Profile", isrProfileMenuEnabled, isrProfileMenuCallback);

PersistentCallbackInfo callbackInfoDisplayPlayedNotes = {
  static_cast<uint8_t>(SettingKey::DisplayPlayedNotes),
  reinterpret_cast<void*>(&displayPlayedNotes),
  nullptr,
  onToggleDisplayPlayedNotes
};
GEMItem menuItemDisplayPlayedNotes("DisplayNotes", displayPlayedNotes, universalSaveCallback, reinterpret_cast<void*>(&callbackInfoDisplayPlayedNotes));

PersistentCallbackInfo callbackInfoBootAnimation = {
  static_cast<uint8_t>(SettingKey::BootAnimationEnabled),
  reinterpret_cast<void*>(&bootAnimationEnabled),
  nullptr,
  nullptr
};
GEMItem menuItemBootAnimation("Boot Anim", bootAnimationEnabled, universalSaveCallback,
                              reinterpret_cast<void*>(&callbackInfoBootAnimation));

SelectOptionByte optionByteLedTest[] = {
  { "Off", LED_TEST_OFF },
  { "Red", LED_TEST_RED },
  { "Green", LED_TEST_GREEN },
  { "Blue", LED_TEST_BLUE },
  { "White", LED_TEST_WHITE }
};
GEMSelect selectLedTest(sizeof(optionByteLedTest) / sizeof(SelectOptionByte), optionByteLedTest);
void restoreLedTestFrame() {
  ledTestMode = LED_TEST_OFF;
  lightUpLEDs();
}
void ledTestMenuCallback(GEMCallbackData /*callbackData*/) {
  restoreLedTestFrame();
}
GEMItem menuItemLedTest("LED Test", ledTestMode, selectLedTest, ledTestMenuCallback);
void previewLedTest(GEMPreviewCallbackData previewData) {
  ledTestMode = (previewData.previewSelectNum < 0) ? LED_TEST_OFF : previewData.previewValByte;
  lightUpLEDs();
}

SelectOptionByte optionByteWheelType[] = { { "Springy", 0 }, { "Sticky", 1 } };
GEMSelect selectWheelType(sizeof(optionByteWheelType) / sizeof(SelectOptionByte), optionByteWheelType);
PersistentCallbackInfo callbackInfoPBSticky = {
  static_cast<uint8_t>(SettingKey::PBSticky),
  reinterpret_cast<void*>(&pbSticky),
  nullptr,
  nullptr
};
GEMItem menuItemPBBehave("Pitch Bend", pbSticky, selectWheelType, universalSaveCallback,
                         reinterpret_cast<void*>(&callbackInfoPBSticky));
void previewPBBehave(GEMPreviewCallbackData previewData) {
  pbSticky = previewData.previewValByte;
}

PersistentCallbackInfo callbackInfoModSticky = {
  static_cast<uint8_t>(SettingKey::ModSticky),
  reinterpret_cast<void*>(&modSticky),
  nullptr,
  nullptr
};
GEMItem menuItemModBehave("Mod Wheel", modSticky, selectWheelType, universalSaveCallback,
                          reinterpret_cast<void*>(&callbackInfoModSticky));
void previewModBehave(GEMPreviewCallbackData previewData) {
  modSticky = previewData.previewValByte;
}

SelectOptionByte optionBytePlayback[] = { { "Off", SYNTH_OFF }, { "Mono", SYNTH_MONO }, { "Arp'gio", SYNTH_ARPEGGIO }, { "Poly", SYNTH_POLY } };
GEMSelect selectPlayback(sizeof(optionBytePlayback) / sizeof(SelectOptionByte), optionBytePlayback);
PersistentCallbackInfo callbackInfoPlayback = {
  static_cast<uint8_t>(SettingKey::PlaybackMode),
  reinterpret_cast<void*>(&playbackMode),
  nullptr,
  resetSynthFreqs
};
GEMItem menuItemPlayback("Synth Mode", playbackMode, selectPlayback, universalSaveCallback,
                         reinterpret_cast<void*>(&callbackInfoPlayback));

// Hardware V1.2-only
PersistentCallbackInfo callbackInfoAudioDest = {
  static_cast<uint8_t>(SettingKey::AudioDestination),
  reinterpret_cast<void*>(&synthBuzzerEnabled),
  nullptr,
  syncAudioDestinationToRuntime
};
GEMItem menuItemAudioD("Buzzer", synthBuzzerEnabled, universalSaveCallback,
                       reinterpret_cast<void*>(&callbackInfoAudioDest));

////////////////////////////////////////////////////////////////

const GEMSpinnerBoundariesByte spinnerBoundariesBPM = { 1, 255, 1 };
GEMSpinner spinnerJustIntonationBPM(spinnerBoundariesBPM, GEM_LOOP);
GEMSpinner spinnerSynthBPM(spinnerBoundariesBPM, GEM_LOOP);
GEMSpinner spinnerBPM_MultiplierOfJI(spinnerBoundariesBPM, GEM_LOOP);

///////////////////////////////////////////////////////////////////

// Roland MT-32 mode (1987)
SelectOptionByte optionByteRolandMT32[] __in_flash("midi") = {
  // Blank
  { "None", 0 },
  // Piano
  { "APiano1", 1 },
  { "APiano2", 2 },
  { "APiano3", 3 },
  { "EPiano1", 4 },
  { "EPiano2", 5 },
  { "EPiano3", 6 },
  { "EPiano4", 7 },
  { "HonkyTonk", 8 },
  // Organ
  { "EOrgan1", 9 },
  { "EOrgan2", 10 },
  { "EOrgan3", 11 },
  { "EOrgan4", 12 },
  { "POrgan2", 13 },
  { "POrgan3", 14 },
  { "POrgan4", 15 },
  { "Accordion", 16 },
  // Keybrd
  { "Harpsi1", 17 },
  { "Harpsi2", 18 },
  { "Harpsi3", 19 },
  { "Clavi 1", 20 },
  { "Clavi 2", 21 },
  { "Clavi 3", 22 },
  { "Celesta", 23 },
  { "Celest2", 24 },
  // S Brass
  { "SBrass1", 25 },
  { "SBrass2", 26 },
  { "SBrass3", 27 },
  { "SBrass4", 28 },
  // SynBass
  { "SynBass", 29 },
  { "SynBas2", 30 },
  { "SynBas3", 31 },
  { "SynBas4", 32 },
  // Synth 1
  { "Fantasy", 33 },
  { "HarmoPan", 34 },
  { "Chorale", 35 },
  { "Glasses", 36 },
  { "Soundtrack", 37 },
  { "Atmosphere", 38 },
  { "WarmBell", 39 },
  { "FunnyVox", 40 },
  // Synth 2
  { "EchoBell", 41 },
  { "IceRain", 42 },
  { "Oboe2K1", 43 },
  { "EchoPan", 44 },
  { "Dr.Solo", 45 },
  { "SchoolDaze", 46 },
  { "BellSinger", 47 },
  { "SquareWave", 48 },
  // Strings
  { "StrSec1", 49 },
  { "StrSec2", 50 },
  { "StrSec3", 51 },
  { "Pizzicato", 52 },
  { "Violin1", 53 },
  { "Violin2", 54 },
  { "Cello 1", 55 },
  { "Cello 2", 56 },
  { "ContraBass", 57 },
  { "Harp  1", 58 },
  { "Harp  2", 59 },
  // Guitar
  { "Guitar1", 60 },
  { "Guitar2", 61 },
  { "EGuitr1", 62 },
  { "EGuitr2", 63 },
  { "Sitar", 64 },
  // Bass
  { "ABass 1", 65 },
  { "ABass 2", 66 },
  { "EBass 1", 67 },
  { "EBass 2", 68 },
  { "SlapBass", 69 },
  { "SlapBa2", 70 },
  { "Fretless", 71 },
  { "Fretle2", 72 },
  // Wind
  { "Flute 1", 73 },
  { "Flute 2", 74 },
  { "Piccolo", 75 },
  { "Piccol2", 76 },
  { "Recorder", 77 },
  { "PanPipes", 78 },
  { "Sax   1", 79 },
  { "Sax   2", 80 },
  { "Sax   3", 81 },
  { "Sax   4", 82 },
  { "Clarinet", 83 },
  { "Clarin2", 84 },
  { "Oboe", 85 },
  { "EnglHorn", 86 },
  { "Bassoon", 87 },
  { "Harmonica", 88 },
  // Brass
  { "Trumpet", 89 },
  { "Trumpe2", 90 },
  { "Trombone", 91 },
  { "Trombo2", 92 },
  { "FrHorn1", 93 },
  { "FrHorn2", 94 },
  { "Tuba", 95 },
  { "BrsSect", 96 },
  { "BrsSec2", 97 },
  // Mallet
  { "Vibe  1", 98 },
  { "Vibe  2", 99 },
  { "SynMallet", 100 },
  { "WindBell", 101 },
  { "Glock", 102 },
  { "TubeBell", 103 },
  { "XyloPhone", 104 },
  { "Marimba", 105 },
  // Special
  { "Koto", 106 },
  { "Sho", 107 },
  { "Shakuhachi", 108 },
  { "Whistle", 109 },
  { "Whistl2", 110 },
  { "BottleBlow", 111 },
  { "BreathPipe", 112 },
  // Percussion
  { "Timpani", 113 },
  { "MelTom", 114 },
  { "DeepSnare", 115 },
  { "ElPerc1", 116 },
  { "ElPerc2", 117 },
  { "Taiko", 118 },
  { "TaikoRim", 119 },
  { "Cymbal", 120 },
  { "Castanets", 121 },
  { "Triangle", 122 },
  // Effects
  { "OrchHit", 123 },
  { "Telephone", 124 },
  { "BirdTweet", 125 },
  { "1NoteJam", 126 },
  { "WaterBells", 127 },
  { "JungleTune", 128 },
};
GEMSelect selectRolandMT32(sizeof(optionByteRolandMT32) / sizeof(SelectOptionByte), optionByteRolandMT32);
PersistentCallbackInfo callbackInfoProgramChange = {
  static_cast<uint8_t>(SettingKey::ProgramChange),
  reinterpret_cast<void*>(&programChange),
  nullptr,
  sendProgramChange
};
GEMItem menuItemRolandMT32("RolandMT32", programChange, selectRolandMT32, universalSaveCallback,
                           reinterpret_cast<void*>(&callbackInfoProgramChange));

// General MIDI 1
SelectOptionByte optionByteGeneralMidi[] __in_flash("midi") = {
  // Blank
  { "None", 0 },
  // Piano
  { "Piano 1", 1 },
  { "Piano 2", 2 },
  { "Piano 3", 3 },
  { "HonkyTonk", 4 },
  { "EPiano1", 5 },
  { "EPiano2", 6 },
  { "HarpsiChord", 7 },
  { "Clavinet", 8 },
  // Chromatic Percussion
  { "Celesta", 9 },
  { "Glockenspiel", 10 },
  { "MusicBox", 11 },
  { "Vibraphone", 12 },
  { "Marimba", 13 },
  { "Xylophone", 14 },
  { "TubeBells", 15 },
  { "Dulcimer", 16 },
  // Organ
  { "Organ 1", 17 },
  { "Organ 2", 18 },
  { "Organ 3", 19 },
  { "ChurchOrgan", 20 },
  { "ReedOrgan", 21 },
  { "Accordion", 22 },
  { "Harmonica", 23 },
  { "Bandoneon", 24 },
  // Guitar
  { "AGtrNylon", 25 },
  { "AGtrSteel", 26 },
  { "EGtrJazz", 27 },
  { "EGtrClean", 28 },
  { "EGtrMuted", 29 },
  { "EGtrOverdrive", 30 },
  { "EGtrDistortion", 31 },
  { "EGtrHarmonics", 32 },
  // Bass
  { "ABass", 33 },
  { "EBasFinger", 34 },
  { "EBasPicked", 35 },
  { "EBasFretless", 36 },
  { "SlpBass1", 37 },
  { "SlpBas2", 38 },
  { "SynBas1", 39 },
  { "SynBas2", 40 },
  // Strings
  { "Violin", 41 },
  { "Viola", 42 },
  { "Cello", 43 },
  { "ContraBass", 44 },
  { "TremoloStrings", 45 },
  { "PizzicatoStrings", 46 },
  { "OrchHarp", 47 },
  { "Timpani", 48 },
  // Ensemble
  { "StrEns1", 49 },
  { "StrEns2", 50 },
  { "SynStr1", 51 },
  { "SynStr2", 52 },
  { "ChoirAahs", 53 },
  { "VoiceOohs", 54 },
  { "SynVoice", 55 },
  { "OrchHit", 56 },
  // Brass
  { "Trumpet", 57 },
  { "Trombone", 58 },
  { "Tuba", 59 },
  { "MutedTrumpet", 60 },
  { "FrenchHorn", 61 },
  { "BrassSection", 62 },
  { "SynBrs1", 63 },
  { "SynBrs2", 64 },
  // Reed
  { "Sop Sax", 65 },
  { "AltoSax", 66 },
  { "Ten Sax", 67 },
  { "BariSax", 68 },
  { "Oboe", 69 },
  { "EnglHorn", 70 },
  { "Bassoon", 71 },
  { "Clarinet", 72 },
  // Pipe
  { "Piccolo", 73 },
  { "Flute", 74 },
  { "Recorder", 75 },
  { "PanFlute", 76 },
  { "BlownBottle", 77 },
  { "Shakuhachi", 78 },
  { "Whistle", 79 },
  { "Ocarina", 80 },
  // Synth Lead
  { "Ld1Square", 81 },
  { "Ld2Sawtooth", 82 },
  { "Ld3Calliope", 83 },
  { "Ld4Chiff", 84 },
  { "Ld5Charang", 85 },
  { "Ld6Voice", 86 },
  { "Ld7Fifths", 87 },
  { "Ld8Bass&Lead", 88 },
  // Synth Pad
  { "Pd1NewAge", 89 },
  { "Pd2Warm", 90 },
  { "Pd3Polysynth", 91 },
  { "Pd4Choir", 92 },
  { "Pd5BowedGlass", 93 },
  { "Pd6Metallic", 94 },
  { "Pd7Halo", 95 },
  { "Pd8Sweep", 96 },
  // Synth Effects
  { "FX1Rain", 97 },
  { "FX2Soundtrack", 98 },
  { "FX3Crystal", 99 },
  { "FX4Atmosphere", 100 },
  { "FX5Bright", 101 },
  { "FX6Goblins", 102 },
  { "FX7Echoes", 103 },
  { "FX8SciFi)", 104 },
  // Ethnic
  { "Sitar", 105 },
  { "Banjo", 106 },
  { "Shamisen", 107 },
  { "Koto", 108 },
  { "Kalimba", 109 },
  { "BagPipe", 110 },
  { "Fiddle", 111 },
  { "Shanai", 112 },
  // Percussive
  { "TinkleBell", 113 },
  { "Cowbell", 114 },
  { "SteelDrums", 115 },
  { "WoodBlock", 116 },
  { "TaikoDrum", 117 },
  { "MeloTom", 118 },
  { "SynDrum", 119 },
  { "RevCymbal", 120 },
  // Sound Effects
  { "GtrFretNoise", 121 },
  { "BreathNoise", 122 },
  { "Seashore", 123 },
  { "BirdTweet", 124 },
  { "TelephoneRing", 125 },
  { "Helicopter", 126 },
  { "Applause", 127 },
  { "Gunshot", 128 },
};
GEMSelect selectGeneralMidi(sizeof(optionByteGeneralMidi) / sizeof(SelectOptionByte), optionByteGeneralMidi);
GEMItem menuItemGeneralMidi("GeneralMidi", programChange, selectGeneralMidi, universalSaveCallback,
                            reinterpret_cast<void*>(&callbackInfoProgramChange));

// Transpose spinner: generated programmatically instead of 255 hardcoded entries
constexpr uint16_t TRANSPOSE_COUNT = 255;
static char transposeLabels[TRANSPOSE_COUNT][5];
static SelectOptionInt optionIntTransposeSteps[TRANSPOSE_COUNT];
void initTransposeOptions() {
  for (int i = 0; i < TRANSPOSE_COUNT; ++i) {
    int val = i - 127;  // -127 to +127
    if (val == 0) {
      memcpy(transposeLabels[i], "+/-0", 5);
    } else if (val < -99) {
      snprintf(transposeLabels[i], 5, "%d", val);
    } else if (val < 0) {
      snprintf(transposeLabels[i], 5, "-%*d", 3, -val);
    } else if (val < 100) {
      snprintf(transposeLabels[i], 5, "+%*d", 3, val);
    } else {
      snprintf(transposeLabels[i], 5, "+%d", val);
    }
    optionIntTransposeSteps[i] = { transposeLabels[i], val };
  }
}
GEMSelect selectTransposeSteps(255, optionIntTransposeSteps);
GEMItem menuItemTransposeSteps("Transpose", transposeSteps, selectTransposeSteps, changeTranspose);
void previewTranspose(GEMPreviewCallbackData previewData) {
  transposeSteps = previewData.previewValInt;
  performState.transposeSteps = transposeSteps;
  assignPitches();
  updateSynthWithNewFreqs();
}

//////////////////////////////////////////////////////////////////////////////////////////////////////
// MIDI Channel selection
SelectOptionByte optionByteMIDIChannel[] = { { "   1", 1 }, { "   2", 2 }, { "   3", 3 }, { "   4", 4 }, { "   5", 5 }, { "   6", 6 }, { "   7", 7 }, { "   8", 8 }, { "   9", 9 }, { "   10", 10 }, { "   11", 11 }, { "   12", 12 }, { "   13", 13 }, { "   14", 14 }, { "   15", 15 }, { "   16", 16 } };
GEMSelect selectMIDIchannel(16, optionByteMIDIChannel);
PersistentCallbackInfo callbackInfoDefaultMIDIChannel = {
  static_cast<uint8_t>(SettingKey::DefaultMIDIChannel),
  reinterpret_cast<void*>(&defaultMidiChannel),
  nullptr,
  refreshMidiRouting
};
GEMItem menuItemSelectMIDIChannel("MIDI Channel", defaultMidiChannel, selectMIDIchannel, universalSaveCallback,
                                  reinterpret_cast<void*>(&callbackInfoDefaultMIDIChannel));

SelectOptionByte optionByteMPELowChannel[] = {
  { "   2", 2 }, { "   3", 3 }, { "   4", 4 }, { "   5", 5 }, { "   6", 6 },
  { "   7", 7 }, { "   8", 8 }, { "   9", 9 }, { "   10", 10 }, { "   11", 11 },
  { "   12", 12 }, { "   13", 13 }, { "   14", 14 }, { "   15", 15 }, { "   16", 16 }
};
GEMSelect selectMPELowChannel(sizeof(optionByteMPELowChannel) / sizeof(SelectOptionByte), optionByteMPELowChannel);
PersistentCallbackInfo callbackInfoMPELowChannel = {
  static_cast<uint8_t>(SettingKey::MPELowestChannel),
  reinterpret_cast<void*>(&mpeLowestChannel),
  encodeMPELowestChannel,
  resetTuningMIDI
};
GEMItem menuItemSelectMPELowChannel("MPE Low Ch", mpeLowestChannel, selectMPELowChannel, universalSaveCallback,
                                    reinterpret_cast<void*>(&callbackInfoMPELowChannel));

SelectOptionByte optionByteMPEHighChannel[] = {
  { "   2", 2 }, { "   3", 3 }, { "   4", 4 }, { "   5", 5 }, { "   6", 6 },
  { "   7", 7 }, { "   8", 8 }, { "   9", 9 }, { "   10", 10 }, { "   11", 11 },
  { "   12", 12 }, { "   13", 13 }, { "   14", 14 }, { "   15", 15 }, { "   16", 16 }
};
GEMSelect selectMPEHighChannel(sizeof(optionByteMPEHighChannel) / sizeof(SelectOptionByte), optionByteMPEHighChannel);
PersistentCallbackInfo callbackInfoMPEHighChannel = {
  static_cast<uint8_t>(SettingKey::MPEHighestChannel),
  reinterpret_cast<void*>(&mpeHighestChannel),
  encodeMPEHighestChannel,
  resetTuningMIDI
};
GEMItem menuItemSelectMPEHighChannel("MPE High Ch", mpeHighestChannel, selectMPEHighChannel, universalSaveCallback,
                                     reinterpret_cast<void*>(&callbackInfoMPEHighChannel));

PersistentCallbackInfo callbackInfoMPELowPriority = {
  static_cast<uint8_t>(SettingKey::MPELowPriority),
  reinterpret_cast<void*>(&mpeLowPriorityMode),
  nullptr,
  resetTuningMIDI
};
GEMItem menuItemToggleMPELowPriority("MPE Low Priority", mpeLowPriorityMode, universalSaveCallback,
                                     reinterpret_cast<void*>(&callbackInfoMPELowPriority));

// MIDI force MPE option toggle
SelectOptionByte optionByteMPEMode[] = {
  { "Auto", MPE_MODE_AUTO },
  { "Disable", MPE_MODE_DISABLE },
  { "Force", MPE_MODE_FORCE }
};
GEMSelect selectMPEMode(sizeof(optionByteMPEMode) / sizeof(SelectOptionByte), optionByteMPEMode);
PersistentCallbackInfo callbackInfoMPEMode = {
  static_cast<uint8_t>(SettingKey::MPEMode),
  reinterpret_cast<void*>(&mpeUserMode),
  nullptr,
  refreshMidiRouting
};
GEMItem menuItemSelectMPEMode("MPE Mode", mpeUserMode, selectMPEMode, universalSaveCallback,
                               reinterpret_cast<void*>(&callbackInfoMPEMode));

// Toggle additional MPE messages (CC74 + Channel Pressure)
PersistentCallbackInfo callbackInfoExtraMPE = {
  static_cast<uint8_t>(SettingKey::ExtraMPE),
  reinterpret_cast<void*>(&extraMPE),
  nullptr,
  nullptr
};
GEMItem menuItemToggleExtraMPE("Extra MPE", extraMPE, universalSaveCallback,
                               reinterpret_cast<void*>(&callbackInfoExtraMPE));

// MIDI Channel selection
const GEMSpinnerBoundariesByte spinnerBoundariesCC74Value = { 1, 0, 127 };
GEMSpinner spinnerCC74Value(spinnerBoundariesCC74Value, GEM_LOOP);
PersistentCallbackInfo callbackInfoCC74 = {
  static_cast<uint8_t>(SettingKey::CC74Value),
  reinterpret_cast<void*>(&CC74value),
  nullptr,
  nullptr
};
GEMItem menuItemSelectCC74value("CC 74 Value", CC74value, spinnerCC74Value, universalSaveCallback,
                                reinterpret_cast<void*>(&callbackInfoCC74));

// Layout rotation selection
SelectOptionByte optionByteLayoutRotation[] = { { "0 Deg", 0 }, { "60 Deg", 1 }, { "120 Deg", 2 }, { "180 Deg", 3 }, { "240 Deg", 4 }, { "300 Deg", 5 } };
GEMSelect selectLayoutRotation(6, optionByteLayoutRotation);
PersistentCallbackInfo callbackInfoLayoutRotation = {
  static_cast<uint8_t>(SettingKey::LayoutRotation),
  reinterpret_cast<void*>(&layoutRotation),
  nullptr,
  updateLayoutAndRotate
};
GEMItem menuItemSelectLayoutRotation("Rotate: ", layoutRotation, selectLayoutRotation, universalSaveCallback,
                                     reinterpret_cast<void*>(&callbackInfoLayoutRotation));
// A second control for the top Layouts page (shares the same variable
// and select as the detail-page item above).
GEMItem menuItemRotateLayoutMain("Rotate Layout", layoutRotation, selectLayoutRotation, universalSaveCallback,
                                 reinterpret_cast<void*>(&callbackInfoLayoutRotation));

// Screen rotation: 90-deg display offset applied on top of the layout's
// portrait/landscape base orientation.
SelectOptionByte optionByteScreenRotation[] = { { "0 Deg", 0 }, { "90 Deg", 1 }, { "180 Deg", 2 }, { "270 Deg", 3 } };
GEMSelect selectScreenRotation(4, optionByteScreenRotation);
PersistentCallbackInfo callbackInfoScreenRotation = {
  static_cast<uint8_t>(SettingKey::ScreenRotation),
  reinterpret_cast<void*>(&screenRotation),
  nullptr,
  updateLayoutAndRotate
};
GEMItem menuItemRotateScreen("Rotate Screen", screenRotation, selectScreenRotation, universalSaveCallback,
                             reinterpret_cast<void*>(&callbackInfoScreenRotation));

// Layout mirroring toggles
PersistentCallbackInfo callbackInfoMirrorLR = {
  static_cast<uint8_t>(SettingKey::MirrorLeftRight),
  reinterpret_cast<void*>(&mirrorLeftRight),
  nullptr,
  updateLayoutAndRotate
};
GEMItem mirrorLeftRightGEMItem("Mirror Ver.", mirrorLeftRight, universalSaveCallback,
                                reinterpret_cast<void*>(&callbackInfoMirrorLR));

PersistentCallbackInfo callbackInfoMirrorUD = {
  static_cast<uint8_t>(SettingKey::MirrorUpDown),
  reinterpret_cast<void*>(&mirrorUpDown),
  nullptr,
  updateLayoutAndRotate
};
GEMItem mirrorUpDownGEMItem("Mirror Hor.", mirrorUpDown, universalSaveCallback,
                             reinterpret_cast<void*>(&callbackInfoMirrorUD));

// Dynamic just intonation toggles and parameters
PersistentCallbackInfo callbackInfoJustIntonationBPMSync = {
  static_cast<uint8_t>(SettingKey::JustIntonationBPMSync),
  reinterpret_cast<void*>(&useJustIntonationBPM),
  nullptr,
  refreshMidiRouting
};
GEMItem menuItemToggleJI_BPM("JI BPM Sync", useJustIntonationBPM, universalSaveCallback,
                              reinterpret_cast<void*>(&callbackInfoJustIntonationBPMSync));

PersistentCallbackInfo callbackInfoBeatBPM = {
  static_cast<uint8_t>(SettingKey::BeatBPM),
  reinterpret_cast<void*>(&justIntonationBPM),
  nullptr,
  refreshMidiRouting
};
GEMItem menuItemSetJI_BPM("Beat BPM", justIntonationBPM, spinnerJustIntonationBPM, universalSaveCallback,
                          reinterpret_cast<void*>(&callbackInfoBeatBPM));

PersistentCallbackInfo callbackInfoBPM_Mult = {
  static_cast<uint8_t>(SettingKey::BPMMultiplier),
  reinterpret_cast<void*>(&justIntonationBPM_Multiplier),
  nullptr,
  refreshMidiRouting
};
GEMItem menuItemSetJI_BPM_Multiplier("BPM Mult.", justIntonationBPM_Multiplier, spinnerBPM_MultiplierOfJI, universalSaveCallback,
                                     reinterpret_cast<void*>(&callbackInfoBPM_Mult));

PersistentCallbackInfo callbackInfoDynamicJI = {
  static_cast<uint8_t>(SettingKey::DynamicJI),
  reinterpret_cast<void*>(&useDynamicJustIntonation),
  nullptr,
  refreshMidiRouting
};
GEMItem menuItemToggleDynamicJI("Dynamic JI", useDynamicJustIntonation, universalSaveCallback,
                                reinterpret_cast<void*>(&callbackInfoDynamicJI));

// "Custom" is the per-degree table the Layout > Color editor and the Gral
// group colors write into; it must be a selectable, round-tripping option
// so the board restores it on boot instead of falling back to a factory
// mode. Keep it last so the factory-mode order is unchanged.
SelectOptionByte optionByteColor[] = { { "Rainbow", RAINBOW_MODE }, { "Diatonic", DIATONIC_COLOR_MODE }, { "Alt", ALTERNATE_COLOR_MODE }, { "Fifths", RAINBOW_OF_FIFTHS_MODE }, { "Piano", PIANO_COLOR_MODE }, { "Alt Piano", PIANO_ALT_COLOR_MODE }, { "Filament", PIANO_INCANDESCENT_COLOR_MODE }, { "Tiered", TIERED_COLOR_MODE }, { "Custom", CUSTOM_COLOR_MODE } };
GEMSelect selectColor(sizeof(optionByteColor) / sizeof(SelectOptionByte), optionByteColor);
PersistentCallbackInfo callbackInfoColorMode = {
  static_cast<uint8_t>(SettingKey::ColorMode),
  reinterpret_cast<void*>(&colorMode),
  nullptr,
  setLEDcolorCodes
};
GEMItem menuItemColor("Color Mode", colorMode, selectColor, universalSaveCallback,
                      reinterpret_cast<void*>(&callbackInfoColorMode));
void previewColor(GEMPreviewCallbackData previewData) {
  colorMode = previewData.previewValByte;
  // Refresh the LED display with the new colorMode value
  setLEDcolorCodes();
}

SelectOptionByte optionByteAnimate[] = {
  { "Off", ANIMATE_NONE },
  { "Button", ANIMATE_BUTTON },
  { "Octave", ANIMATE_OCTAVE },
  { "By Note", ANIMATE_BY_NOTE },
  { "Star", ANIMATE_STAR },
  { "Splash", ANIMATE_SPLASH },
  { "Orbit", ANIMATE_ORBIT },
  { "Beams", ANIMATE_BEAMS },
  { "rSplash", ANIMATE_SPLASH_REVERSE },
  { "rStar", ANIMATE_STAR_REVERSE },
  { "MIDI In", ANIMATE_MIDI_IN }
};
GEMSelect selectAnimate(sizeof(optionByteAnimate) / sizeof(SelectOptionByte), optionByteAnimate);
PersistentCallbackInfo callbackInfoAnimation = {
  static_cast<uint8_t>(SettingKey::AnimationType),
  reinterpret_cast<void*>(&animationType),
  nullptr,
  nullptr
};
GEMItem menuItemAnimate("Animation", animationType, selectAnimate, universalSaveCallback,
                        reinterpret_cast<void*>(&callbackInfoAnimation));
void previewAnimate(GEMPreviewCallbackData previewData) {
  animationType = previewData.previewValByte;
}

SelectOptionByte optionByteRestLedLevel[] = {
  { "Off", 0 },
  { "Faint", 60 },
  { "Dim", 100 },
  { "Low", 160 },
  { "Normal", 255 }
};
GEMSelect selectRestLedLevel(sizeof(optionByteRestLedLevel) / sizeof(SelectOptionByte), optionByteRestLedLevel);
PersistentCallbackInfo callbackInfoRestLedLevel = {
  static_cast<uint8_t>(SettingKey::RestLedBrightness),
  reinterpret_cast<void*>(&ledRestBrightness),
  nullptr,
  setLEDcolorCodes
};
GEMItem menuItemRestLedLevel("Rest Bright", ledRestBrightness, selectRestLedLevel, universalSaveCallback,
                             reinterpret_cast<void*>(&callbackInfoRestLedLevel));
void previewRestLedLevel(GEMPreviewCallbackData previewData) {
  ledRestBrightness = previewData.previewValByte;
  setLEDcolorCodes();
}

SelectOptionByte optionByteDimLedLevel[] = {
  { "Off", 0 },
  { "Faint", 100 },
  { "Dim", 150 },
  { "Low", 200 },
  { "Normal", 255 }
};
GEMSelect selectDimLedLevel(sizeof(optionByteDimLedLevel) / sizeof(SelectOptionByte), optionByteDimLedLevel);
PersistentCallbackInfo callbackInfoDimLedLevel = {
  static_cast<uint8_t>(SettingKey::DimLedBrightness),
  reinterpret_cast<void*>(&ledDimBrightness),
  nullptr,
  setLEDcolorCodes
};
GEMItem menuItemDimLedLevel("Dim Bright", ledDimBrightness, selectDimLedLevel, universalSaveCallback,
                            reinterpret_cast<void*>(&callbackInfoDimLedLevel));
void previewDimLedLevel(GEMPreviewCallbackData previewData) {
  ledDimBrightness = previewData.previewValByte;
  setLEDcolorCodes();
}

SelectOptionByte optionByteBright[] = { { "Off", BRIGHT_OFF }, { "Dimmer", BRIGHT_DIMMER }, { "Dim", BRIGHT_DIM }, { "Low", BRIGHT_LOW }, { "Normal", BRIGHT_MID }, { "High", BRIGHT_HIGH }, { "THE SUN", BRIGHT_MAX } };
GEMSelect selectBright(sizeof(optionByteBright) / sizeof(SelectOptionByte), optionByteBright);
PersistentCallbackInfo callbackInfoBrightness = {
  static_cast<uint8_t>(SettingKey::GlobalBrightness),
  reinterpret_cast<void*>(&globalBrightness),
  nullptr,
  setLEDcolorCodes
};
GEMItem menuItemBright("Brightness", globalBrightness, selectBright, universalSaveCallback,
                       reinterpret_cast<void*>(&callbackInfoBrightness));
void previewBright(GEMPreviewCallbackData previewData) {
  globalBrightness = previewData.previewValByte;
  // Refresh the LED display with the new brightness value
  setLEDcolorCodes();
}

SelectOptionByte optionByteLedCurrentLimit[] = {
  { "250 mA", LED_CURRENT_LIMIT_250MA },
  { "500 mA", LED_CURRENT_LIMIT_500MA },
  { "750 mA", LED_CURRENT_LIMIT_750MA },
  { "1.0 A", LED_CURRENT_LIMIT_1000MA },
  { "1.5 A", LED_CURRENT_LIMIT_1500MA },
  { "2.0 A", LED_CURRENT_LIMIT_2000MA },
  { "3.0 A", LED_CURRENT_LIMIT_3000MA },
  { "Off", LED_CURRENT_LIMIT_OFF }
};
GEMSelect selectLedCurrentLimit(sizeof(optionByteLedCurrentLimit) / sizeof(SelectOptionByte), optionByteLedCurrentLimit);
PersistentCallbackInfo callbackInfoLedCurrentLimit = {
  static_cast<uint8_t>(SettingKey::LedCurrentLimitMode),
  reinterpret_cast<void*>(&ledCurrentLimitMode),
  nullptr,
  syncLedCurrentLimit
};
GEMItem menuItemLedCurrentLimit("LED Limit", ledCurrentLimitMode, selectLedCurrentLimit, universalSaveCallback,
                                reinterpret_cast<void*>(&callbackInfoLedCurrentLimit));
void previewLedCurrentLimit(GEMPreviewCallbackData previewData) {
  ledCurrentLimitMode = previewData.previewValByte;
  syncLedCurrentLimit();
}

SelectOptionByte optionByteWaveform[] = { { "Hybrid", WAVEFORM_HYBRID }, { "Square", WAVEFORM_SQUARE }, { "Saw", WAVEFORM_SAW }, { "Triangl", WAVEFORM_TRIANGLE }, { "Sine", WAVEFORM_SINE }, { "Strings", WAVEFORM_STRINGS }, { "Clrinet", WAVEFORM_CLARINET } };
GEMSelect selectWaveform(sizeof(optionByteWaveform) / sizeof(SelectOptionByte), optionByteWaveform);
PersistentCallbackInfo callbackInfoWaveform = {
  static_cast<uint8_t>(SettingKey::Waveform),
  reinterpret_cast<void*>(&currWave),
  nullptr,
  resetSynthFreqs
};
GEMItem menuItemWaveform("Waveform", currWave, selectWaveform, universalSaveCallback,
                         reinterpret_cast<void*>(&callbackInfoWaveform));
void previewWaveform(GEMPreviewCallbackData previewData) {
  currWave = previewData.previewValByte;
  resetSynthFreqs();
}

SelectOptionByte optionByteSynthDrive[] = {
  { "Off", SYNTH_DRIVE_OFF },
  { "Warm", SYNTH_DRIVE_WARM },
  { "Edge", SYNTH_DRIVE_EDGE },
  { "Dirty", SYNTH_DRIVE_DIRTY }
};
GEMSelect selectSynthDrive(sizeof(optionByteSynthDrive) / sizeof(SelectOptionByte), optionByteSynthDrive);
PersistentCallbackInfo callbackInfoSynthDrive = {
  static_cast<uint8_t>(SettingKey::SynthDrive),
  reinterpret_cast<void*>(&synthDrive),
  nullptr,
  nullptr
};
GEMItem menuItemSynthDrive("Drive", synthDrive, selectSynthDrive, universalSaveCallback,
                           reinterpret_cast<void*>(&callbackInfoSynthDrive));
void previewSynthDrive(GEMPreviewCallbackData previewData) {
  synthDrive = previewData.previewValByte;
}

SelectOptionByte optionByteSynthModTarget[] = {
  { "Tone", SYNTH_MOD_TARGET_TONE },
  { "Vibrato", SYNTH_MOD_TARGET_VIBRATO },
  { "Pitch", SYNTH_MOD_TARGET_PITCH }
};
GEMSelect selectSynthModTarget(sizeof(optionByteSynthModTarget) / sizeof(SelectOptionByte), optionByteSynthModTarget);
PersistentCallbackInfo callbackInfoSynthModTarget = {
  static_cast<uint8_t>(SettingKey::SynthModTarget),
  reinterpret_cast<void*>(&synthModTarget),
  nullptr,
  updateSynthVibratoParams
};
GEMItem menuItemSynthModTarget("Wheel FX", synthModTarget, selectSynthModTarget, universalSaveCallback,
                               reinterpret_cast<void*>(&callbackInfoSynthModTarget));
void previewSynthModTarget(GEMPreviewCallbackData previewData) {
  synthModTarget = previewData.previewValByte;
  updateSynthVibratoParams();
}

SelectOptionByte optionByteSynthModAmount[] = {
  { "Off", 0 },
  { "5%", 6 },
  { "10%", 13 },
  { "17%", 21 },
  { "25%", 32 },
  { "33%", 42 },
  { "42%", 53 },
  { "50%", 64 },
  { "58%", 74 },
  { "67%", 85 },
  { "75%", 95 },
  { "83%", 106 },
  { "92%", 116 },
  { "100%", SYNTH_MOD_AMOUNT_FULL }
};
GEMSelect selectSynthModAmount(sizeof(optionByteSynthModAmount) / sizeof(SelectOptionByte), optionByteSynthModAmount);
PersistentCallbackInfo callbackInfoSynthModAmount = {
  static_cast<uint8_t>(SettingKey::SynthModAmount),
  reinterpret_cast<void*>(&synthModAmount),
  nullptr,
  updateSynthVibratoParams
};
GEMItem menuItemSynthModAmount("Wheel Amt", synthModAmount, selectSynthModAmount, universalSaveCallback,
                               reinterpret_cast<void*>(&callbackInfoSynthModAmount));
void previewSynthModAmount(GEMPreviewCallbackData previewData) {
  synthModAmount = previewData.previewValByte;
  updateSynthVibratoParams();
}

SelectOptionByte optionByteSynthVibratoSpeed[] = {
  { "1 Hz", 0 },
  { "2 Hz", 1 },
  { "3 Hz", 2 },
  { "4 Hz", 3 },
  { "5 Hz", 4 },
  { "6 Hz", 5 },
  { "7 Hz", 6 },
  { "8 Hz", 7 },
  { "9 Hz", 8 },
  { "10 Hz", 9 },
  { "11 Hz", 10 },
  { "12 Hz", 11 }
};
GEMSelect selectSynthVibratoSpeed(sizeof(optionByteSynthVibratoSpeed) / sizeof(SelectOptionByte), optionByteSynthVibratoSpeed);
PersistentCallbackInfo callbackInfoSynthVibratoSpeed = {
  static_cast<uint8_t>(SettingKey::SynthVibratoSpeed),
  reinterpret_cast<void*>(&synthVibratoSpeed),
  nullptr,
  updateSynthVibratoParams
};
GEMItem menuItemSynthVibratoSpeed("Vib Speed", synthVibratoSpeed, selectSynthVibratoSpeed, universalSaveCallback,
                                  reinterpret_cast<void*>(&callbackInfoSynthVibratoSpeed));
void previewSynthVibratoSpeed(GEMPreviewCallbackData previewData) {
  synthVibratoSpeed = previewData.previewValByte;
  updateSynthVibratoParams();
}

PersistentCallbackInfo callbackInfoSynthBPM = {
  static_cast<uint8_t>(SettingKey::SynthBPM),
  reinterpret_cast<void*>(&synthBPM),
  nullptr,
  updateArpeggiatorTiming
};
GEMItem menuItemSynthBPM("Tempo", synthBPM, spinnerSynthBPM, universalSaveCallback,
                         reinterpret_cast<void*>(&callbackInfoSynthBPM));
void previewSynthBPM(GEMPreviewCallbackData previewData) {
  synthBPM = previewData.previewValByte;
  updateArpeggiatorTiming();
}

SelectOptionByte optionByteMetronomeMode[] = {
  { "Off", METRONOME_MODE_OFF },
  { "Beep", METRONOME_MODE_BEEP },
  { "Bright", METRONOME_MODE_BRIGHTNESS },
  { "Side Btns", METRONOME_MODE_SIDE_BUTTONS }
};
GEMSelect selectMetronomeMode(sizeof(optionByteMetronomeMode) / sizeof(SelectOptionByte), optionByteMetronomeMode);
PersistentCallbackInfo callbackInfoMetronomeMode = {
  static_cast<uint8_t>(SettingKey::MetronomeMode),
  reinterpret_cast<void*>(&metronomeMode),
  nullptr,
  metronomeModeChanged
};
GEMItem menuItemMetronomeMode("Metronome", metronomeMode, selectMetronomeMode, universalSaveCallback,
                              reinterpret_cast<void*>(&callbackInfoMetronomeMode));
void previewMetronomeMode(GEMPreviewCallbackData previewData) {
  metronomeMode = previewData.previewValByte;
  metronomeModeChanged();
}

SelectOptionByte optionByteMetronomeSignature[] = {
  { "4/4", 0 },
  { "3/4", 1 },
  { "2/4", 2 },
  { "6/8", 3 },
  { "5/4", 4 },
  { "7/8", 5 },
  { "12/8", 6 }
};
GEMSelect selectMetronomeSignature(sizeof(optionByteMetronomeSignature) / sizeof(SelectOptionByte), optionByteMetronomeSignature);
PersistentCallbackInfo callbackInfoMetronomeSignature = {
  static_cast<uint8_t>(SettingKey::MetronomeSignature),
  reinterpret_cast<void*>(&metronomeSignatureIndex),
  nullptr,
  updateMetronomeTiming
};
GEMItem menuItemMetronomeSignature("Time Sig", metronomeSignatureIndex, selectMetronomeSignature, universalSaveCallback,
                                   reinterpret_cast<void*>(&callbackInfoMetronomeSignature));
void previewMetronomeSignature(GEMPreviewCallbackData previewData) {
  metronomeSignatureIndex = previewData.previewValByte;
  updateMetronomeTiming();
}

SelectOptionByte optionByteArpSpeed[] = {
  { "1/2", 2 },
  { "1/3", 3 },
  { "1/4", 4 },
  { "1/6", 6 },
  { "1/8", 8 },
  { "1/12", 12 },
  { "1/16", 16 },
  { "1/24", 24 },
  { "1/32", 32 }
};
GEMSelect selectArpSpeed(sizeof(optionByteArpSpeed) / sizeof(SelectOptionByte), optionByteArpSpeed);
PersistentCallbackInfo callbackInfoArpSpeed = {
  static_cast<uint8_t>(SettingKey::ArpeggiatorDivision),
  reinterpret_cast<void*>(&arpeggiatorDivision),
  nullptr,
  updateArpeggiatorTiming
};
GEMItem menuItemArpSpeed("Arp Speed", arpeggiatorDivision, selectArpSpeed, universalSaveCallback,
                         reinterpret_cast<void*>(&callbackInfoArpSpeed));
void previewArpSpeed(GEMPreviewCallbackData previewData) {
  arpeggiatorDivision = previewData.previewValByte;
  updateArpeggiatorTiming();
}

SelectOptionByte optionByteEnvelopeTimes[] = {
  { "0 ms", 0 },
  { "5 ms", 1 },
  { "10 ms", 2 },
  { "15 ms", 3 },
  { "20 ms", 4 },
  { "30 ms", 5 },
  { "50 ms", 6 },
  { "75 ms", 7 },
  { "100 ms", 8 },
  { "150 ms", 9 },
  { "200 ms", 10 },
  { "300 ms", 11 },
  { "500 ms", 12 },
  { "750 ms", 13 },
  { "1 s", 14 },
  { "1.5 s", 15 },
  { "2 s", 16 },
  { "2.5 s", 17 },
  { "3 s", 18 },
  { "4 s", 19 }
};
SelectOptionByte optionByteSustain[] = {
  { "0%", 0 },
  { "10%", 13 },
  { "25%", 32 },
  { "50%", 64 },
  { "75%", 96 },
  { "100%", 127 }
};

GEMSelect selectEnvelopeAttack(sizeof(optionByteEnvelopeTimes) / sizeof(SelectOptionByte), optionByteEnvelopeTimes);
GEMSelect selectEnvelopeHold(sizeof(optionByteEnvelopeTimes) / sizeof(SelectOptionByte), optionByteEnvelopeTimes);
GEMSelect selectEnvelopeDecay(sizeof(optionByteEnvelopeTimes) / sizeof(SelectOptionByte), optionByteEnvelopeTimes);
GEMSelect selectEnvelopeRelease(sizeof(optionByteEnvelopeTimes) / sizeof(SelectOptionByte), optionByteEnvelopeTimes);
GEMSelect selectEnvelopeSustain(sizeof(optionByteSustain) / sizeof(SelectOptionByte), optionByteSustain);

PersistentCallbackInfo callbackInfoEnvelopeAttack = {
  static_cast<uint8_t>(SettingKey::EnvelopeAttackIndex),
  reinterpret_cast<void*>(&envelopeAttackIndex),
  nullptr,
  updateEnvelopeParamsFromSettings
};
PersistentCallbackInfo callbackInfoEnvelopeHold = {
  static_cast<uint8_t>(SettingKey::EnvelopeHoldIndex),
  reinterpret_cast<void*>(&envelopeHoldIndex),
  nullptr,
  updateEnvelopeParamsFromSettings
};
PersistentCallbackInfo callbackInfoEnvelopeDecay = {
  static_cast<uint8_t>(SettingKey::EnvelopeDecayIndex),
  reinterpret_cast<void*>(&envelopeDecayIndex),
  nullptr,
  updateEnvelopeParamsFromSettings
};
PersistentCallbackInfo callbackInfoEnvelopeSustain = {
  static_cast<uint8_t>(SettingKey::EnvelopeSustainLevel),
  reinterpret_cast<void*>(&envelopeSustainLevel),
  nullptr,
  updateEnvelopeParamsFromSettings
};
PersistentCallbackInfo callbackInfoEnvelopeRelease = {
  static_cast<uint8_t>(SettingKey::EnvelopeReleaseIndex),
  reinterpret_cast<void*>(&envelopeReleaseIndex),
  nullptr,
  updateEnvelopeParamsFromSettings
};
SelectOptionByte optionByteSynthFxAmount[] = {
  { "-100%", 0 },
  { "-92%", 11 },
  { "-83%", 21 },
  { "-75%", 32 },
  { "-67%", 42 },
  { "-58%", 53 },
  { "-50%", 64 },
  { "-42%", 74 },
  { "-33%", 85 },
  { "-25%", 95 },
  { "-17%", 106 },
  { "-10%", 114 },
  { "-5%", 121 },
  { "Off", SYNTH_FX_AMOUNT_OFF },
  { "+5%", 133 },
  { "+10%", 140 },
  { "+17%", 148 },
  { "+25%", 159 },
  { "+33%", 169 },
  { "+42%", 180 },
  { "+50%", 191 },
  { "+58%", 201 },
  { "+67%", 212 },
  { "+75%", 222 },
  { "+83%", 233 },
  { "+92%", 243 },
  { "+100%", SYNTH_FX_AMOUNT_FULL }
};
GEMSelect selectSynthFxAmount(sizeof(optionByteSynthFxAmount) / sizeof(SelectOptionByte), optionByteSynthFxAmount);

void updateSynthFxEnvelopeSettings() {
  updateSynthVibratoParams();
  updateEffectEnvelopeParamsFromSettings();
}

PersistentCallbackInfo callbackInfoEffectEnvelopeTarget = {
  static_cast<uint8_t>(SettingKey::EffectEnvelopeTarget),
  reinterpret_cast<void*>(&effectEnvelopeTarget[0]),
  nullptr,
  updateSynthFxEnvelopeSettings
};
PersistentCallbackInfo callbackInfoEffectEnvelopeAmount = {
  static_cast<uint8_t>(SettingKey::EffectEnvelopeAmount),
  reinterpret_cast<void*>(&effectEnvelopeAmount[0]),
  nullptr,
  updateSynthFxEnvelopeSettings
};
PersistentCallbackInfo callbackInfoEffectEnvelopeAttack = {
  static_cast<uint8_t>(SettingKey::EffectEnvelopeAttackIndex),
  reinterpret_cast<void*>(&effectEnvelopeAttackIndex[0]),
  nullptr,
  updateEffectEnvelopeParamsFromSettings
};
PersistentCallbackInfo callbackInfoEffectEnvelopeHold = {
  static_cast<uint8_t>(SettingKey::EffectEnvelopeHoldIndex),
  reinterpret_cast<void*>(&effectEnvelopeHoldIndex[0]),
  nullptr,
  updateEffectEnvelopeParamsFromSettings
};
PersistentCallbackInfo callbackInfoEffectEnvelopeDecay = {
  static_cast<uint8_t>(SettingKey::EffectEnvelopeDecayIndex),
  reinterpret_cast<void*>(&effectEnvelopeDecayIndex[0]),
  nullptr,
  updateEffectEnvelopeParamsFromSettings
};
PersistentCallbackInfo callbackInfoEffectEnvelopeSustain = {
  static_cast<uint8_t>(SettingKey::EffectEnvelopeSustainLevel),
  reinterpret_cast<void*>(&effectEnvelopeSustainLevel[0]),
  nullptr,
  updateEffectEnvelopeParamsFromSettings
};
PersistentCallbackInfo callbackInfoEffectEnvelopeRelease = {
  static_cast<uint8_t>(SettingKey::EffectEnvelopeReleaseIndex),
  reinterpret_cast<void*>(&effectEnvelopeReleaseIndex[0]),
  nullptr,
  updateEffectEnvelopeParamsFromSettings
};
PersistentCallbackInfo callbackInfoEffectEnvelope2Target = {
  static_cast<uint8_t>(SettingKey::EffectEnvelope2Target),
  reinterpret_cast<void*>(&effectEnvelopeTarget[1]),
  nullptr,
  updateSynthFxEnvelopeSettings
};
PersistentCallbackInfo callbackInfoEffectEnvelope2Amount = {
  static_cast<uint8_t>(SettingKey::EffectEnvelope2Amount),
  reinterpret_cast<void*>(&effectEnvelopeAmount[1]),
  nullptr,
  updateSynthFxEnvelopeSettings
};
PersistentCallbackInfo callbackInfoEffectEnvelope2Attack = {
  static_cast<uint8_t>(SettingKey::EffectEnvelope2AttackIndex),
  reinterpret_cast<void*>(&effectEnvelopeAttackIndex[1]),
  nullptr,
  updateEffectEnvelopeParamsFromSettings
};
PersistentCallbackInfo callbackInfoEffectEnvelope2Hold = {
  static_cast<uint8_t>(SettingKey::EffectEnvelope2HoldIndex),
  reinterpret_cast<void*>(&effectEnvelopeHoldIndex[1]),
  nullptr,
  updateEffectEnvelopeParamsFromSettings
};
PersistentCallbackInfo callbackInfoEffectEnvelope2Decay = {
  static_cast<uint8_t>(SettingKey::EffectEnvelope2DecayIndex),
  reinterpret_cast<void*>(&effectEnvelopeDecayIndex[1]),
  nullptr,
  updateEffectEnvelopeParamsFromSettings
};
PersistentCallbackInfo callbackInfoEffectEnvelope2Sustain = {
  static_cast<uint8_t>(SettingKey::EffectEnvelope2SustainLevel),
  reinterpret_cast<void*>(&effectEnvelopeSustainLevel[1]),
  nullptr,
  updateEffectEnvelopeParamsFromSettings
};
PersistentCallbackInfo callbackInfoEffectEnvelope2Release = {
  static_cast<uint8_t>(SettingKey::EffectEnvelope2ReleaseIndex),
  reinterpret_cast<void*>(&effectEnvelopeReleaseIndex[1]),
  nullptr,
  updateEffectEnvelopeParamsFromSettings
};

GEMItem menuItemEnvelopeAttack("Amp Atk", envelopeAttackIndex, selectEnvelopeAttack, universalSaveCallback,
                               reinterpret_cast<void*>(&callbackInfoEnvelopeAttack));
void previewEnvelopeAttack(GEMPreviewCallbackData previewData) {
  envelopeAttackIndex = previewData.previewValByte;
  updateEnvelopeParamsFromSettings();
}
GEMItem menuItemEnvelopeHold("Amp Hold", envelopeHoldIndex, selectEnvelopeHold, universalSaveCallback,
                             reinterpret_cast<void*>(&callbackInfoEnvelopeHold));
void previewEnvelopeHold(GEMPreviewCallbackData previewData) {
  envelopeHoldIndex = previewData.previewValByte;
  updateEnvelopeParamsFromSettings();
}
GEMItem menuItemEnvelopeDecay("Amp Dec", envelopeDecayIndex, selectEnvelopeDecay, universalSaveCallback,
                              reinterpret_cast<void*>(&callbackInfoEnvelopeDecay));
void previewEnvelopeDecay(GEMPreviewCallbackData previewData) {
  envelopeDecayIndex = previewData.previewValByte;
  updateEnvelopeParamsFromSettings();
}
GEMItem menuItemEnvelopeSustain("Amp Sus", envelopeSustainLevel, selectEnvelopeSustain, universalSaveCallback,
                                reinterpret_cast<void*>(&callbackInfoEnvelopeSustain));
void previewEnvelopeSustain(GEMPreviewCallbackData previewData) {
  envelopeSustainLevel = previewData.previewValByte;
  updateEnvelopeParamsFromSettings();
}
GEMItem menuItemEnvelopeRelease("Amp Rel", envelopeReleaseIndex, selectEnvelopeRelease, universalSaveCallback,
                                reinterpret_cast<void*>(&callbackInfoEnvelopeRelease));
void previewEnvelopeRelease(GEMPreviewCallbackData previewData) {
  envelopeReleaseIndex = previewData.previewValByte;
  updateEnvelopeParamsFromSettings();
}
GEMItem menuItemEffectEnvelopeTarget("Target", effectEnvelopeTarget[0], selectSynthModTarget, universalSaveCallback,
                                     reinterpret_cast<void*>(&callbackInfoEffectEnvelopeTarget));
void previewEffectEnvelopeTarget(GEMPreviewCallbackData previewData) {
  effectEnvelopeTarget[0] = previewData.previewValByte;
  updateSynthFxEnvelopeSettings();
}
GEMItem menuItemEffectEnvelopeAmount("Amount", effectEnvelopeAmount[0], selectSynthFxAmount, universalSaveCallback,
                                     reinterpret_cast<void*>(&callbackInfoEffectEnvelopeAmount));
void previewEffectEnvelopeAmount(GEMPreviewCallbackData previewData) {
  effectEnvelopeAmount[0] = previewData.previewValByte;
  updateSynthFxEnvelopeSettings();
}
GEMItem menuItemEffectEnvelopeAttack("Attack", effectEnvelopeAttackIndex[0], selectEnvelopeAttack, universalSaveCallback,
                                     reinterpret_cast<void*>(&callbackInfoEffectEnvelopeAttack));
void previewEffectEnvelopeAttack(GEMPreviewCallbackData previewData) {
  effectEnvelopeAttackIndex[0] = previewData.previewValByte;
  updateEffectEnvelopeParamsFromSettings();
}
GEMItem menuItemEffectEnvelopeHold("Hold", effectEnvelopeHoldIndex[0], selectEnvelopeHold, universalSaveCallback,
                                   reinterpret_cast<void*>(&callbackInfoEffectEnvelopeHold));
void previewEffectEnvelopeHold(GEMPreviewCallbackData previewData) {
  effectEnvelopeHoldIndex[0] = previewData.previewValByte;
  updateEffectEnvelopeParamsFromSettings();
}
GEMItem menuItemEffectEnvelopeDecay("Decay", effectEnvelopeDecayIndex[0], selectEnvelopeDecay, universalSaveCallback,
                                    reinterpret_cast<void*>(&callbackInfoEffectEnvelopeDecay));
void previewEffectEnvelopeDecay(GEMPreviewCallbackData previewData) {
  effectEnvelopeDecayIndex[0] = previewData.previewValByte;
  updateEffectEnvelopeParamsFromSettings();
}
GEMItem menuItemEffectEnvelopeSustain("Sustain", effectEnvelopeSustainLevel[0], selectEnvelopeSustain, universalSaveCallback,
                                      reinterpret_cast<void*>(&callbackInfoEffectEnvelopeSustain));
void previewEffectEnvelopeSustain(GEMPreviewCallbackData previewData) {
  effectEnvelopeSustainLevel[0] = previewData.previewValByte;
  updateEffectEnvelopeParamsFromSettings();
}
GEMItem menuItemEffectEnvelopeRelease("Release", effectEnvelopeReleaseIndex[0], selectEnvelopeRelease, universalSaveCallback,
                                      reinterpret_cast<void*>(&callbackInfoEffectEnvelopeRelease));
void previewEffectEnvelopeRelease(GEMPreviewCallbackData previewData) {
  effectEnvelopeReleaseIndex[0] = previewData.previewValByte;
  updateEffectEnvelopeParamsFromSettings();
}
GEMItem menuItemEffectEnvelope2Target("Target", effectEnvelopeTarget[1], selectSynthModTarget, universalSaveCallback,
                                      reinterpret_cast<void*>(&callbackInfoEffectEnvelope2Target));
void previewEffectEnvelope2Target(GEMPreviewCallbackData previewData) {
  effectEnvelopeTarget[1] = previewData.previewValByte;
  updateSynthFxEnvelopeSettings();
}
GEMItem menuItemEffectEnvelope2Amount("Amount", effectEnvelopeAmount[1], selectSynthFxAmount, universalSaveCallback,
                                      reinterpret_cast<void*>(&callbackInfoEffectEnvelope2Amount));
void previewEffectEnvelope2Amount(GEMPreviewCallbackData previewData) {
  effectEnvelopeAmount[1] = previewData.previewValByte;
  updateSynthFxEnvelopeSettings();
}
GEMItem menuItemEffectEnvelope2Attack("Attack", effectEnvelopeAttackIndex[1], selectEnvelopeAttack, universalSaveCallback,
                                      reinterpret_cast<void*>(&callbackInfoEffectEnvelope2Attack));
void previewEffectEnvelope2Attack(GEMPreviewCallbackData previewData) {
  effectEnvelopeAttackIndex[1] = previewData.previewValByte;
  updateEffectEnvelopeParamsFromSettings();
}
GEMItem menuItemEffectEnvelope2Hold("Hold", effectEnvelopeHoldIndex[1], selectEnvelopeHold, universalSaveCallback,
                                    reinterpret_cast<void*>(&callbackInfoEffectEnvelope2Hold));
void previewEffectEnvelope2Hold(GEMPreviewCallbackData previewData) {
  effectEnvelopeHoldIndex[1] = previewData.previewValByte;
  updateEffectEnvelopeParamsFromSettings();
}
GEMItem menuItemEffectEnvelope2Decay("Decay", effectEnvelopeDecayIndex[1], selectEnvelopeDecay, universalSaveCallback,
                                     reinterpret_cast<void*>(&callbackInfoEffectEnvelope2Decay));
void previewEffectEnvelope2Decay(GEMPreviewCallbackData previewData) {
  effectEnvelopeDecayIndex[1] = previewData.previewValByte;
  updateEffectEnvelopeParamsFromSettings();
}
GEMItem menuItemEffectEnvelope2Sustain("Sustain", effectEnvelopeSustainLevel[1], selectEnvelopeSustain, universalSaveCallback,
                                       reinterpret_cast<void*>(&callbackInfoEffectEnvelope2Sustain));
void previewEffectEnvelope2Sustain(GEMPreviewCallbackData previewData) {
  effectEnvelopeSustainLevel[1] = previewData.previewValByte;
  updateEffectEnvelopeParamsFromSettings();
}
GEMItem menuItemEffectEnvelope2Release("Release", effectEnvelopeReleaseIndex[1], selectEnvelopeRelease, universalSaveCallback,
                                       reinterpret_cast<void*>(&callbackInfoEffectEnvelope2Release));
void previewEffectEnvelope2Release(GEMPreviewCallbackData previewData) {
  effectEnvelopeReleaseIndex[1] = previewData.previewValByte;
  updateEffectEnvelopeParamsFromSettings();
}

SelectOptionInt optionIntModWheel[] = { { "too slo", 1 }, { "Turtle", 2 }, { "Slow", 4 }, { "Medium", 8 }, { "Fast", 16 }, { "Cheetah", 32 }, { "Instant", 127 } };
GEMSelect selectModSpeed(sizeof(optionIntModWheel) / sizeof(SelectOptionInt), optionIntModWheel);
PersistentCallbackInfo callbackInfoModSpeed = {
  static_cast<uint8_t>(SettingKey::ModWheelSpeed),
  reinterpret_cast<void*>(&modWheelSpeed),
  nullptr,
  nullptr
};
GEMItem menuItemModSpeed("Mod Wheel", modWheelSpeed, selectModSpeed, universalSaveCallback,
                         reinterpret_cast<void*>(&callbackInfoModSpeed));
void previewModSpeed(GEMPreviewCallbackData previewData) {
  modWheelSpeed = previewData.previewValInt;
}

PersistentCallbackInfo callbackInfoVelSpeed = {
  static_cast<uint8_t>(SettingKey::VelWheelSpeed),
  reinterpret_cast<void*>(&velWheelSpeed),
  nullptr,
  nullptr
};
GEMItem menuItemVelSpeed("Vel Wheel", velWheelSpeed, selectModSpeed, universalSaveCallback,
                         reinterpret_cast<void*>(&callbackInfoVelSpeed));
void previewVelSpeed(GEMPreviewCallbackData previewData) {
  velWheelSpeed = previewData.previewValInt;
}

SelectOptionInt optionIntPBWheel[] = { { "too slo", 128 }, { "Turtle", 256 }, { "Slow", 512 }, { "Medium", 1024 }, { "Fast", 2048 }, { "Cheetah", 4096 }, { "Instant", 16384 } };
GEMSelect selectPBSpeed(sizeof(optionIntPBWheel) / sizeof(SelectOptionInt), optionIntPBWheel);
PersistentCallbackInfo callbackInfoPBSpeed = {
  static_cast<uint8_t>(SettingKey::PBWheelSpeed),
  reinterpret_cast<void*>(&pbWheelSpeed),
  encodePbWheelSpeed,
  nullptr
};
GEMItem menuItemPBSpeed("PB Wheel", pbWheelSpeed, selectPBSpeed, universalSaveCallback,
                        reinterpret_cast<void*>(&callbackInfoPBSpeed));
void previewPBSpeed(GEMPreviewCallbackData previewData) {
  pbWheelSpeed = previewData.previewValInt;
}

// --------------------------------------------------------
// SETTINGS STEP 3 - Callback to sync settings variables on power-up
// --------------------------------------------------------
void syncSettingsToRuntime() {
  debugMessages = settingEnabled(SettingKey::Debug);
  rotaryInvert = settingEnabled(SettingKey::RotaryInvert);
  autoSave = settingEnabled(SettingKey::AutoSave);
  MPEpitchBendSemis = settingValue(SettingKey::MPEpitchBend);
  mpeUserMode = settingValue(SettingKey::MPEMode);
  if (mpeUserMode > MPE_MODE_FORCE) {
    mpeUserMode = MPE_MODE_AUTO;
  }
  extraMPE = settingEnabled(SettingKey::ExtraMPE);
  mpeLowestChannel = settingValue(SettingKey::MPELowestChannel);
  mpeHighestChannel = settingValue(SettingKey::MPEHighestChannel);
  mpeLowPriorityMode = settingEnabled(SettingKey::MPELowPriority);
  clampMPEChannelRange();
  defaultMidiChannel = settingValue(SettingKey::DefaultMIDIChannel);
  if (!isValidMidiChannel(defaultMidiChannel)) {
    defaultMidiChannel = MIDI_CHANNEL_MIN;
  }
  CC74value = settingValue(SettingKey::CC74Value);
  current.tuningIndex = settingValue(SettingKey::CurrentTuning);
  current.layoutIndex = settingValue(SettingKey::CurrentLayout);
  current.scaleIndex = settingValue(SettingKey::CurrentScale);
  transposeSteps = decodeBiasedSetting(SettingKey::CurrentTransposeSteps);
  performState.transposeSteps = transposeSteps;
  // the parametric musical state comes from the active profile record
  applyMusicalState(profileRecords[activeProfileIndex]);
  layoutRotation = settingValue(SettingKey::LayoutRotation) % 6;
  screenRotation = settingValue(SettingKey::ScreenRotation) & 3;
  mirrorLeftRight = settingEnabled(SettingKey::MirrorLeftRight);
  mirrorUpDown = settingEnabled(SettingKey::MirrorUpDown);
  scaleLock = settingEnabled(SettingKey::ScaleLock);
  perceptual = true;
  wheelMode = settingEnabled(SettingKey::WheelAltMode);
  pbSticky = settingEnabled(SettingKey::PBSticky);
  modSticky = settingEnabled(SettingKey::ModSticky);

  {
    uint8_t exponent = settingValue(SettingKey::PBWheelSpeed);
    if (exponent < 7) exponent = 7;
    if (exponent > 14) exponent = 14;
    pbWheelSpeed = 1 << exponent;
  }
  modWheelSpeed = settingValue(SettingKey::ModWheelSpeed);
  if (modWheelSpeed <= 0) modWheelSpeed = 1;
  velWheelSpeed = settingValue(SettingKey::VelWheelSpeed);
  if (velWheelSpeed <= 0) velWheelSpeed = 1;

  playbackMode = settingValue(SettingKey::PlaybackMode);
  currWave = settingValue(SettingKey::Waveform);
  synthDrive = settingValue(SettingKey::SynthDrive);
  if (synthDrive > SYNTH_DRIVE_DIRTY) {
    synthDrive = SYNTH_DRIVE_OFF;
  }
  synthModTarget = settingValue(SettingKey::SynthModTarget);
  synthModAmount = settingValue(SettingKey::SynthModAmount);
  synthVibratoSpeed = settingValue(SettingKey::SynthVibratoSpeed);
  synthBuzzerEnabled = decodeStoredBuzzerEnabled(settingValue(SettingKey::AudioDestination));
  syncAudioDestinationToRuntime();
  arpeggiatorDivision = settingValue(SettingKey::ArpeggiatorDivision);
  if (arpeggiatorDivision == 0) {
    arpeggiatorDivision = 1;
  }
  synthBPM = settingValue(SettingKey::SynthBPM);
  if (synthBPM == 0) {
    synthBPM = 1;
  }
  metronomeMode = settingValue(SettingKey::MetronomeMode);
  metronomeSignatureIndex = settingValue(SettingKey::MetronomeSignature);
  colorMode = settingValue(SettingKey::ColorMode);
  ledRestBrightness = settingValue(SettingKey::RestLedBrightness);
  ledDimBrightness = settingValue(SettingKey::DimLedBrightness);
  globalBrightness = settingValue(SettingKey::GlobalBrightness);
  ledCurrentLimitMode = settingValue(SettingKey::LedCurrentLimitMode);
  syncLedCurrentLimit();
  animationType = settingValue(SettingKey::AnimationType);
  programChange = settingValue(SettingKey::ProgramChange);

  useJustIntonationBPM = settingEnabled(SettingKey::JustIntonationBPMSync);
  justIntonationBPM = settingValue(SettingKey::BeatBPM);
  justIntonationBPM_Multiplier = settingValue(SettingKey::BPMMultiplier);
  useDynamicJustIntonation = settingEnabled(SettingKey::DynamicJI);
  envelopeAttackIndex = settingValue(SettingKey::EnvelopeAttackIndex);
  envelopeHoldIndex = settingValue(SettingKey::EnvelopeHoldIndex);
  envelopeDecayIndex = settingValue(SettingKey::EnvelopeDecayIndex);
  envelopeSustainLevel = settingValue(SettingKey::EnvelopeSustainLevel);
  envelopeReleaseIndex = settingValue(SettingKey::EnvelopeReleaseIndex);
  effectEnvelopeAttackIndex[0] = settingValue(SettingKey::EffectEnvelopeAttackIndex);
  effectEnvelopeHoldIndex[0] = settingValue(SettingKey::EffectEnvelopeHoldIndex);
  effectEnvelopeDecayIndex[0] = settingValue(SettingKey::EffectEnvelopeDecayIndex);
  effectEnvelopeSustainLevel[0] = settingValue(SettingKey::EffectEnvelopeSustainLevel);
  effectEnvelopeReleaseIndex[0] = settingValue(SettingKey::EffectEnvelopeReleaseIndex);
  effectEnvelopeTarget[0] = settingValue(SettingKey::EffectEnvelopeTarget);
  effectEnvelopeAmount[0] = settingValue(SettingKey::EffectEnvelopeAmount);
  effectEnvelopeTarget[1] = settingValue(SettingKey::EffectEnvelope2Target);
  effectEnvelopeAmount[1] = settingValue(SettingKey::EffectEnvelope2Amount);
  effectEnvelopeAttackIndex[1] = settingValue(SettingKey::EffectEnvelope2AttackIndex);
  effectEnvelopeHoldIndex[1] = settingValue(SettingKey::EffectEnvelope2HoldIndex);
  effectEnvelopeDecayIndex[1] = settingValue(SettingKey::EffectEnvelope2DecayIndex);
  effectEnvelopeSustainLevel[1] = settingValue(SettingKey::EffectEnvelope2SustainLevel);
  effectEnvelopeReleaseIndex[1] = settingValue(SettingKey::EffectEnvelope2ReleaseIndex);
  bootAnimationEnabled = settingEnabled(SettingKey::BootAnimationEnabled);
  displayPlayedNotes = settingEnabled(SettingKey::DisplayPlayedNotes);
  updateSynthVibratoParams();
  updateEnvelopeParamsFromSettings();
  updateEffectEnvelopeParamsFromSettings();
  updateArpeggiatorTiming();

  // Now *apply* them to the engine/UI:
  refreshMenuChoicesForCurrentTuning();
  rebuildRuntimeStateFromCurrentSelection();
  refreshLayoutCreatorLabels();  // sync the Layouts labels and Gral combo widgets
  if (programChange > 0) {
    sendProgramChange();
  }
  menuHome();                    // Refresh main screen to match rotation
}

// Call this procedure to return to the main menu
void menuHome() {
  menu.setMenuPageCurrent(menuPageMain);
  menu.drawMenu();
}

void menuSynthOptionsHome() {
  menu.setMenuPageCurrent(menuPageSynth);
  menu.drawMenu();
}

void refreshMenuChoicesForCurrentTuning() {
  showOnlyValidLayoutChoices();
  showOnlyValidScaleChoices();
}

void rebuildRuntimeStateFromCurrentSelection() {
  updateLayoutAndRotate();
  refreshMidiRouting();
  resetSynthFreqs();
}

void addPreviewMenuItem(GEMPage& page, GEMItem& item, void (*previewCallback)(GEMPreviewCallbackData)) {
  page.addMenuItem(item);
  item.setPreviewCallback(previewCallback);
}

void rebootToBootloader() {
  menu.setMenuPageCurrent(menuPageReboot);
  menu.drawMenu();
  strip.clear();
  strip.show();
  rp2040.rebootToBootloader();
}
/*
    This procedure sets each layout menu item to be either
    visible if that layout is available in the current tuning,
    or hidden if not.

    It should run once after the layout menu items are
    generated, and then once any time the tuning changes.
  */
void showOnlyValidLayoutChoices() {
  for (byte L = 0; L < layoutCount; L++) {
    menuItemLayout[L]->hide((layoutOptions[L].tuning != current.tuningIndex));
  }
  sendToLog("menu: Layout choices were updated.");
}
/*
    This procedure sets each scale menu item to be either
    visible if that scale is available in the current tuning,
    or hidden if not.

    It should run once after the scale menu items are
    generated, and then once any time the tuning changes.
  */
void showOnlyValidScaleChoices() {
  for (int S = 0; S < scaleCount; S++) {
    menuItemScales[S]->hide((scaleOptions[S].tuning != current.tuningIndex) && (scaleOptions[S].tuning != ALL_TUNINGS));
  }
  sendToLog("menu: Scale choices were updated.");
}
void updateLayoutAndRotate() {
  applyLayout();
  // Base orientation from the layout (portrait = R2 / 180 deg, landscape
  // = R1 / 90 deg), plus the user's Rotate Screen offset in 90-deg steps.
  static const u8g2_cb_t* const rots[4] = { U8G2_R0, U8G2_R1, U8G2_R2, U8G2_R3 };
  uint8_t base = layoutState.isPortrait ? 2 : 1;
  u8g2.setDisplayRotation(rots[(base + screenRotation) & 3]);
}
/*
    This procedure is run when a layout is selected via the menu.
    It sets the current layout to the selected value.
    If it's different from the previous one, then
    re-apply the layout to the grid. In any case, go to the
    main menu when done.
  */
void changeLayout(GEMCallbackData callbackData) {
  byte selection = callbackData.valByte;
  if (selection != current.layoutIndex) {
    current.layoutIndex = selection;
    const layoutDef& L = layoutOptions[selection];
    layoutState.setSteps(L.name, L.acrossSteps, L.dnLeftSteps, L.isPortrait);
    performState.rootHex = L.hexMiddleC;  // factory layouts carry their anchor hex
    settings[static_cast<uint8_t>(SettingKey::CurrentLayout)] = selection;
    markSettingsDirty();
    updateLayoutAndRotate();
  }
  menuHome();
}
/*
    This procedure is run when a scale is selected via the menu.
    It sets the current scale to the selected value.
    If it's different from the previous one, then
    re-apply the scale to the grid. In any case, go to the
    main menu when done.
  */
void changeScale(GEMCallbackData callbackData) {  // when you change the scale via the menu
  int selection = callbackData.valInt;
  if (selection != current.scaleIndex) {
    current.scaleIndex = selection;
    const scaleDef& S = scaleOptions[selection];
    if (S.tuning == ALL_TUNINGS) {
      scaleState.setAll();
    } else {
      scaleState.setFromPattern(S.name, S.pattern, tuningState.degrees);
    }
    settings[static_cast<uint8_t>(SettingKey::CurrentScale)] = selection;
    applyScale();
  }
  menuHome();
}
/*
    This procedure was declared already and is being defined now.
    It's run when the transposition is changed via the menu.
    It sets the current transposition to the selected value.
    The effect of transposition is to change the sounded
    notes but not the layout or display.
    The procedure to re-assign pitches is therefore called.
    The menu doesn't change because the transpose is a spinner select.
  */
void changeTranspose() {  // when you change the transpose via the menu
  // 1) Save to flash (biased by +128):
  settings[static_cast<uint8_t>(SettingKey::CurrentTransposeSteps)] = uint8_t(transposeSteps + 128);
  markSettingsDirty();
  // 2) Apply it:
  performState.transposeSteps = transposeSteps;
  assignPitches();
  updateSynthWithNewFreqs();
}
/*
    This procedure is run when the tuning is changed via the menu.
    It affects almost everything in the program, so
    quite a few items are reset, refreshed, and redone
    when the tuning changes.
  */
void changeTuning(GEMCallbackData callbackData) {
  byte selection = callbackData.valByte;
  if (selection != current.tuningIndex) {
    // 1) Update runtime state
    current.tuningIndex = selection;
    current.layoutIndex = current.layoutsBegin();  // reset layout to first in list
    current.scaleIndex = 0;                        // reset scale to "no scale"
    clearLoadedPreset();
    loadFactoryTuning(selection);
    const layoutDef& L = layoutOptions[current.layoutIndex];
    layoutState.setSteps(L.name, L.acrossSteps, L.dnLeftSteps, L.isPortrait);
    performState.rootHex = L.hexMiddleC;
    scaleState.setAll();
    // 2) Copy and save all values to settings
    settings[static_cast<uint8_t>(SettingKey::CurrentTuning)]        = current.tuningIndex;
    settings[static_cast<uint8_t>(SettingKey::CurrentLayout)]        = current.layoutIndex;
    settings[static_cast<uint8_t>(SettingKey::CurrentScale)]         = current.scaleIndex;
    markSettingsDirty();                                  // auto‑save (after debounce)
    // 3) Apply all values
    refreshMenuChoicesForCurrentTuning();                 // change list of choices in GEM Menu
    rebuildRuntimeStateFromCurrentSelection();
  }
  menuHome();
}
// @layoutCreatorMenu
/*
    Controls, pools, and callbacks for the Layout Creator tree and
    the Scales > Create branch. Everything here talks to the
    @musicalState objects and the @modal editors.
  */
// ---- current-state labels shown at the top of pages ----
char lcTuningLabel[24];
char lcLayoutLabel[24];
char lcRootKeyLabel[20];
char lcRootFreqLabel[22];
// The Layouts page shows the current tuning + Gral shape in its title
// line instead of readonly items: "Layouts - 12edo, Gral 7/12/7"
// (generator/period/naturals).
char layoutsPageTitle[44] = "Layouts";
// The Tuning and Layout detail pages keep their own "Now:" headers
// (a GEMItem may belong to only one page); these share the buffers.
GEMItem menuItemTuningNowDetail(lcTuningLabel);
GEMItem menuItemLayoutNowDetail(lcLayoutLabel);
void refreshLayoutCreatorLabels() {
  snprintf(lcTuningLabel, sizeof(lcTuningLabel), "Now: %s", tuningState.name.c_str());
  snprintf(lcLayoutLabel, sizeof(lcLayoutLabel), "Now: %s", layoutState.name.c_str());
  if (layoutState.gral.valid) {
    snprintf(layoutsPageTitle, sizeof(layoutsPageTitle), "Layouts - %s, Gral %d/%d/%d",
             tuningState.name.c_str(), layoutState.gral.generator,
             layoutState.gral.period, layoutState.gral.size);
  } else {
    snprintf(layoutsPageTitle, sizeof(layoutsPageTitle), "Layouts - %s, %s",
             tuningState.name.c_str(), layoutState.name.c_str());
  }
  menuPageLayoutCreator.setTitle(layoutsPageTitle);
  snprintf(lcRootKeyLabel, sizeof(lcRootKeyLabel), "Root Key: %u", performState.rootHex);
  long hz100 = lroundf(performState.rootFrequencyHz * 100.0f);
  snprintf(lcRootFreqLabel, sizeof(lcRootFreqLabel), "Root: %ld.%02ld Hz", hz100 / 100, labs(hz100) % 100);
  syncRootFreqEditFields();
  syncGralComboWidgets();
}

// ---- root key (physical hex capture) and root frequency ----
void rootKeyCaptureDone(bool accepted, byte hexIndex) {
  if (!accepted) return;
  performState.rootHex = hexIndex;
  markSettingsDirty();
  updateLayoutAndRotate();
  refreshLayoutCreatorLabels();
}
void openRootKeyCapture() {
  openKeyCapture(rootKeyCaptureDone);
}
GEMItem menuItemRootKey(lcRootKeyLabel, openRootKeyCapture);

/*
    Root frequency page: plain GEM spinners (whole Hz plus hundredths)
    that apply live, matching the style of every other settings panel.
  */
int rootFreqHzEdit = 261;
int rootFreqFineEdit = 63;  // hundredths of a Hz
const GEMSpinnerBoundariesInt spinnerBoundariesRootHz = { 1, 8, 20000 };
const GEMSpinnerBoundariesInt spinnerBoundariesFine = { 1, 0, 99 };
GEMSpinner spinnerRootHz(spinnerBoundariesRootHz);
GEMSpinner spinnerFineHundredths(spinnerBoundariesFine, GEM_LOOP);
void syncRootFreqEditFields() {
  long hz100 = lroundf(performState.rootFrequencyHz * 100.0f);
  rootFreqHzEdit = (int)(hz100 / 100);
  rootFreqFineEdit = (int)(labs(hz100) % 100);
}
void rootFreqChanged() {
  performState.rootFrequencyHz = rootFreqHzEdit + rootFreqFineEdit / 100.0f;
  markSettingsDirty();
  assignPitches();
  updateSynthWithNewFreqs();
  refreshLayoutCreatorLabels();
}
GEMItem menuItemRootHz("Hz", rootFreqHzEdit, spinnerRootHz, rootFreqChanged);
GEMItem menuItemRootFine("+0.01 Hz", rootFreqFineEdit, spinnerFineHundredths, rootFreqChanged);
GEMItem menuItemRootFreq(lcRootFreqLabel, menuPageRootFreq);

/*
    Combined Gral editor page: the equal-temperament fields (period
    entered as a ratio or in cents, hiding/showing with the mode,
    plus the divisions) live together with the Gral lattice fields
    (generator / naturals / offset) and the group colors. Every
    change applies to the board live.
  */
byte createPeriodMode = 0;  // 0 = ratio, 1 = cents
SelectOptionByte optionBytePeriodMode[] = { { "Ratio", 0 }, { "Cents", 1 } };
GEMSelect selectPeriodMode(2, optionBytePeriodMode);
int createNumerEdit = 2;
int createDenomEdit = 1;
int createCentsEdit = 1200;
int createCentsFineEdit = 0;  // hundredths of a cent
int createNotesEdit = 12;
char periodEquivLabel[20];
GEMItem menuItemPeriodEquiv(periodEquivLabel);

float tuningCreatePeriodCents() {
  if (createPeriodMode == 0) {  // ratio mode
    return ratioToCents((float)createNumerEdit / (float)createDenomEdit);
  }
  return createCentsEdit + createCentsFineEdit / 100.0f;
}
// Default name for the tuning being created: "15edo" for octave
// periods, "10ed(3/2)" for other ratios, "13ed1902c" for cents entry.
void defaultCreateTuningName(char* out, size_t len) {
  if (createPeriodMode == 0) {
    if (createNumerEdit == 2 * createDenomEdit) {
      snprintf(out, len, "%dedo", createNotesEdit);
    } else {
      snprintf(out, len, "%ded(%d/%d)", createNotesEdit, createNumerEdit, createDenomEdit);
    }
  } else if (createCentsEdit == 1200 && createCentsFineEdit == 0) {
    snprintf(out, len, "%dedo", createNotesEdit);
  } else {
    snprintf(out, len, "%ded%ldc", createNotesEdit, lroundf(tuningCreatePeriodCents()));
  }
}
void gralComboOnChange();  // applies tuning + layout + colors live; defined after the items
const GEMSpinnerBoundariesInt spinnerBoundariesRatioPart = { 1, 1, 9999 };
const GEMSpinnerBoundariesInt spinnerBoundariesCentsWhole = { 1, 1, 4800 };
const GEMSpinnerBoundariesInt spinnerBoundariesNotes = { 1, 1, MAX_SCALE_DIVISIONS };
GEMSpinner spinnerRatioPart(spinnerBoundariesRatioPart);
GEMSpinner spinnerCentsWhole(spinnerBoundariesCentsWhole);
GEMSpinner spinnerNotes(spinnerBoundariesNotes);
GEMItem menuItemPeriodMode("T. Period", createPeriodMode, selectPeriodMode, gralComboOnChange);
GEMItem menuItemCreateNumer("Numer", createNumerEdit, spinnerRatioPart, gralComboOnChange);
GEMItem menuItemCreateDenom("Denom", createDenomEdit, spinnerRatioPart, gralComboOnChange);
GEMItem menuItemCreateCents("Cents", createCentsEdit, spinnerCentsWhole, gralComboOnChange);
GEMItem menuItemCreateFine("Fine", createCentsFineEdit, spinnerFineHundredths, gralComboOnChange);
// "L. Period": the tuning divisions double as the Gral layout period.
GEMItem menuItemCreateNotes("L. Period", createNotesEdit, spinnerNotes, gralComboOnChange);

// ---- Gral lattice fields of the combined editor ----
int gralGeneratorEdit = 7;
int gralSizeEdit = 7;
int gralOffsetEdit = 0;
const GEMSpinnerBoundariesInt spinnerBoundariesGralOffset = { 1, 0, MAX_SCALE_DIVISIONS - 1 };
GEMSpinner spinnerGralOffset(spinnerBoundariesGralOffset);
// "Generator" only offers values coprime with the layout period; the
// option list is rebuilt in place whenever the period changes.
SelectOptionInt generatorOptions[MAX_SCALE_DIVISIONS];
char generatorOptionLabels[MAX_SCALE_DIVISIONS][4];
GEMSelect selectGralGenerator(1, generatorOptions);
// "Naturals" only offers the valid MOS sizes for the current
// period/generator pair; the option list is rebuilt in place with
// placement new whenever either of those changes.
SelectOptionInt naturalsOptions[gral::GRAL_MAX_ENTRIES];
char naturalsOptionLabels[gral::GRAL_MAX_ENTRIES][6];
GEMSelect selectGralNaturals(1, naturalsOptions);
GEMItem menuItemGralGenerator("Generator", gralGeneratorEdit, selectGralGenerator, gralComboOnChange);
GEMItem menuItemGralNaturals("Naturals", gralSizeEdit, selectGralNaturals, gralComboOnChange);
GEMItem menuItemGralOffset("Offset", gralOffsetEdit, spinnerGralOffset, gralComboOnChange);
GEMItem menuItemGralColorsSeparator("---Colors---");

// Nearest value to g that is coprime with period (searching outward
// +-1, +-2, ... and preferring the larger candidate on ties), so the
// generator chain always visits every degree.
int nearestCoprime(int period, int g) {
  if (period <= 2) return 1;
  if (g < 1) g = 1;
  if (g > period - 1) g = period - 1;
  if (gral::isCoprime(period, g)) return g;
  for (int d = 1; d < period; d++) {
    if (g + d <= period - 1 && gral::isCoprime(period, g + d)) return g + d;
    if (g - d >= 1 && gral::isCoprime(period, g - d)) return g - d;
  }
  return 1;
}
void rebuildGeneratorSelect(int period) {
  static int builtPeriod = -1;
  if (period == builtPeriod) return;
  builtPeriod = period;
  byte count = 0;
  for (int g = 1; g < period && count < MAX_SCALE_DIVISIONS; g++) {
    if (!gral::isCoprime(period, g)) continue;
    snprintf(generatorOptionLabels[count], sizeof(generatorOptionLabels[count]), "%d", g);
    generatorOptions[count] = { generatorOptionLabels[count], g };
    count++;
  }
  if (count == 0) {  // period < 2: keep a lone selectable value
    snprintf(generatorOptionLabels[0], sizeof(generatorOptionLabels[0]), "1");
    generatorOptions[0] = { generatorOptionLabels[0], 1 };
    count = 1;
  }
  new (&selectGralGenerator) GEMSelect(count, generatorOptions);
}
void rebuildNaturalsSelect(int period, int generator) {
  rebuildGeneratorSelect(period);  // same period drives both option lists
  // Skip redundant rebuilds: this runs from every combo-page detent,
  // including while the Naturals select itself is open in edit mode,
  // where replacing the object GEM is iterating would be unsound.
  static int builtPeriod = -1, builtGenerator = -1;
  if (period == builtPeriod && generator == builtGenerator) return;
  builtPeriod = period;
  builtGenerator = generator;
  gral::MosInfo info;
  byte count = 0;
  if (gral::mosProperties(period, generator, info)) {
    for (uint8_t i = 0; i < info.count; i++) {
      snprintf(naturalsOptionLabels[count], sizeof(naturalsOptionLabels[count]), "%d", info.sizes[i]);
      naturalsOptions[count] = { naturalsOptionLabels[count], info.sizes[i] };
      count++;
    }
  }
  if (count == 0) {  // degenerate pair: keep the current value selectable
    snprintf(naturalsOptionLabels[0], sizeof(naturalsOptionLabels[0]), "%d", gralSizeEdit);
    naturalsOptions[0] = { naturalsOptionLabels[0], gralSizeEdit };
    count = 1;
  }
  new (&selectGralNaturals) GEMSelect(count, naturalsOptions);
}
// Every field change applies the tuning, the Gral layout, and the
// recalculated group colors to the board immediately (Save... on the
// Layouts page stores the whole picture as a named preset).
/*
    GEM's GEMPage::showMenuItem() resets a page's selection to its
    first item whenever any item is shown on a page with a Back link.
    The live-apply chain below hides/shows the ratio-vs-cents fields
    and the group color items, so without this the cursor jumps to
    "T. Period" mid-edit. Remember the selected item, restore by
    pointer after the visibility updates.
  */
void keepGralComboSelection(GEMItem* selected) {
  if (selected == nullptr) return;
  for (byte i = 0; i < menuPageGralCombo.getItemsCount(); i++) {
    if (menuPageGralCombo.getMenuItem(i) == selected) {
      menuPageGralCombo.setCurrentMenuItemIndex(i);
      return;
    }
  }
}
void gralComboOnChange() {
  static bool applying = false;  // the refresh chain must not re-enter
  if (applying) return;
  applying = true;
  GEMItem* comboSelected = menuPageGralCombo.getCurrentMenuItem();
  bool ratioMode = (createPeriodMode == 0);
  menuItemCreateNumer.hide(!ratioMode);
  menuItemCreateDenom.hide(!ratioMode);
  menuItemCreateCents.hide(ratioMode);
  menuItemCreateFine.hide(ratioMode);
  long c100 = lroundf(tuningCreatePeriodCents() * 100.0f);
  snprintf(periodEquivLabel, sizeof(periodEquivLabel), "= %ld.%02ld c", c100 / 100, labs(c100) % 100);
  float cents = tuningCreatePeriodCents();
  if (cents < 1.0f) {  // degenerate period; keep the current tuning
    keepGralComboSelection(comboSelected);
    applying = false;
    return;
  }
  char name[NAME_MAX + 1];
  defaultCreateTuningName(name, sizeof(name));
  tuningState.setEqualPeriod(name, createNotesEdit, cents);
  if (createNotesEdit >= 2) {
    GralParams p;
    p.period = (int16_t)createNotesEdit;
    gralGeneratorEdit = nearestCoprime(p.period, gralGeneratorEdit);
    p.generator = (int16_t)gralGeneratorEdit;
    if (gralOffsetEdit < 0) gralOffsetEdit = 0;
    if (gralOffsetEdit > p.period - 1) gralOffsetEdit = p.period - 1;
    p.offset = (int16_t)gralOffsetEdit;
    p.lockToTuning = true;
    rebuildNaturalsSelect(p.period, p.generator);
    gral::MosInfo info;
    if (gral::mosProperties(p.period, p.generator, info)) {
      p.size = gral::snapSize(info, gralSizeEdit);
      gralSizeEdit = p.size;
      layoutState.setFromGral(p);
      // regenerate the automatic degree groups and their colors, and
      // switch to the custom color table so the board shows them
      if (colorState.fillFromGral(p, tuningState.degrees)) {
        colorMode = CUSTOM_COLOR_MODE;
        settings[static_cast<uint8_t>(SettingKey::ColorMode)] = colorMode;
        setLEDcolorCodes();
        lightUpLEDs();
      }
    }
  }
  if (!(scaleState.gral.valid && scaleState.gral.lockToTuning)) {
    scaleState.setAll();  // Gral-locked scales are re-derived instead
  }
  regenerateLockedGralState();
  markSettingsDirty();
  rebuildRuntimeStateFromCurrentSelection();
  refreshLayoutCreatorLabels();
  refreshColorDegreeLabels();
  refreshScaleDegreeLabels();
  keepGralComboSelection(comboSelected);
  applying = false;
}
// live per-detent previews while a field is being edited
void previewCreateMode(GEMPreviewCallbackData previewData) {
  createPeriodMode = previewData.previewValByte;
  gralComboOnChange();
}
void previewCreateNumer(GEMPreviewCallbackData previewData) {
  createNumerEdit = previewData.previewValInt;
  gralComboOnChange();
}
void previewCreateDenom(GEMPreviewCallbackData previewData) {
  createDenomEdit = previewData.previewValInt;
  gralComboOnChange();
}
void previewCreateCents(GEMPreviewCallbackData previewData) {
  createCentsEdit = previewData.previewValInt;
  gralComboOnChange();
}
void previewCreateFine(GEMPreviewCallbackData previewData) {
  createCentsFineEdit = previewData.previewValInt;
  gralComboOnChange();
}
void previewCreateNotes(GEMPreviewCallbackData previewData) {
  createNotesEdit = previewData.previewValInt;
  gralComboOnChange();
}
void previewGralGenerator(GEMPreviewCallbackData previewData) {
  gralGeneratorEdit = previewData.previewValInt;
  gralComboOnChange();
}
void previewGralNaturals(GEMPreviewCallbackData previewData) {
  gralSizeEdit = previewData.previewValInt;
  gralComboOnChange();
}
void previewGralOffset(GEMPreviewCallbackData previewData) {
  gralOffsetEdit = previewData.previewValInt;
  gralComboOnChange();
}
GEMItem menuItemTuningSeparator("--------------");

// ---- combined layout presets (tuning + layout + colors) ----
int loadedPresetIndex = -1;  // which /lib/p entry is on the board
// Any path that replaces the board's tuning/layout outside the preset
// system must call this so the top-page Delete can't destroy a preset
// the board no longer reflects. (Function calls are prototype-hoisted,
// so earlier-defined callbacks like changeTuning may call it.)
void clearLoadedPreset() {
  loadedPresetIndex = -1;
}
void presetSaveNamed(bool accepted, const char* name) {
  if (!accepted || name[0] == '\0') return;
  if (!saveLibraryEntry(LibType::Preset, name)) return;
  loadedPresetIndex = -1;  // find the saved entry's index by name
  for (uint8_t i = 0; i < libraryCount(LibType::Preset); i++) {
    if (strncmp(libraryEntryName(LibType::Preset, i), name, NAME_FIELD_LEN) == 0) {
      loadedPresetIndex = i;
      break;
    }
  }
  refreshUserLibraryMenuItems();
}
void openPresetSaveAs() {
  openNameEditor("Name Preset", tuningState.name.c_str(), presetSaveNamed);
}
GEMItem menuItemPresetSave("Save...", openPresetSaveAs);
void deleteLoadedPreset() {
  if (loadedPresetIndex < 0) {
    sendToLog("Layouts: no preset loaded; nothing to delete.");
    return;
  }
  deleteLibraryEntry(LibType::Preset, (uint8_t)loadedPresetIndex);
  loadedPresetIndex = -1;
  refreshUserLibraryMenuItems();
}
GEMItem menuItemPresetDelete("Delete", deleteLoadedPreset);
GEMItem menuItemPresetSeparator("--------------");

// ---- layout by steps ----
int layoutStepsAcrossEdit = 2;
int layoutStepsDnLeftEdit = -7;
const GEMSpinnerBoundariesInt spinnerBoundariesSteps = { 1, -(MAX_SCALE_DIVISIONS - 1), MAX_SCALE_DIVISIONS - 1 };
GEMSpinner spinnerLayoutSteps(spinnerBoundariesSteps);
GEMItem menuItemStepsAcross("Across", layoutStepsAcrossEdit, spinnerLayoutSteps);
GEMItem menuItemStepsDnLeft("Dn-Left", layoutStepsDnLeftEdit, spinnerLayoutSteps);
void applyLayoutStepsMenu() {
  layoutState.setSteps("Custom Steps", (int16_t)layoutStepsAcrossEdit,
                       (int16_t)layoutStepsDnLeftEdit, layoutState.isPortrait);
  updateLayoutAndRotate();
  markSettingsDirty();
  refreshLayoutCreatorLabels();
}
void previewLayoutStepsAcross(GEMPreviewCallbackData previewData) {
  layoutStepsAcrossEdit = previewData.previewValInt;
  applyLayoutStepsMenu();
}
void previewLayoutStepsDnLeft(GEMPreviewCallbackData previewData) {
  layoutStepsDnLeftEdit = previewData.previewValInt;
  applyLayoutStepsMenu();
}
void layoutSaveAsNamed(bool accepted, const char* name) {
  if (!accepted || name[0] == '\0') return;
  layoutState.name = name;
  saveLibraryEntry(LibType::Layout, name);
  refreshUserLibraryMenuItems();
  refreshLayoutCreatorLabels();
}
void openLayoutSaveAs() {
  openNameEditor("Name Layout", layoutState.name.c_str(), layoutSaveAsNamed);
}
GEMItem menuItemLayoutSaveAs("Save As...", openLayoutSaveAs);

/*
    Keep the Steps spinners and the combined Gral editor's widgets in
    step with the active state. The tuning fields reflect the live
    tuning (without clobbering an equivalent ratio the user typed);
    the lattice fields come from the layout's Gral parameters when
    valid, otherwise the current values are clamped/snapped to fit
    the tuning's period.
  */
void syncGralComboWidgets() {
  layoutStepsAcrossEdit = layoutState.acrossSteps;
  layoutStepsDnLeftEdit = layoutState.dnLeftSteps;
  createNotesEdit = tuningState.degrees;
  if (tuningState.isEqual) {
    // reflect the period in the cents fields unless the current
    // fields already evaluate to the same period
    float target = tuningState.periodCents;
    if (fabsf(tuningCreatePeriodCents() - target) > 0.005f) {
      createPeriodMode = 1;
      long t100 = lroundf(target * 100.0f);
      createCentsEdit = (int)(t100 / 100);
      createCentsFineEdit = (int)(labs(t100) % 100);
    }
  }
  const GralParams& g = layoutState.gral;
  if (g.valid) {
    gralGeneratorEdit = g.generator;
    gralSizeEdit = g.size;
    gralOffsetEdit = g.offset;
    rebuildNaturalsSelect(g.period, g.generator);
  } else {
    int period = (createNotesEdit >= 2) ? createNotesEdit : 2;
    gralGeneratorEdit = nearestCoprime(period, gralGeneratorEdit);
    gral::MosInfo info;
    if (gral::mosProperties(period, gralGeneratorEdit, info)) {
      gralSizeEdit = gral::snapSize(info, gralSizeEdit);
    }
    if (gralOffsetEdit > period - 1) gralOffsetEdit = period - 1;
    if (gralOffsetEdit < 0) gralOffsetEdit = 0;
    rebuildNaturalsSelect(period, gralGeneratorEdit);
  }
  // ratio/cents visibility and the equivalence label
  bool ratioMode = (createPeriodMode == 0);
  menuItemCreateNumer.hide(!ratioMode);
  menuItemCreateDenom.hide(!ratioMode);
  menuItemCreateCents.hide(ratioMode);
  menuItemCreateFine.hide(ratioMode);
  long c100 = lroundf(tuningCreatePeriodCents() * 100.0f);
  snprintf(periodEquivLabel, sizeof(periodEquivLabel), "= %ld.%02ld c", c100 / 100, labs(c100) % 100);
}

/*
    When the active layout (and any color/scale contexts generated
    from Gral parameters) are locked to the tuning, follow live
    tuning-size changes by re-deriving them for the new period, with
    generator and size snapped to valid values.
  */
void regenerateLockedGralState() {
  int16_t degrees = (int16_t)tuningState.degrees;
  auto refit = [degrees](GralParams& p) -> bool {
    if (!(p.valid && p.lockToTuning && p.period != degrees)) return false;
    p.period = degrees;
    if (p.generator >= p.period) p.generator = p.period - 1;
    if (p.generator < 1) p.generator = 1;
    gral::MosInfo info;
    if (!gral::mosProperties(p.period, p.generator, info)) return false;
    p.size = gral::snapSize(info, p.size);
    if (p.offset >= p.size) p.offset = p.size - 1;
    if (p.offset < 0) p.offset = 0;
    return true;
  };
  GralParams p = layoutState.gral;
  if (refit(p) && layoutState.setFromGral(p)) {
    // keep the Gral combo widgets in step with the regenerated layout
    gralGeneratorEdit = p.generator;
    gralSizeEdit = p.size;
    gralOffsetEdit = p.offset;
    rebuildNaturalsSelect(p.period, p.generator);
  }
  p = colorState.gral;
  if (refit(p)) {
    colorState.fillFromGral(p, tuningState.degrees);
  }
  p = scaleState.gral;
  if (refit(p)) {
    scaleState.setFromGral(p, tuningState.degrees);
  }
}
GEMItem menuItemLayoutSeparator("--------------");

// ---- per-degree color editing ----
byte colorEditDegree = 0;
int8_t colorEditGroup = -1;  // >= 0: editing a Gral group instead of one degree
int colorEditHue = 0;
int colorEditSat = 255;
int colorEditVal = 180;
char colorDegreeLabels[MAX_SCALE_DIVISIONS][18];
char colorGroupLabels[MAX_COLOR_GROUPS][18];
GEMItem* menuItemColorDegree[MAX_SCALE_DIVISIONS];
GEMItem* menuItemColorGroup[MAX_COLOR_GROUPS];

void colorToHexText(const colorDef& c, char* out, size_t len) {
  uint32_t rgb = strip.gamma32(strip.ColorHSV(transformHue(c.hue), c.sat, c.val));
  snprintf(out, len, "#%06lX", (unsigned long)(rgb & 0xFFFFFF));
}
void refreshColorDegreeLabels() {
  for (int d = 0; d < MAX_SCALE_DIVISIONS; d++) {
    char hexText[10];
    colorToHexText(colorState.colorOfDegree[d], hexText, sizeof(hexText));
    snprintf(colorDegreeLabels[d], sizeof(colorDegreeLabels[d]), "Deg %d %s", d, hexText);
    menuItemColorDegree[d]->hide(d >= tuningState.degrees);
  }
  for (int g = 0; g < MAX_COLOR_GROUPS; g++) {
    char hexText[10];
    colorToHexText(colorState.groupColor[g], hexText, sizeof(hexText));
    if (g == 0) {
      snprintf(colorGroupLabels[g], sizeof(colorGroupLabels[g]), "Naturals %s", hexText);
    } else {
      snprintf(colorGroupLabels[g], sizeof(colorGroupLabels[g]), "Group %d %s", g, hexText);
    }
    menuItemColorGroup[g]->hide(g >= colorState.groupCount);
  }
}
void colorEditChanged() {  // live preview on the board
  colorDef c = { (float)colorEditHue, (byte)colorEditSat, (byte)colorEditVal };
  colorMode = CUSTOM_COLOR_MODE;  // editing implies the custom table
  // mirror into the persisted byte or the mode reverts on reboot
  settings[static_cast<uint8_t>(SettingKey::ColorMode)] = colorMode;
  if (colorEditGroup >= 0) {
    colorState.setGroupColor((uint8_t)colorEditGroup, c, tuningState.degrees);
  } else {
    colorState.setDegree(colorEditDegree, c);
  }
  setLEDcolorCodes();
  lightUpLEDs();
}
const GEMSpinnerBoundariesInt spinnerBoundariesHue = { 1, 0, 359 };
const GEMSpinnerBoundariesInt spinnerBoundariesByteVal = { 1, 0, 255 };
GEMSpinner spinnerColorHue(spinnerBoundariesHue, GEM_LOOP);
GEMSpinner spinnerColorByte(spinnerBoundariesByteVal);
GEMItem menuItemColorHue("Hue", colorEditHue, spinnerColorHue, colorEditChanged);
GEMItem menuItemColorSat("Sat", colorEditSat, spinnerColorByte, colorEditChanged);
GEMItem menuItemColorVal("Val", colorEditVal, spinnerColorByte, colorEditChanged);
// Per-detent previews so the board updates live while turning the knob,
// not only after the value is confirmed.
void previewColorHue(GEMPreviewCallbackData previewData) {
  colorEditHue = previewData.previewValInt;
  colorEditChanged();
}
void previewColorSat(GEMPreviewCallbackData previewData) {
  colorEditSat = previewData.previewValInt;
  colorEditChanged();
}
void previewColorVal(GEMPreviewCallbackData previewData) {
  colorEditVal = previewData.previewValInt;
  colorEditChanged();
}
void colorEditDone() {
  markSettingsDirty();
  refreshColorDegreeLabels();
  menu.setMenuPageCurrent((colorEditGroup >= 0) ? menuPageGralCombo : menuPageColorDegrees);
  menu.drawMenu();
}
GEMItem menuItemColorEditDone("Done", colorEditDone);

void openColorEditFor(const colorDef& c) {
  colorEditHue = (int)c.hue % 360;
  colorEditSat = c.sat;
  colorEditVal = c.val;
  menu.setMenuPageCurrent(menuPageColorEdit);
  menu.drawMenu();
}
void colorDegreeSelected(GEMCallbackData callbackData) {
  colorEditDegree = (byte)callbackData.valInt;
  colorEditGroup = -1;
  openColorEditFor(colorState.colorOfDegree[colorEditDegree]);
}
void colorGroupSelected(GEMCallbackData callbackData) {
  colorEditGroup = (int8_t)callbackData.valInt;
  openColorEditFor(colorState.groupColor[colorEditGroup]);
}

// ---- scale creation ----
char scaleDegreeLabels[MAX_SCALE_DIVISIONS][12];
GEMItem* menuItemScaleDegree[MAX_SCALE_DIVISIONS];
void refreshScaleDegreeLabels() {
  for (int d = 0; d < MAX_SCALE_DIVISIONS; d++) {
    snprintf(scaleDegreeLabels[d], sizeof(scaleDegreeLabels[d]), "Deg %d %s", d,
             scaleState.contains(d) ? "[x]" : "[ ]");
    menuItemScaleDegree[d]->hide(d >= tuningState.degrees);
  }
}
void scaleDegreeToggled(GEMCallbackData callbackData) {
  byte d = (byte)callbackData.valInt;
  scaleState.set(d, !scaleState.contains(d));
  scaleState.gral.valid = false;
  applyScale();  // re-light the board immediately
  refreshScaleDegreeLabels();
  menu.drawMenu();
}
void applyGralScaleMenu() {
  // scales are always tuning-locked; the lattice fields come from the
  // combined Gral editor, refit against the tuning's period
  GralParams p;
  p.period = (int16_t)tuningState.degrees;
  p.generator = (int16_t)nearestCoprime(p.period, gralGeneratorEdit);
  p.offset = (int16_t)gralOffsetEdit;
  if (p.offset < 0) p.offset = 0;
  if (p.offset > p.period - 1) p.offset = p.period - 1;
  p.lockToTuning = true;
  gral::MosInfo info;
  if (!gral::mosProperties(p.period, p.generator, info)) {
    sendToLog("Gral scale: invalid period/generator combination.");
    return;
  }
  p.size = (int16_t)gral::snapSize(info, gralSizeEdit);
  if (!scaleState.setFromGral(p, tuningState.degrees)) {
    sendToLog("Gral scale: generator and period must be coprime.");
    return;
  }
  applyScale();
  markSettingsDirty();
  refreshScaleDegreeLabels();
}
GEMItem menuItemGralScaleApply("Generate", applyGralScaleMenu);
void scaleSaveAsNamed(bool accepted, const char* name) {
  if (!accepted || name[0] == '\0') return;
  scaleState.name = name;
  saveLibraryEntry(LibType::Scale, name);
  refreshUserLibraryMenuItems();
}
void openScaleSaveAs() {
  openNameEditor("Name Scale", scaleState.name.c_str(), scaleSaveAsNamed);
}
GEMItem menuItemScaleSaveAs("Save As...", openScaleSaveAs);
GEMItem menuItemScaleSeparator("--------------");

// ---- user library entries in the menus ----
GEMItem* menuItemUserTuning[LIB_MAX_ENTRIES];
GEMItem* menuItemUserLayout[LIB_MAX_ENTRIES];
GEMItem* menuItemUserScale[LIB_MAX_ENTRIES];
GEMItem* menuItemUserPreset[LIB_MAX_ENTRIES];
char userTuningLabels[LIB_MAX_ENTRIES][NAME_FIELD_LEN + 1];
char userLayoutLabels[LIB_MAX_ENTRIES][NAME_FIELD_LEN + 1];
char userScaleLabels[LIB_MAX_ENTRIES][NAME_FIELD_LEN + 1];
char userPresetLabels[LIB_MAX_ENTRIES][NAME_FIELD_LEN + 1];

void userTuningSelected(GEMCallbackData callbackData) {
  if (!loadLibraryEntry(LibType::Tuning, (uint8_t)callbackData.valInt)) return;
  clearLoadedPreset();
  scaleState.setAll();
  rebuildRuntimeStateFromCurrentSelection();
  refreshLayoutCreatorLabels();
  refreshColorDegreeLabels();
  refreshScaleDegreeLabels();
  menuHome();
}
void userLayoutSelected(GEMCallbackData callbackData) {
  if (!loadLibraryEntry(LibType::Layout, (uint8_t)callbackData.valInt)) return;
  clearLoadedPreset();
  updateLayoutAndRotate();
  refreshLayoutCreatorLabels();
  menuHome();
}
void userScaleSelected(GEMCallbackData callbackData) {
  if (!loadLibraryEntry(LibType::Scale, (uint8_t)callbackData.valInt)) return;
  applyScale();
  refreshScaleDegreeLabels();
  menuHome();
}
void userPresetSelected(GEMCallbackData callbackData) {
  if (!loadLibraryEntry(LibType::Preset, (uint8_t)callbackData.valInt)) return;
  loadedPresetIndex = callbackData.valInt;
  scaleState.setAll();  // presets carry no scale; drop the old tuning's mask
  // records carry their own Gral parameters, so no regeneration --
  // just rebuild the runtime and sync every label/widget from state
  rebuildRuntimeStateFromCurrentSelection();
  colorMode = CUSTOM_COLOR_MODE;  // show the preset's saved colors
  settings[static_cast<uint8_t>(SettingKey::ColorMode)] = colorMode;
  setLEDcolorCodes();
  refreshLayoutCreatorLabels();
  refreshColorDegreeLabels();
  refreshScaleDegreeLabels();
  menuHome();
}
void refreshUserLibraryMenuItems() {
  for (uint8_t i = 0; i < LIB_MAX_ENTRIES; i++) {
    snprintf(userTuningLabels[i], sizeof(userTuningLabels[i]), "%s",
             libraryEntryName(LibType::Tuning, i));
    menuItemUserTuning[i]->hide(i >= libraryCount(LibType::Tuning));
    snprintf(userLayoutLabels[i], sizeof(userLayoutLabels[i]), "%s",
             libraryEntryName(LibType::Layout, i));
    menuItemUserLayout[i]->hide(i >= libraryCount(LibType::Layout));
    snprintf(userScaleLabels[i], sizeof(userScaleLabels[i]), "%s",
             libraryEntryName(LibType::Scale, i));
    menuItemUserScale[i]->hide(i >= libraryCount(LibType::Scale));
    snprintf(userPresetLabels[i], sizeof(userPresetLabels[i]), "%s",
             libraryEntryName(LibType::Preset, i));
    menuItemUserPreset[i]->hide(i >= libraryCount(LibType::Preset));
  }
}

void createLayoutCreatorMenuItems() {
  for (int d = 0; d < MAX_SCALE_DIVISIONS; d++) {
    menuItemColorDegree[d] = new GEMItem(colorDegreeLabels[d], colorDegreeSelected, d);
    menuPageColorDegrees.addMenuItem(*menuItemColorDegree[d]);
    menuItemScaleDegree[d] = new GEMItem(scaleDegreeLabels[d], scaleDegreeToggled, d);
    menuPageScaleDegrees.addMenuItem(*menuItemScaleDegree[d]);
  }
  for (int g = 0; g < MAX_COLOR_GROUPS; g++) {
    menuItemColorGroup[g] = new GEMItem(colorGroupLabels[g], colorGroupSelected, g);
    menuPageGralCombo.addMenuItem(*menuItemColorGroup[g]);
  }
  for (uint8_t i = 0; i < LIB_MAX_ENTRIES; i++) {
    menuItemUserTuning[i] = new GEMItem(userTuningLabels[i], userTuningSelected, (int)i);
    menuPageTuning.addMenuItem(*menuItemUserTuning[i]);
    menuItemUserLayout[i] = new GEMItem(userLayoutLabels[i], userLayoutSelected, (int)i);
    menuPageLayout.addMenuItem(*menuItemUserLayout[i]);
    menuItemUserScale[i] = new GEMItem(userScaleLabels[i], userScaleSelected, (int)i);
    menuPageScales.addMenuItem(*menuItemUserScale[i]);
    menuItemUserPreset[i] = new GEMItem(userPresetLabels[i], userPresetSelected, (int)i);
    menuPageLayoutCreator.addMenuItem(*menuItemUserPreset[i]);
  }
  // refreshLayoutCreatorLabels also initializes the combo page's
  // field visibility and the equivalence label (via the widget sync)
  refreshLayoutCreatorLabels();
  refreshColorDegreeLabels();
  refreshScaleDegreeLabels();
  refreshUserLibraryMenuItems();
}

/*
    The procedure below builds menu items for tuning,
    layout, scales, and keys based on what's preloaded.
    We already declared arrays of menu item objects earlier.
    Now we cycle through those arrays, and create GEMItem objects for
    each index. What's nice about doing this in an array is,
    we do not have to assign a variable name to each object; we just
    refer to it by its index in the array.

    The constructor "new GEMItem" is populated with the different
    variables in the preset objects we defined earlier.
    Then the menu item is added to the associated page.
    The item must be entered with the asterisk operator
    because an array index technically returns an address in memory
    pointing to the object; the addMenuItem procedure wants
    the contents of that item, which is what the * beforehand does.
  */
void createTuningMenuItems() {
  for (byte T = 0; T < TUNINGCOUNT; T++) {
    menuItemTuning[T] = new GEMItem(factoryTunings[T].name, changeTuning, T);
    menuPageTuning.addMenuItem(*menuItemTuning[T]);
  }
}
void createLayoutMenuItems() {
  for (byte L = 0; L < layoutCount; L++) {  // create pointers to all layouts
    menuItemLayout[L] = new GEMItem(layoutOptions[L].name.c_str(), changeLayout, L);
    menuPageLayout.addMenuItem(*menuItemLayout[L]);
  }
  showOnlyValidLayoutChoices();
}
void createScaleMenuItems() {
  for (int S = 0; S < scaleCount; S++) {  // create pointers to all scale items, filter them as you go
    menuItemScales[S] = new GEMItem(scaleOptions[S].name.c_str(), changeScale, S);
    menuPageScales.addMenuItem(*menuItemScales[S]);
  }
  showOnlyValidScaleChoices();
}

// Slot labels show the stored profile names ("3:My Setup").
void refreshProfileMenuLabels() {
  for (uint8_t i = 0; i < PROFILE_COUNT; ++i) {
    snprintf(saveProfileLabels[i], sizeof(saveProfileLabels[i]), "%u:%s",
             static_cast<unsigned>(i), profileRecords[i].name);
    snprintf(loadProfileLabels[i], sizeof(loadProfileLabels[i]), "%u:%s",
             static_cast<unsigned>(i), profileRecords[i].name);
  }
}

void createProfileMenuItems() {
  refreshProfileMenuLabels();
  for (uint8_t i = 0; i < PROFILE_COUNT; ++i) {
    menuItemSaveProfile[i] = new GEMItem(saveProfileLabels[i], saveProfileMenu, i);
    menuPageSave.addMenuItem(*menuItemSaveProfile[i]);
  }
  for (uint8_t i = 0; i < PROFILE_COUNT; ++i) {
    menuItemLoadProfile[i] = new GEMItem(loadProfileLabels[i], loadProfileMenu, i);
    menuPageLoad.addMenuItem(*menuItemLoadProfile[i]);
  }
}

void createSynthPresetMenuItems() {
  for (uint8_t i = 0; i < SYNTH_PRESET_COUNT; ++i) {
    snprintf(saveSynthPresetLabels[i], sizeof(saveSynthPresetLabels[i]), "Slot %u", static_cast<unsigned>(i + 1));
    menuItemSaveSynthPreset[i] = new GEMItem(saveSynthPresetLabels[i], saveSynthPresetMenu, i);
    menuPageSynthPresetSave.addMenuItem(*menuItemSaveSynthPreset[i]);
  }
  for (uint8_t i = 0; i < SYNTH_PRESET_COUNT; ++i) {
    snprintf(loadSynthPresetLabels[i], sizeof(loadSynthPresetLabels[i]), "Slot %u", static_cast<unsigned>(i + 1));
    menuItemLoadSynthPreset[i] = new GEMItem(loadSynthPresetLabels[i], loadSynthPresetMenu, i);
    menuPageSynthPresetLoad.addMenuItem(*menuItemLoadSynthPreset[i]);
  }
}

void setupTuningMenuPage() {
  menuPageTuning.addMenuItem(menuItemTuningNowDetail);
  menuPageTuning.addMenuItem(menuItemTuningSeparator);
  createTuningMenuItems();
  menuPageTuning.addMenuItem(menuItemToggleDynamicJI);
  menuPageTuning.addMenuItem(menuItemToggleJI_BPM);
  menuPageTuning.addMenuItem(menuItemSetJI_BPM);
  menuPageTuning.addMenuItem(menuItemSetJI_BPM_Multiplier);
  // named user tunings are appended by createLayoutCreatorMenuItems()
}

void setupLayoutMenuPage() {
  menuPageLayout.addMenuItem(menuItemLayoutNowDetail);
  addPreviewMenuItem(menuPageLayout, menuItemStepsAcross, previewLayoutStepsAcross);
  addPreviewMenuItem(menuPageLayout, menuItemStepsDnLeft, previewLayoutStepsDnLeft);
  menuPageLayout.addMenuItem(menuItemLayoutSaveAs);
  menuPageLayout.addMenuItem(menuItemLayoutSeparator);
  createLayoutMenuItems();
  menuPageLayout.addMenuItem(mirrorLeftRightGEMItem);
  menuPageLayout.addMenuItem(mirrorUpDownGEMItem);
  menuPageLayout.addMenuItem(menuItemSelectLayoutRotation);
}

// The combined Gral editor: tuning period fields, lattice fields,
// then the group colors (the group item pool is appended after the
// separator by createLayoutCreatorMenuItems()).
void setupGralComboMenuPage() {
  addPreviewMenuItem(menuPageGralCombo, menuItemPeriodMode, previewCreateMode);
  addPreviewMenuItem(menuPageGralCombo, menuItemCreateNumer, previewCreateNumer);
  addPreviewMenuItem(menuPageGralCombo, menuItemCreateDenom, previewCreateDenom);
  addPreviewMenuItem(menuPageGralCombo, menuItemCreateCents, previewCreateCents);
  addPreviewMenuItem(menuPageGralCombo, menuItemCreateFine, previewCreateFine);
  menuPageGralCombo.addMenuItem(menuItemPeriodEquiv);
  addPreviewMenuItem(menuPageGralCombo, menuItemCreateNotes, previewCreateNotes);
  addPreviewMenuItem(menuPageGralCombo, menuItemGralGenerator, previewGralGenerator);
  addPreviewMenuItem(menuPageGralCombo, menuItemGralNaturals, previewGralNaturals);
  addPreviewMenuItem(menuPageGralCombo, menuItemGralOffset, previewGralOffset);
  menuPageGralCombo.addMenuItem(menuItemGralColorsSeparator);
}

void setupLayoutCreatorMenuPage() {
  menuPageMain.addMenuItem(menuGotoLayoutCreator);
  menuPageLayoutCreator.addMenuItem(menuGotoGralCombo);
  menuPageLayoutCreator.addMenuItem(menuGotoTuning);
  menuPageLayoutCreator.addMenuItem(menuGotoLayout);
  menuPageLayoutCreator.addMenuItem(menuGotoLCColor);
  menuPageLayoutCreator.addMenuItem(menuItemRotateLayoutMain);
  menuPageLayoutCreator.addMenuItem(menuItemRotateScreen);
  menuPageLayoutCreator.addMenuItem(menuItemPresetSave);
  menuPageLayoutCreator.addMenuItem(menuItemPresetDelete);
  menuPageLayoutCreator.addMenuItem(menuItemRootKey);
  menuPageLayoutCreator.addMenuItem(menuItemRootFreq);
  menuPageLayoutCreator.addMenuItem(menuItemPresetSeparator);
  // named user presets are appended by createLayoutCreatorMenuItems()
  setupGralComboMenuPage();
  setupTuningMenuPage();
  setupLayoutMenuPage();
  menuPageLCColor.addMenuItem(menuGotoColorDegrees);
  addPreviewMenuItem(menuPageColorEdit, menuItemColorHue, previewColorHue);
  addPreviewMenuItem(menuPageColorEdit, menuItemColorSat, previewColorSat);
  addPreviewMenuItem(menuPageColorEdit, menuItemColorVal, previewColorVal);
  menuPageColorEdit.addMenuItem(menuItemColorEditDone);
  menuPageRootFreq.addMenuItem(menuItemRootHz);
  menuPageRootFreq.addMenuItem(menuItemRootFine);
}

void setupScalesMenuPage() {
  menuPageMain.addMenuItem(menuGotoScales);
  menuPageScales.addMenuItem(menuGotoScaleCreate);
  menuPageScales.addMenuItem(menuItemScaleLock);
  menuPageScales.addMenuItem(menuItemScaleSeparator);
  createScaleMenuItems();
  // named user scales are appended by createLayoutCreatorMenuItems()
  menuPageScaleCreate.addMenuItem(menuGotoScaleDegrees);
  menuPageScaleCreate.addMenuItem(menuGotoScaleGral);
  menuPageScaleCreate.addMenuItem(menuItemScaleSaveAs);
  menuPageScaleGral.addMenuItem(menuItemGralScaleApply);
}

void setupColorsMenuPage() {
  menuPageMain.addMenuItem(menuGotoColors);
  addPreviewMenuItem(menuPageColors, menuItemColor, previewColor);
  addPreviewMenuItem(menuPageColors, menuItemBright, previewBright);
  addPreviewMenuItem(menuPageColors, menuItemLedCurrentLimit, previewLedCurrentLimit);
  addPreviewMenuItem(menuPageColors, menuItemAnimate, previewAnimate);
  addPreviewMenuItem(menuPageColors, menuItemRestLedLevel, previewRestLedLevel);
  addPreviewMenuItem(menuPageColors, menuItemDimLedLevel, previewDimLedLevel);
}

void setupSynthMenuPage() {
  menuPageMain.addMenuItem(menuGotoSynth);
  menuPageSynth.addMenuItem(menuItemPlayback);
  // menuItemAudioD added here for hardware V1.2
  addPreviewMenuItem(menuPageSynth, menuItemWaveform, previewWaveform);
  addPreviewMenuItem(menuPageSynth, menuItemSynthDrive, previewSynthDrive);
  addPreviewMenuItem(menuPageSynth, menuItemSynthModTarget, previewSynthModTarget);
  addPreviewMenuItem(menuPageSynth, menuItemSynthModAmount, previewSynthModAmount);
  addPreviewMenuItem(menuPageSynth, menuItemSynthVibratoSpeed, previewSynthVibratoSpeed);
  addPreviewMenuItem(menuPageSynth, menuItemEnvelopeAttack, previewEnvelopeAttack);
  addPreviewMenuItem(menuPageSynth, menuItemEnvelopeHold, previewEnvelopeHold);
  addPreviewMenuItem(menuPageSynth, menuItemEnvelopeDecay, previewEnvelopeDecay);
  addPreviewMenuItem(menuPageSynth, menuItemEnvelopeSustain, previewEnvelopeSustain);
  addPreviewMenuItem(menuPageSynth, menuItemEnvelopeRelease, previewEnvelopeRelease);
  menuPageSynth.addMenuItem(menuGotoSynthFx1);
  addPreviewMenuItem(menuPageSynthFx1, menuItemEffectEnvelopeTarget, previewEffectEnvelopeTarget);
  addPreviewMenuItem(menuPageSynthFx1, menuItemEffectEnvelopeAmount, previewEffectEnvelopeAmount);
  addPreviewMenuItem(menuPageSynthFx1, menuItemEffectEnvelopeAttack, previewEffectEnvelopeAttack);
  addPreviewMenuItem(menuPageSynthFx1, menuItemEffectEnvelopeHold, previewEffectEnvelopeHold);
  addPreviewMenuItem(menuPageSynthFx1, menuItemEffectEnvelopeDecay, previewEffectEnvelopeDecay);
  addPreviewMenuItem(menuPageSynthFx1, menuItemEffectEnvelopeSustain, previewEffectEnvelopeSustain);
  addPreviewMenuItem(menuPageSynthFx1, menuItemEffectEnvelopeRelease, previewEffectEnvelopeRelease);
  menuPageSynth.addMenuItem(menuGotoSynthFx2);
  addPreviewMenuItem(menuPageSynthFx2, menuItemEffectEnvelope2Target, previewEffectEnvelope2Target);
  addPreviewMenuItem(menuPageSynthFx2, menuItemEffectEnvelope2Amount, previewEffectEnvelope2Amount);
  addPreviewMenuItem(menuPageSynthFx2, menuItemEffectEnvelope2Attack, previewEffectEnvelope2Attack);
  addPreviewMenuItem(menuPageSynthFx2, menuItemEffectEnvelope2Hold, previewEffectEnvelope2Hold);
  addPreviewMenuItem(menuPageSynthFx2, menuItemEffectEnvelope2Decay, previewEffectEnvelope2Decay);
  addPreviewMenuItem(menuPageSynthFx2, menuItemEffectEnvelope2Sustain, previewEffectEnvelope2Sustain);
  addPreviewMenuItem(menuPageSynthFx2, menuItemEffectEnvelope2Release, previewEffectEnvelope2Release);
  addPreviewMenuItem(menuPageSynth, menuItemArpSpeed, previewArpSpeed);
  addPreviewMenuItem(menuPageSynth, menuItemSynthBPM, previewSynthBPM);
  addPreviewMenuItem(menuPageSynth, menuItemMetronomeMode, previewMetronomeMode);
  addPreviewMenuItem(menuPageSynth, menuItemMetronomeSignature, previewMetronomeSignature);
  menuPageSynth.addMenuItem(menuGotoSynthPresetSave);
  menuPageSynth.addMenuItem(menuGotoSynthPresetLoad);
  createSynthPresetMenuItems();
}

void setupMidiMenuPage() {
  menuPageMain.addMenuItem(menuGotoMIDI);
  menuPageMIDI.addMenuItem(menuItemSelectMIDIChannel);
  menuPageMIDI.addMenuItem(menuItemSelectMPEMode);
  menuPageMIDI.addMenuItem(menuItemMPEpitchBend);
  menuPageMIDI.addMenuItem(menuItemSelectMPELowChannel);
  menuPageMIDI.addMenuItem(menuItemSelectMPEHighChannel);
  menuPageMIDI.addMenuItem(menuItemToggleMPELowPriority);
  menuPageMIDI.addMenuItem(menuItemToggleExtraMPE);
  menuPageMIDI.addMenuItem(menuItemSelectCC74value);
  menuPageMIDI.addMenuItem(menuItemRolandMT32);
  menuPageMIDI.addMenuItem(menuItemGeneralMidi);
}

void setupControlMenuPage() {
  menuPageMain.addMenuItem(menuGotoControl);
  addPreviewMenuItem(menuPageControl, menuItemVelSpeed, previewVelSpeed);
  addPreviewMenuItem(menuPageControl, menuItemPBSpeed, previewPBSpeed);
  addPreviewMenuItem(menuPageControl, menuItemModSpeed, previewModSpeed);
  addPreviewMenuItem(menuPageControl, menuItemPBBehave, previewPBBehave);
  addPreviewMenuItem(menuPageControl, menuItemModBehave, previewModBehave);
  addPreviewMenuItem(menuPageMain, menuItemTransposeSteps, previewTranspose);
}

void setupProfileMenuPages() {
  menuPageMain.addMenuItem(menuGotoSave);
  menuPageSave.addMenuItem(menuItemAutoSave);
  menuPageMain.addMenuItem(menuGotoLoad);
  createProfileMenuItems();
}

void setupAdvancedMenuPage() {
  menuPageMain.addMenuItem(menuGotoAdvanced);
  menuPageAdvanced.addMenuItem(menuItemVersion);
  menuPageAdvanced.addMenuItem(menuItemHardware);
  menuPageAdvanced.addMenuItem(menuItemRotary);
  menuPageAdvanced.addMenuItem(menuItemDisplayPlayedNotes);
  menuPageAdvanced.addMenuItem(menuItemBootAnimation);
  // menuPageAdvanced.addMenuItem(menuItemWheelAlt); // not sure why we have this, so I'm hiding it for now
  menuPageAdvanced.addMenuItem(menuItemResetDefaults);
  menuPageAdvanced.addMenuItem(menuItemUSBBootloader);
  menuPageAdvanced.addMenuItem(menuItemDebug);
  menuPageAdvanced.addMenuItem(menuItemISRProfile);
  addPreviewMenuItem(menuPageAdvanced, menuItemLedTest, previewLedTest);
}

void setupMenu() {
  initTransposeOptions();
  menu.setSplashDelay(0);
  menu.init();
  menu.invertKeysDuringEdit(true);  // Invert rotary direction when editing a value
  /*
      addMenuItem procedure adds that GEM object to the given page.
      The menu items appear in the order they are added.
      To change the order of the menu, change the order in the code below.
    */
  setupLayoutCreatorMenuPage();
  setupScalesMenuPage();
  createLayoutCreatorMenuItems();  // degree/group/library pools appended last
  setupColorsMenuPage();
  setupSynthMenuPage();
  setupMidiMenuPage();
  setupControlMenuPage();
  setupProfileMenuPages();
  setupAdvancedMenuPage();
}
void setupGFX() {
  u8g2.begin();                      // Menu and graphics setup
  u8g2.setBusClock(1000000);         // Speed up display
  u8g2.setContrast(CONTRAST_AWAKE);  // Set contrast
  sendToLog("U8G2 graphics initialized.");
}
void screenSaver() {
  if (noteOverlayTemporaryWake) {
    if (screenSaverOn) {
      screenSaverOn = 0;
      u8g2.setContrast(CONTRAST_AWAKE);
    }
    return;
  }

  if (screenTime <= screenSaverTimeout) {
    screenTime = screenTime + lapTime;
    if (screenSaverOn) {
      screenSaverOn = 0;
      u8g2.setContrast(CONTRAST_AWAKE);
    }
  } else {
    if (!screenSaverOn) {
      screenSaverOn = 1;
      u8g2.setContrast(CONTRAST_SCREENSAVER);
      u8g2.clear();
    }
  }
}

// @interface
/*
    This section of the code handles reading
    the rotary knob and physical hex buttons.

    Documentation:
      Rotary knob code derived from:
        https://github.com/buxtronix/arduino/tree/master/libraries/Rotary
    Copyright 2011 Ben Buxton. Licenced under the GNU GPL Version 3.
    Contact: bb@cactii.net

    when the mechanical rotary knob is turned,
    the two pins go through a set sequence of
    states during one physical "click", as follows:
      Direction          Binary state of pin A\B
      Counterclockwise = 1\1, 0\1, 0\0, 1\0, 1\1
      Clockwise        = 1\1, 1\0, 0\0, 0\1, 1\1

    The neutral state of the knob is 1\1; a turn
    is complete when 1\1 is reached again after
    passing through all the valid states above,
    at which point action should be taken depending
    on the direction of the turn.

    The variable rotaryState stores all of this
    data and refreshes it each loop of the 2nd processor.
      Value    Meaning
      0, 4     Knob is in neutral state
      1, 2, 3  CCW turn state 1, 2, 3
      5, 6, 7  CW  turn state 1, 2, 3
      8, 16    Completed turn CCW, CW
  */
constexpr byte ROT_PIN_A = 20;
constexpr byte ROT_PIN_B = 21;
constexpr byte ROT_PIN_C = 24;
byte rotaryState = 0;
const byte rotaryStateTable[8][4] = {
  { 0, 5, 1, 0 }, { 2, 0, 1, 0 }, { 2, 3, 1, 0 }, { 2, 3, 0, 8 }, { 0, 5, 1, 0 }, { 6, 5, 0, 0 }, { 6, 5, 7, 0 }, { 6, 0, 7, 16 }
};
byte storeRotaryTurn = 0;
bool rotaryButtonPressed = false;
constexpr uint64_t ROTARY_PANIC_HOLD_MICROS = 2000000ULL;  // 2 seconds
uint64_t rotaryPressStart = 0;
bool rotaryPanicLatched = false;
bool rotaryPanicSuppressClick = false;

void RAM_FUNC(readHexes)() {

  // Optimized button reading using SIO registers - much faster!
  for (byte r = 0; r < ROWCOUNT; r++) {       // Iterate through each row via the multiplexer.
    sio_hw->gpio_clr = multiplexerMask;       // Set all multiplexer pins to LOW.
    sio_hw->gpio_set = rowSelectMask[r];      // Set the current row's select pins HIGH.
    busy_wait_us_32(12);                      // Allow the row selection to settle without blocking interrupts.
    uint32_t a = sio_hw->gpio_in;             // Reads all GPIO pins at once into a variable
    uint32_t b = sio_hw->gpio_in;             // optional second sample
    uint32_t stable = a & b;                  // double-sample filtering to reduce noise
    uint16_t base = r * COLCOUNT;             // base index for this row - less multiplication in the loop
    for (byte c = 0; c < COLCOUNT; ++c) {     // Now iterate through each of the column pins
      byte i = base + c;                      // index of this button
      bool didYouPressHex = ((stable & columnMasks[c]) == 0); // check if this column pin is LOW
      h[i].interpBtnPress(didYouPressHex);    // interpret the button press as new press, held, released, or inactive
      if (h[i].btnState == BTN_STATE_NEWPRESS) {
        h[i].timePressed = runTime;  // log the time
      }
    }
  }

  for (byte i = 0; i < BTN_COUNT; i++) {  // For all buttons in the deck
    switch (h[i].btnState) {
      case BTN_STATE_NEWPRESS:  // just pressed
        if (activeModal == ModalKind::KeyCapture) {
          keyCaptureButtonEvent(i, true);  // swallow the press; no note output
        } else if (delegatedControl) {
          delegatedButtonEvent(i, true);
        } else if (h[i].isCmd) {
          cmdOn(i);
        } else if (h[i].inScale || (!scaleLock)) {
          tryMIDInoteOn(i);
          trySynthNoteOn(i);
        }
        break;
      case BTN_STATE_RELEASED:  // just released
        if (activeModal == ModalKind::KeyCapture) {
          keyCaptureButtonEvent(i, false);
        } else if (delegatedControl) {
          delegatedButtonEvent(i, false);
        } else if (h[i].isCmd) {
          cmdOff(i);
        } else if (h[i].inScale || (!scaleLock)) {
          tryMIDInoteOff(i);
          trySynthNoteOff(i);
        }
        break;
      case BTN_STATE_HELD:  // held
        break;
      default:  // inactive
        break;
    }
  }
}
void RAM_FUNC(updateWheels)() {
  if (delegatedControl) {
    return;
  }
  velWheel.setTargetValue();
  bool upd = velWheel.updateValue(runTime);
  if (upd) {
    sendToLog("vel became " + std::to_string(velWheel.curValue));
  }
  if (toggleWheel) {
    pbWheel.setTargetValue();
    upd = pbWheel.updateValue(runTime);
    if (upd) {
      sendMIDIpitchBendToCh1();
      updateSynthWithNewFreqs();
    }
  } else {
    modWheel.setTargetValue();
    upd = modWheel.updateValue(runTime);
    if (upd) {
      sendMIDImodulationToCh1();
    }
  }
}
void setupRotary() {
  pinMode(ROT_PIN_A, INPUT_PULLUP);
  pinMode(ROT_PIN_B, INPUT_PULLUP);
  pinMode(ROT_PIN_C, INPUT_PULLUP);
}
void RAM_FUNC(readKnob)() {
  byte encoderPhase = (digitalRead(ROT_PIN_B) << 1) | digitalRead(ROT_PIN_A);
  rotaryState = rotaryStateTable[rotaryState & 7][encoderPhase];
  if (rotaryState & 24) {
    storeRotaryTurn = rotaryState;
  }
}
void dealWithRotary() {
  bool buttonPressed = (digitalRead(ROT_PIN_C) == LOW);
  bool justPressed = (!rotaryButtonPressed && buttonPressed);
  bool justReleased = (rotaryButtonPressed && !buttonPressed);

  if (justPressed) {
    rotaryPressStart = runTime;
    rotaryPanicLatched = false;
  } else if (buttonPressed && (rotaryPressStart != 0) && (!rotaryPanicLatched)) {
    if ((runTime - rotaryPressStart) >= ROTARY_PANIC_HOLD_MICROS) {
      panicStopOutput();
      rotaryPanicLatched = true;
      rotaryPanicSuppressClick = true;
    }
  }

  if (screenSaverOn) {
    // While the display is asleep, the first knob input only wakes it --
    // it must not reach the menu or a modal editor. A completed turn or a
    // button release counts as that wake gesture and is consumed here.
    // (The 2 s panic hold above still works blind, for stuck notes.)
    if (justReleased || storeRotaryTurn != 0) {
      screenTime = 0;       // wake on the next screenSaver() pass
      storeRotaryTurn = 0;  // consume the turn without applying it
    }
  } else if (activeModal != ModalKind::None) {
    // an open modal editor swallows all input the panic hold didn't take
    if (justReleased && !rotaryPanicSuppressClick) {
      modalHandleKey(MODAL_OK);
      screenTime = 0;
    }
    if (storeRotaryTurn != 0) {
      bool turnIsClockwise = (storeRotaryTurn == 8);
      modalHandleKey(rotaryInvert
                       ? (turnIsClockwise ? MODAL_DOWN : MODAL_UP)
                       : (turnIsClockwise ? MODAL_UP : MODAL_DOWN));
      storeRotaryTurn = 0;
      screenTime = 0;
    }
  } else if (menu.readyForKey()) {
    if (justReleased && !rotaryPanicSuppressClick) {
      menu.registerKeyPress(GEM_KEY_OK);
      screenTime = 0;
    }
    if (storeRotaryTurn != 0) {
      bool turnIsClockwise = (storeRotaryTurn == 8);
      menu.registerKeyPress(rotaryInvert
                              ? (turnIsClockwise ? GEM_KEY_DOWN : GEM_KEY_UP)
                              : (turnIsClockwise ? GEM_KEY_UP : GEM_KEY_DOWN));
      storeRotaryTurn = 0;
      screenTime = 0;
    }
  }

  if (justReleased || !buttonPressed) {
    rotaryPressStart = 0;
    rotaryPanicLatched = false;
  }

  if (rotaryPanicSuppressClick && !buttonPressed && !rotaryButtonPressed) {
    rotaryPanicSuppressClick = false;
  }

  rotaryButtonPressed = buttonPressed;
}

void setupHardware() {
  if (Hardware_Version == HARDWARE_V1_2) {
    midiD = MIDID_USB | MIDID_SER;
    if (!audioMenuItemInserted) {
      menuPageSynth.addMenuItem(menuItemAudioD, 2);
      audioMenuItemInserted = true;
    }
  }
  syncAudioDestinationToRuntime();
}

// @mainLoop
/*
    An Arduino program runs
    the setup() function once, then
    runs the loop() function on repeat
    until the machine is powered off.

    The RP2040 has two identical cores.
    Anything called from setup() and loop()
    runs on the first core.
    Anything called from setup1() and loop1()
    runs on the second core.

    On the HexBoard, the second core is
    dedicated to two timing-critical tasks:
    running the synth emulator, and tracking
    the rotary knob inputs.
    Everything else runs on the first core.
  */
void setup() {
#if (OVERCLOCK_KHZ > 0)
  // Raise the core voltage before the clock: the overclock at default
  // voltage is electrically unstable once the piezo PWM is switching.
  vreg_set_voltage(OVERCLOCK_VREG);
  delayMicroseconds(1000);  // let the regulator settle
  set_sys_clock_khz(OVERCLOCK_KHZ, true);
#endif
#if (defined(ARDUINO_ARCH_MBED) && defined(ARDUINO_ARCH_RP2040))
  TinyUSB_Device_Init(0);  // Manual begin() is required on core without built-in support for TinyUSB such as mbed rp2040
#endif
  irq_set_enabled(ALARM_IRQ, false);
  setupMIDI();
  // Give the USB stack time to complete enumeration before any flash
  // operations (which disable interrupts and starve the USB IRQ handler).
  // Timeout after 2 s so the board still boots when no USB host is present.
  {
    unsigned long usbWaitStart = millis();
    while (!TinyUSBDevice.mounted() && (millis() - usbWaitStart < 2000)) {
      delay(1);
    }
  }
  setupFileSystem();
  reportLastFault();  // report any hard fault captured before the last reboot
  Wire.setSDA(SDAPIN);
  Wire.setSCL(SCLPIN);
  setupPins();
  setupGrid();
  detectHardwareVersion();
  load_profiles();
  load_synth_presets();
  setupLEDs();
  setupGFX();
  setupRotary();
  setupMenu();
  setupHardware();
  syncSettingsToRuntime();
  recomputePitchBendFactor();
  gralSelfTest();  // no-op unless serial debug is enabled
  runBootLedSelfCheck();
}
void loop() {        // run on first core
  timeTracker();     // Time tracking functions
  processEnvelopeReleases();
  retryPendingReleases();
  screenSaver();     // Reduces wear-and-tear on OLED panel
  readHexes();       // Read and store the digital button states of the scanning matrix
  arpeggiate();      // arpeggiate if synth mode allows it
  runMetronome();    // metronome beep/flash modes share the synth tempo
  updateWheels();    // deal with the pitch/mod wheel
  processIncomingMIDI();  // respond to external MIDI input
  checkSysExTransferTimeout();  // abort stalled library uploads
  animateLEDs();     // deal with animations
  if (!shouldDeferMidiInLedRefresh()) {
    lightUpLEDs();   // refresh LEDs
  }
  dealWithRotary();  // deal with menu
  drawModalScreen(); // full-screen modal editors (name/number entry, key capture)
  drawPlayedNotesOverlay(); // shows the notes of keys pressed on the screen
  checkAndAutoSave();  // save settings
}
void setup1() {  // set up on second core
  setupSynth(PIEZO_PIN, PIEZO_SLICE);
  setupSynth(AJACK_PIN, AJACK_SLICE);
}
void loop1() {  // run on second core
  if (delegatedControl) {
    processIncomingMIDIDelegated();
  }
  readKnob();
}
