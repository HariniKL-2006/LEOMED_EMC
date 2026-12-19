/*
 * =====================================================================
 *  LEO MED  -  Portable negative-pressure wound therapy controller
 * ---------------------------------------------------------------------
 *  Modes    : PRESVAA (continuous)   PRESVAAi (intermittent)
 *             FRESVAA (vacuum + fluid instillation)
 *  MCU      : ESP32-S3-WROOM-1U-N16R8
 *             Arduino-ESP32 core 2.0.x (built with 2.0.14) or 3.x
 *  Display  : Nextion Intelligent NX4827P043_011 on UART1, 9600 8N1,
 *             through the TXS0104E level shifter (OE = LEN = IO9)
 *  Firmware : 3.0  (EMC test build: watchdog, display handshake,
 *             4 kHz windowed pressure sampling, plausibility checks,
 *             EMC test modes, event log, self-test;
 *             NO new HMI pages; 2.3: the firmware draws no text on the display)
 *
 *  ===== FIRMWARE 3.1 (bug fixes; changes are marked "3.1") =====
 *    1. SET while the battery is low: the start was refused but the therapy
 *       stayed saved as running, so a later restart could start the pump by
 *       itself. A refused start now saves "stopped".
 *    2. Load profiles: the log is now saved to flash while the test loads run
 *       (in "load 1" the fluid pump never stops, so it was never saved).
 *    3. A flash write that delays a task no longer triggers the next early save.
 *    4. Load profile + sensor fault / over-vacuum: buzzer no longer stays on.
 *    5. A fast over-vacuum stop now also triggers the early log save; the
 *       saved log shows the right firmware number.
 *
 *  ===== FIRMWARE 3.0 =====
 *  Two sketches from ONE source, they differ only in BUILD_PROFILE (section 0):
 *    LeoMed_NPWT_FW3_1_BENCH : serial debug text + all test commands
 *    LeoMed_NPWT_FW3_1_EMC   : sends NOTHING on the debug UART. Type "dump" +
 *                              Enter (115200 Bd) and it prints everything it
 *                              has stored, once. "load 0|1|2" starts / stops a
 *                              test load profile without printing anything.
 *  Every 3.0 change is marked "3.0" in a comment where it is made.
 *    1. Pressure window: a 1 ms block counts only with exactly 4 valid
 *       samples; the window must be full (100 ms) after start-up / sampler
 *       restart; >= 75 % valid blocks and >= 60 % in EACH 20 ms part.
 *    2. Independent FAST over-vacuum path (every 10 ms, median of the last
 *       8 ms): pump off within ~30 ms of a real over-vacuum.
 *    3. Battery logic of the Leo Med ST7789 device: raw ADC thresholds
 *       2774 (low / 0 %), 2960 (recover), 3699 (100 %), charger input IO16,
 *       EMA filter, measured all the time (also with the pumps running).
 *       Battery low -> therapy stopped and the saved run state cleared
 *       (EEPROM), so it does NOT restart after switch-off; starts refused
 *       until the battery recovers or the charger is connected.
 *    4. After ANY reset the saved therapy is resumed (only corrupted settings
 *       prevent it). A missing pressure reading only pauses the pump; it no
 *       longer cancels the therapy.
 *    5. Test load profiles ("load 1" = everything on, "load 2" = 30 s ON/OFF
 *       cycle with maximum load) for the EMC lab; they survive resets.
 *    6. Display: the countdown task no longer blocks itself (pauses go into
 *       the sender queue); flash-save timing bug fixed; "adc" no longer
 *       steals battery bursts.
 *
 *  New in 2.5 (against 2.4-EMC, which stays in ../LeoMed_NPWT_FW2_4_EMC/).
 *  Every 2.5 change is marked "2.5" in a comment where it is made.
 *    1. Two build profiles only: BENCH (commands) and EMC (prints nothing).
 *       EMC test modes, EMC_LAB / RELEASE profiles and telemetry removed.
 *    2. Pressure window: no more glitch at the 71.6 min wrap of the us clock.
 *    3. A critical touch (SET, PRIME) is used only if the display really
 *       shows that page ("get dp"): one corrupted byte cannot start a pump.
 *    4. Flash log keeps two slots ("last" + "prev"): a power cycle no longer
 *       overwrites the evidence of the session before.
 *    5. Restart race closed: after a restart is decided, MainControl writes
 *       no output any more (shuttingDown).
 *    6. Display commands built with snprintf (no String heap churn).
 *    7. Tare at boot refused if it differs > 40 mV from the saved atmosphere
 *       (line not vented); readings > atmosphere + 150 mV are invalid.
 *    8. Battery: read inside the pressure sampler (one task owns the ADC,
 *       no ADC1/ADC2 clash), factory-calibrated mV, stronger filtering.
 *    9. Any new fault -> log saved to flash within ~2 s (in a pumps-off window).
 *   10. Self-test feeds the watchdog after every test line.
 *
 *  New in 2.4 (against 2.3-EMC, which stays in ../LeoMed_NPWT_FW2_3_EMC/):
 *    a. EMC_LAB build prints NOTHING on the debug UART (no start-up or error
 *       text); only after a POWER-ON reset is the saved log printed once.
 *    b. EMC mode 3 (worst case) loads everything: vacuum pump, fluid pump,
 *       buzzer (short pulses), display (full backlight + value traffic).
 *       New EMC mode 4: repeatable 30 s load cycle with pump ON/OFF
 *       transitions and maximum load (both pumps + buzzer).
 *    c. Recorded: sampler overruns / missed samples / repeated overruns,
 *       missed control deadlines, per-task scheduling delays, PWM frequency
 *       and duty deviations, flash-write duration and its effect on control.
 *    d. Defined safe states: display link lost -> PRIME off (therapy keeps
 *       running under control); sensor fault -> vacuum AND fluid pump off
 *       (fluid time frozen); any restart -> outputs safe (shutdown handler).
 *    e. Every fault during an EMC test mode -> "EMC-TEST-FAULT" in the log,
 *       saved to flash within ~2 s.
 *    f. Diagnostic flash writes are timed right after a control step and
 *       measured; test modes cannot exist in RELEASE (#error + static_assert).
 *
 *  New in 2.3 (against 2.2-EMC, which stays in ../LeoMed_NPWT_FW2_2_EMC/):
 *    1. END: held 5 s continuously. NOTHING is drawn on the display (no popup,
 *       no box, no countdown, no bar). The finger must stay ON the button
 *       (x and y read from the display), a release event cancels at once,
 *       a stop needs >= 15 real position answers, a second stop sequence is
 *       locked out for 3 s.
 *    0. Buzzer ONLY for the clinical alarm "set pressure not reached / not
 *       held for 60 s". Sensor, display, settings, plausibility and battery
 *       faults are logged but do not sound. No EMC boot-selection beeps and no
 *       buzzer in the EMC worst-case mode. The firmware draws NO text on the
 *       display (diagnostics strip removed). Pressure sensor read on IO5
 *       (OPPD, LMV321 buffer output). Display values sent only on change.
 *    2. Build profiles: EMC_LAB has no serial commands and no telemetry (no
 *       cable in the chamber); its event log and counters are saved to flash
 *       every minute and printed at the next boot. Debug text only in BENCH.
 *       #error guards: test code cannot be compiled into RELEASE.
 *    3. Touch guard: duplicated touch frames are dropped; a therapy SET or
 *       PRIME press inside a noise burst on the display cable is refused.
 *    4. Saved settings carry a checksum; the atmosphere calibration a check
 *       word. A therapy is resumed after a reset only after a safety check
 *       (settings, outputs safe, valid pressure reading, no over-vacuum).
 *    5. Pressure sampler restarted if it stalls; ADC saturation counted.
 *    6. Pump PWM checked every second (1 kHz, duty) and set up again if wrong.
 *    7. Brown-out resets classified (battery low / supply dip), counted in EEPROM.
 *    8. Battery: implausible readings refused; low-battery technical alarm;
 *       critical-battery action prepared but OFF until engineering approval.
 *    9. MS switch debounced; task timing, heap and stack watched in all builds;
 *       UART short writes counted.
 *
 *  What changed against the previous firmware: README_EMC_FIRMWARE.md
 *  Matching changes needed in the Nextion Editor:  NEXTION_HMI_CHANGES.md
 *  Full explanation + test plan:                   EMC_Firmware_2.3_Report.pdf
 *
 *  Files of this sketch
 *    LeoMed_NPWT_FW3_1_<BENCH|EMC>.ino  this file: hardware, tasks, therapy, display link
 *    emc_core.h                 pure logic (filters, parser, event log, END hold,
 *                               page memory, self-tests). The same file is
 *                               tested on a PC: ../host_tests/host_tests_fw25.cpp
 *
 *  The ITEAD Nextion library is NOT needed: section 13 is a small link
 *  layer that parses the display's frames itself.
 * =====================================================================
 */

#include <Arduino.h>
#include <EEPROM.h>
#include <esp_arduino_version.h>
#include <stddef.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "esp_task_wdt.h"
#include "esp_system.h"
#include "esp_attr.h"
#include "esp_timer.h"
#include "driver/gpio.h"
#if ESP_ARDUINO_VERSION_MAJOR < 3
#include "driver/adc.h"
#include "esp_adc_cal.h"
#include "soc/gpio_sig_map.h"
#endif
#include "emc_core.h"

// =====================================================================
//  0. BUILD OPTIONS  (3.0: TWO sketches, ONE source)
//     BUILD_BENCH : test bench. Debug text + serial test commands (help).
//     BUILD_EMC   : EMC lab and normal use. NOTHING is sent on the debug
//                   UART, except once after the input "dump" (all stored
//                   data). "load 0|1|2" selects a test load profile silently.
//     The two sketch folders contain the same code; only the default
//     BUILD_PROFILE below differs. A -DBUILD_PROFILE=... on the command
//     line overrides it.
// =====================================================================
#define BUILD_BENCH    0
#define BUILD_EMC      1
#ifndef BUILD_PROFILE
#define BUILD_PROFILE  BUILD_BENCH   // THIS FOLDER = the BENCH sketch
#endif

#define FW_VERSION             "3.1"
#if BUILD_PROFILE == BUILD_EMC
#define EMC_TEST_COMMANDS      0   // no command set (only "dump" and "load")
#define EMC_INJECT             0   // no fault injection
#define EMC_DEBUG_LOG          0   // no debug text
#define EMC_SERIAL_OUT         0   // no start-up / error text
#define EMC_PERSIST_LOG        1   // log + counters saved to flash (pumps off)
#define FW_PROFILE_NAME        "EMC"
#elif BUILD_PROFILE == BUILD_BENCH
#define EMC_TEST_COMMANDS      1
#define EMC_INJECT             1
#define EMC_DEBUG_LOG          1
#define EMC_SERIAL_OUT         1
#define EMC_PERSIST_LOG        1
#define FW_PROFILE_NAME        "BENCH"
#else
#error "BUILD_PROFILE must be BUILD_BENCH (0) or BUILD_EMC (1)"
#endif
#pragma message("Leo Med firmware " FW_VERSION ", build profile: " FW_PROFILE_NAME)
#if BUILD_PROFILE == BUILD_EMC && (EMC_TEST_COMMANDS || EMC_INJECT || EMC_DEBUG_LOG || EMC_SERIAL_OUT)
#error "EMC build with a test / debug / serial function switched on"
#endif
#define EMC_BOOT_DUMP          (EMC_PERSIST_LOG && EMC_SERIAL_OUT)   // saved log printed at boot (BENCH only)
#if EMC_PERSIST_LOG
#include <Preferences.h>
#endif

#if EMC_DEBUG_LOG
#define LOGF(...)  Serial.printf(__VA_ARGS__)
#define LOGLN(x)   Serial.println(x)
#else
#define LOGF(...)  do { if (0) Serial.printf(__VA_ARGS__); } while (0)
#define LOGLN(x)   do { if (0) Serial.println(x); } while (0)
#endif
#if EMC_SERIAL_OUT
#define SYSF(...)  Serial.printf(__VA_ARGS__)
#define SYSLN(x)   Serial.println(x)
#else
#define SYSF(...)  do { if (0) Serial.printf(__VA_ARGS__); } while (0)
#define SYSLN(x)   do { if (0) Serial.println(x); } while (0)
#endif
// 2.5: technical alarms (sensor fault, display lost, settings, plausibility,
// battery, resume blocked) are SILENT, as decided for the EMC work: only the
// 60 s pressure alarm sounds. NOTE: IEC 60601-1-8 normally expects technical
// alarms to be signalled. Set to 1 to give them the short beep (every 1.5 s).
#define TECH_ALARM_SOUND       0
#define EMC_SLOW_EDGES         1   // 1 = lower GPIO drive strength on switching outputs (slower edges)
#define NEX_COUNT_UART_ERRORS  1   // 1 = count UART framing / overflow errors on the display link
#define EMC_CPU_MHZ            160 // CPU clock. 160 instead of 240: weaker clock harmonics, plenty of margin
                                   // (the busiest task uses < 20 % of one core). Allowed: 80, 160, 240.

// =====================================================================
//  1. HARDWARE  (pins checked against the schematic, MCU sheet)
// =====================================================================
#define SENSOR_PIN        5      // IO5  "OPPD"   MP3V5050V VOUT through the LMV321 buffer U14 + R24 1k
                                 //      (2.3: was IO4 "PD" = raw sensor output; IO4 is now left alone)
#define MOTOR_PIN         6      // IO6  "MOTOR3" J1 pin 3: vacuum pump PWM, inverted: 255 = OFF
#define BUZZER_PIN        7      // IO7  "BUZZ"   Q4 BC847 -> 2.7 kHz buzzer
#define LEVEL_SHIFTER_EN  9      // IO9  "LEN"    TXS0104E OE (HIGH = on)
#define MUTE_PIN          11     // IO11 "mu"     mute button to GND (internal pull-up)
#define BATT_ADC_PIN      15     // IO15 "OPBAT"  battery divider 30k/10k through TLV333 buffer
#define NEXTION_TX        17     // IO17 "LTX"    ESP32 TX -> display RX (via level shifter)
#define NEXTION_RX        18     // IO18 "LRX"    ESP32 RX <- display TX (via level shifter)
#define FLUID_PIN         38     // IO38 "MOTOR1" MOSFET2 IRL540N low side, HIGH = ON

// Pins on the PCB that this firmware does not use. They get a defined state
// instead of floating: a floating input or MOSFET gate picks up RF and ESD.
#define MOTOR2_PIN        8      // IO8  "MOTOR2" MOSFET1 gate: driven LOW (off)
#define MS_SWITCH_PIN     2      // IO2  "MS"     SW1 to GND: input with pull-up

#define MOTOR_PWM_OFF     255
#define BUZZER_FREQ       500    // Hz. 2.5 NOTE: the buzzer is rated 2.7 kHz; 500 Hz is quieter.
                                 // Alarm loudness is a clinical requirement: check with a sound meter.

// Battery divider: R1 = 30k (top), R2 = 10k (bottom)
#define ADC_REF_VOLTAGE   3.3
#define ADC_RESOLUTION    4095.0
const float R1 = 30000.0, R2 = 10000.0;
// 2.5: the battery ADC is now read in calibrated mV (eFuse, esp_adc_cal). The
// old 0.55 V offset only corrected the old uncalibrated "raw x 3.3 / 4095"
// formula and is no longer used. Check once with a multimeter and the BENCH
// command "adc"; if needed set BATT_CAL_OFFSET (V, subtracted) / BATT_CAL_GAIN.
const float BATT_CAL_OFFSET = 0.0f;
const float BATT_CAL_GAIN   = 1.0f;

#define PRESSURE_SETPOINT_MIN 5     // mmHg
#define PRESSURE_SETPOINT_MAX 250   // mmHg

// =====================================================================
//  2. NEXTION: PAGES AND LINK PROTOCOL
// =====================================================================
#define NEX_BAUD               9600

#define PAGE_BOOT              0     // splash page the HMI starts on
#define PAGE_MAIN_MENU         1
#define PAGE_HOME              2     // page shown after END (as before)
#define PAGE_PRESVAA_RUN       4
#define PAGE_PRESVAAI_RUN      6
#define PAGE_PRESVAAI_REST     7
#define PAGE_FRESVAA_SET       8
#define PAGE_FRESVAA_FLUID     10
#define PAGE_FRESVAA_DWELL     11
#define PAGE_KEYBOARD          12    // HMI page "keybdB": never restored after a restart
#define PAGE_SETTINGS          13    // HMI page "page12" (brightness), id 13
#define PAGE_INFO              14    // HMI page "page16" (system info)
#define PAGE_MAX               14    // highest page id in the HMI
// Pages 0..14 exist in the HMI. The Nextion Editor has NO ROOM for new pages
// in this project, so 2.1 adds NO pages and NO components for its messages:
// it draws them with the Nextion "xstr" command (text painted straight onto
// the screen; it needs no component and no display memory). The next page
// change or screen resync paints over it again.
//   xstr x,y,w,h,font,textColour,backColour,xCentre,yCentre,fill,"text"
#define XSTR_FONT              0     // font id in the HMI used for xstr (font 0 always exists)
#define COL_WHITE              65535
#define COL_BLACK              0
#define COL_RED                63488
#define COL_AMBER              64512
// END must be HELD this long to stop a therapy (see uiEndTherapy).
// 2.3: NO popup, NO message box, NO countdown and NO bar on the display.
#define END_HOLD_MS            5000  // hold time
#define END_POLL_MS            200   // finger position read every 200 ms (system variables tch0 / tch1)
#define END_MAX_MOVE_PX        80    // finger may move this much (x or y) while holding
#define END_MARGIN_PX          20    // 2.3: finger must stay on the END button +/- this margin
#define END_MIN_GOOD_READS     15    // 2.3: of ~25 position reads in 5 s, >= 15 must really answer
#define END_LOCK_MS            3000  // 2.3: after a stop, END presses are ignored this long
// 2.3: the diagnostics strip of 2.1/2.2 is REMOVED: the firmware draws nothing
// extra on the display. Use the serial commands (BENCH) or the saved log (EMC_LAB).

#define NEX_EV_RELEASE         0
#define NEX_EV_PRESS           1

// Handshake. The HMI sends a heartbeat every 500 ms:
//      A5 5A <current page> <sequence 0..99> FF FF FF
// and we answer each one with NEX_ACK_CMD, which clears the HMI's miss counter.
// If the HMI gets no answer it paints "CONTROLLER NOT RESPONDING" (xstr), then restarts itself.
// If WE hear nothing from the HMI we probe it, then recover the link (below).
#define NEX_HB_HEAD1           0xA5
#define NEX_HB_HEAD2           0x5A
#define NEX_ACK_CMD            "hbMiss=0"

#define NEX_PROBE_AFTER_MS     1200   // nothing received this long -> poll with "sendme"
#define NEX_PROBE_PERIOD_MS    1000
#define NEX_LINK_TIMEOUT_MS    4000   // nothing received this long -> link LOST, start recovery
#define NEX_RECOVERY_GAP_MS    3000   // time between recovery steps ...
#define NEX_RECOVERY_FAST_STEPS 6     // ... for the first 6 steps,
#define NEX_RECOVERY_SLOW_MS   30000  // then one step every 30 s
#define NEX_LOST_ALARM_MS      30000  // therapy running and display lost this long -> technical alarm
#define NEX_RESYNC_DELAY_MS    300    // wait after a display restart before re-sending the screen
#define NEX_RESYNC_MIN_GAP_MS  2000
#define NEX_GET_TIMEOUT_MS     250    // answer time for one "get"
#define NEX_GET_ATTEMPTS       3      // a value must be read twice the same, up to 3 attempts
#define NEX_RX_MAX             24
#define NEX_DELAY_MARK         0x01   // queue entry that means "pause the sender"

// =====================================================================
//  3. EEPROM MAP (flash emulated, as before; external AT24C256 and DS3231 are not used)
// =====================================================================
#define EEPROM_SIZE                  64
#define EEPROM_ADDR_MASTER_MODE      0
#define EEPROM_ADDR_BRIGHTNESS       1
#define EEPROM_ADDR_PRESVAA_PRESSURE 10
#define EEPROM_ADDR_FRESVAA_PRESSURE 20   // 4 bytes each
#define EEPROM_ADDR_FRESVAA_RUN_H    24
#define EEPROM_ADDR_FRESVAA_RUN_M    28
#define EEPROM_ADDR_FRESVAA_DWELL_H  32
#define EEPROM_ADDR_FRESVAA_DWELL_M  36
#define EEPROM_ADDR_FRESVAA_FLUID_VOL 40
#define EEPROM_ADDR_FRESVAA_COUNT    44
#define EEPROM_ADDR_PRESVAAI_PRESSURE 50
#define EEPROM_ADDR_PRESVAAI_RUN_H   51
#define EEPROM_ADDR_PRESVAAI_RUN_M   52
#define EEPROM_ADDR_PRESVAAI_REST_H  53
#define EEPROM_ADDR_PRESVAAI_REST_M  54
#define EEPROM_ADDR_ATM_MV           56   // 2 bytes: saved atmosphere mV
#define EEPROM_ADDR_ABN_RESETS       58   // NEW 2 bytes: abnormal resets (watchdog, panic, brown-out)
#define EEPROM_ADDR_LAST_RESET       60   // NEW 1 byte : esp_reset_reason() of the last abnormal reset
#define EEPROM_ADDR_LAST_HUNG_TASK   61   // NEW 1 byte : task that stopped (supervisor restart), 0xFF = none
// 2.3 (free bytes of the old map, nothing moved):
#define EEPROM_ADDR_SETTINGS_CRC     2    // 4 bytes: FNV-1a checksum of the therapy settings (see settingsCrc)
#define EEPROM_ADDR_ATM_CHECK        6    // 2 bytes: bit-inverted copy of the saved atmosphere mV
#define EEPROM_ADDR_SEAL             8    // 1 byte : SEAL_MAGIC = checksum + check word are valid
#define EEPROM_ADDR_BROWNOUTS        48   // 1 byte : brown-out resets (saturates at 255)
#define EEPROM_ADDR_SENSOR_FAULTS    49   // 1 byte : confirmed sensor faults (saturates at 255)
#define SEAL_MAGIC                   0x5A

// =====================================================================
//  4. SENSOR, PID AND THERAPY PARAMETERS (PID values unchanged)
// =====================================================================
const float SENSOR_VS    = 3.3f;
const float MV_PER_MMHG  = SENSOR_VS * 0.018f * 1000.0f / 7.50062f;   // ~7.92

const uint32_t PID_DT_MS      = 50;
const float OVER_VAC          = 300;      // emergency cutoff (mmHg)
const float MIN_EFFORT        = 60;       // lowest PWM effort where motor spins
const float RESTART_BAND      = 5.0f;     // restart pump when vacuum falls this far below setpoint
const float GOOD_TOL          = 8;        // |error| (mmHg) counted as "on target"
const uint32_t LEAK_ALARM_MS  = 60000;    // off-target this long -> buzzer
float Kp = 2.5f, Ki = 0.8f, Kd = 0.15f;

// Pressure sampling (2.1): a timer samples the sensor every 250 us (4 kHz) in the
// background. 4 samples = 1 ms block (cancels the 1 kHz AM of the radiated
// immunity test); 100 blocks = 100 ms window (cancels 50 Hz and 60 Hz from the
// magnetic field test). Reading = 10 % trimmed mean of the blocks (drops ESD /
// burst spikes). See emc_core.h, PressureRing.
#define SAMPLER_PERIOD_US      250
#define SAMPLER_MIN_VALID_PCT  75     // 3.0: was 60. < 75 % valid blocks in the window -> no reading (sample "bad")
#define SAMPLER_MIN_SEG_PCT    60     // 3.0: and >= 60 % valid in each 20 ms part of the window
#define SAMPLER_TRIM_PCT       10
#define VAC_IIR_NEW            0.5f   // IIR weight of a new reading (2.0: 0.3). The window already averages
                                      // 100 ms, so the IIR is made faster to keep the same total delay.
#define JUMP_MAX_MMHG          25.0f  // reading jumps more than this in 50 ms ...
#define JUMP_MAX_HOLD          3      // ... -> held for up to 3 cycles (150 ms); still there -> real
#define RISE_MMHG              25.0f  // pump OFF and vacuum RISES this much above its lowest value ...
#define RISE_SETTLE_MS         2000   // (ignored for 2 s after the pump stops) ...
#define RISE_CONFIRM_MS        10000  // ... for 10 s -> technical alarm "pressure reading implausible"
#define PUMP_RAMP_PER_S        850.0f // soft start: effort may rise 850 units/s (0 -> 255 in ~0.3 s)
#define PUMP_LEDC_CHANNEL      7      // own LEDC channel (timer 3); tone() uses channel 0 (timer 0)
#define PUMP_PWM_HZ            1000   // same frequency as analogWrite() used before
#define SENSOR_MV_MIN          40     // a sample outside this window is invalid
#define SENSOR_MV_MAX          3250
#define SENSOR_FAULT_CONFIRM   4      // invalid samples in a row (x 50 ms) before "sensor fault"
#define SENSOR_RECOVER_CONFIRM 20     // 2.4: valid readings in a row (x 50 ms = 1 s) before the fault is cleared
#define ATM_MV_MIN             2800   // plausible atmosphere reading
#define ATM_MV_MAX             3250
#define TARE_MAX_DRIFT_MV      40     // 2.5: new tare may differ this much from the saved one (else: line not vented)
#define SENSOR_ABOVE_ATM_MV    150    // 2.5: a reading this far ABOVE atmosphere is impossible (vacuum device)

#define FLUID_PRE_DELAY_MS     500    // fluid page shown -> pump on      (as before)
#define FLUID_MS_PER_UNIT      540    // one volume unit = 540 ms pumping (as before: 30+30+480)
#define FLUID_POST_DELAY_MS    400    // pump off -> dwell page           (as before)
#define PRIME_MAX_MS           120000 // PRIME switches itself off after 2 min (0 = never)
#define MAX_TIMER_HOURS        240    // plausibility limits for values read from display / EEPROM
#define MAX_TIMER_MINUTES      99
#define MAX_FLUID_UNITS        5000
#define WARM_SAVE_MS           250    // live therapy state -> RTC memory
#define OUTPUT_REFRESH_MS      1000   // re-assert GPIO direction and drive strength

#define MUTE_MIN_TICKS         2      // mute must be held >= 2 samples (100 ms) to count
// 2.5: EMC test modes (MUTE at power-on, worst case, load cycle) REMOVED.
// 2.4: timing records
#define SAMPLER_OVERRUN_BURST  5      // overruns in a row = "repeated overruns"
// 3.0: test load profiles
#define TEST_HIGH_MMHG         250.0f // vacuum pump pauses above ...
#define TEST_LOW_MMHG          200.0f // ... and restarts below
#define TEST_CYCLE_MS          30000  // profile 2 cycle length
#define TEST_PROFILE_BUZZER    1      // 1 = buzzer pulses are part of the test load (0 = silent)
// 3.0: fast over-vacuum path (independent of the 50 ms PID and the 100 ms window)
#define FAST_SAFETY_BLOCKS     8      // median of the newest 8 x 1 ms blocks ...
#define FAST_SAFETY_MIN_VALID  4      // ... of which >= 4 must be valid
#define FAST_SAFETY_CONFIRM    2      // 2 checks in a row (10 ms apart) above OVER_VAC -> pump OFF
#define FAST_SAFETY_RELEASE    20.0f  // released below OVER_VAC - 20 mmHg ...
#define FAST_SAFETY_RELEASE_MS 500    // ... held for 500 ms
#define CTRL_DEADLINE_MS       75     // control step every 50 ms; later than 75 ms = missed deadline
#define NEX_PARSE_TIMEOUT_MS   50     // incomplete display frame dropped after 50 ms of silence
#define FLASH_SLOW_MS          60     // a flash write that held the control loop longer is logged
#define TECH_BEEP_ON_MS        150    // technical alarm: short beep ...
#define TECH_BEEP_PERIOD_MS    1500   // ... every 1.5 s (clinical alarm stays a continuous tone)

// 2.3 additions
#define SAMPLER_RESTART_AFTER_MS 1000 // sampler stalled this long -> restarted (then every 2 s if needed)
#define PWM_FREQ_TOL_HZ        10     // pump PWM must read 1000 +/- 10 Hz
#define TOUCH_DUP_MS           300    // same touch event again within 300 ms = duplicate frame
#define TOUCH_QUIET_MS         150    // SET / PRIME refused if the display link carried noise this recently
#define TOUCH_NOISE_MIN_BYTES  2      // dropped bytes that count as "noise" in one go
#define MS_DEBOUNCE_TICKS      2      // MS switch: stable 2 x 50 ms
#define RESUME_SENSOR_WAIT_MS  1000   // after a reset: wait up to 1 s for a valid pressure reading
#define HEAP_LOW_BYTES         20000  // free heap below this -> event "resource-low"
#define STACK_LOW_BYTES        512    // a task stack with less spare -> event "resource-low"
#define PERSIST_PERIOD_MS      60000  // lab builds: log + counters to flash at most once a minute
// Battery (2.3). The voltages come from the existing scale (0 % = 9.5 V,
// 100 % = 11.9 V). Thresholds marked [APPROVAL] must be confirmed by the
// battery / system engineer before clinical use (battery datasheet, run time).
#define BATT_RAIL_LO           5      // ADC counts: burst at the low rail -> invalid
#define BATT_RAIL_HI           4090   // ADC counts: burst at the high rail -> invalid
#define BATT_MAX_SPREAD        300    // 3.0: 120 -> 300 ADC counts: measured under pump load too, kept bursts must agree
// 3.0: battery thresholds = the Leo Med ST7789 device (raw ADC counts, IO15,
// same 30k/10k divider), measured there in use. See section 16.
#define BAT_ADC_LOW            2774.0f // battery LOW below this (= 0 %)
#define BAT_ADC_RECOVER        2960.0f // low cleared above this (or charger connected)
#define BAT_ADC_FULL           3699.0f // = 100 %
#define BAT_EMA_ALPHA          0.02f   // per reading (every 200 ms) = 0.1 per second as on that device
#define CHARGE_ADC_ON          3000    // IO16 (CHARGE divider) above this = charger connected
#define CHARGE_CONFIRM         3       // readings in a row before "charging" changes
#define BENCH_TEST_NO_BATTERY  0       // 1 = never "battery low" (bench power supply, no battery)

// =====================================================================
//  5. TYPES
// =====================================================================
enum OperatingMode : uint8_t { MODE_STOPPED = 0, MODE_PRESVAA = 1, MODE_FRESVAA = 2, MODE_PRESVAAI = 3 };
enum PresvaaiState : uint8_t { IDLE = 0, PRESVAAI_RUNNING = 1, PRESVAAI_RESTING = 2 };
enum FresvaaPhase  : uint8_t { FRES_IDLE = 0, FRES_RUN = 1, FRES_FLUID = 2, FRES_DWELL = 3 };

#define NEX_CMD_MAX 112
struct NexCmd   { char s[NEX_CMD_MAX]; };       // 2.1: 112 (xstr commands are long)
struct TouchEvt { uint8_t page; uint8_t comp; uint8_t event; };

// 2.3: END buttons (position from the HMI file, read-only). The progress bar is
// drawn inside the button; the finger must stay inside it (+ END_MARGIN_PX).
struct EndButton { uint8_t page; uint8_t comp; int16_t x, y, w, h; const char* name; };

enum CtrlCmdType : uint8_t {
  CMD_STOP = 0, CMD_START_PRESVAA, CMD_START_PRESVAAI, CMD_START_FRESVAA,
  CMD_PRIME_TOGGLE, CMD_FLUID_OFF, CMD_FLUID_OFF_HOME,
  CMD_TEST_PROFILE,              // 3.0: a[0] = 0 (off), 1 (all loads), 2 (ON/OFF cycle)
  CMD_BATT_LOW                   // 3.0: battery low -> stop therapy, clear the saved run state
};

// EMC test modes (only in BENCH / EMC_LAB builds). Never written to EEPROM.
struct CtrlCmd { uint8_t type; uint32_t a[6]; };

typedef void (*TouchHandler)();
struct TouchBinding { uint8_t page; uint8_t comp; uint8_t event; TouchHandler fn; const char* name;
                      bool critical; };   // 2.3: critical = it can start a motor (touch guard applies)

// Watchdog clients: every task below must check in within its timeout
enum WdClient : uint8_t {
  WD_CONTROL = 0, WD_COUNTDOWN, WD_NEX_RX, WD_NEX_TX, WD_NEX_UI, WD_BATTERY, WD_BUZZER, WD_DIAG, WD_COUNT
};
#define WD_SUPERVISOR  WD_COUNT   // id used only by the "hang sup" test command

// Why WE restarted (stored in RTC memory just before esp_restart)
#define CAUSE_NONE         0
#define CAUSE_TASK_HANG    1
#define CAUSE_FATAL_INIT   2
#define CAUSE_TEST_REBOOT  3

struct RtcDiag {            // survives every reset except power-on
  uint32_t magic;
  uint32_t bootCount;
  uint8_t  pendingCause;
  uint8_t  culprit;
  uint8_t  emcMode;         // 2.5: unused (EMC test modes removed), kept so the RTC record layout is unchanged
  uint8_t  uiPage;          // 2.2: page the user was on (restored after a reset), 0 = none
  uint32_t crc;
};

struct WarmState {          // live therapy state, survives watchdog / software / brown-out resets
  uint32_t magic;
  uint8_t  mode;
  uint8_t  piState;
  uint8_t  fresPhase;
  uint8_t  reserved;
  uint32_t h, m, s;
  uint32_t fluidDeliveredMs;
  int32_t  count;
  float    vAtmMv;
  uint32_t crc;
};

struct DiagCounters {
  uint32_t nexFrames, nexBadBytes, nexUartErrors, nexErrFrames, nexHb, nexProbes;
  uint32_t nexLinkLosses, nexRecoveries, nexDisplayRestarts, nexDisplayBoots, nexResyncs;
  uint32_t nexTxDrops, nexQueueDrops, nexGetRetries, nexGetFails;
  uint32_t sensorGlitches, sensorFaults, muteGlitches, alarmEvents;
  float    epMaxDevMmHg;     // essential performance: largest |setpoint - vacuum| after reaching target
  uint32_t epOutOfTolMs;     // essential performance: time off target after reaching target
  uint8_t  nexLastErr, nexLastUartErr;
  // 2.1
  uint32_t plausHolds;       // pressure jumps held by the jump filter
  uint32_t plausRiseAlarms;  // "vacuum rises with pump off" alarms
  uint32_t samplerStalls;    // background sampler stopped delivering
  uint32_t hbGaps, hbRepeats;// heartbeat sequence errors (lost / repeated heartbeats)
  uint32_t endAsked, endCancelled;
  // 2.2
  uint32_t endHeldStops;     // therapies stopped by a 5 s END hold
  uint32_t pageRestores;     // pages put back after a display / ESP32 restart
  uint32_t taskRecoveries;   // display-side tasks restarted without restarting the controller
  uint32_t displaySelfRestarts; // display restarted WITHOUT our "rest" (ESD, power dip, its own watchdog)
  // 2.3
  uint32_t touchDuplicates;  // touch frames dropped as duplicates
  uint32_t touchNoisy;       // SET / PRIME presses refused inside a noise burst
  uint32_t endReleaseCancels, endOutsideCancels, endLocked;
  uint32_t samplerRestarts;  // pressure sampler restarted after a stall
  uint32_t adcLowSamples, adcHighSamples;   // pressure ADC samples below / above the valid window
  uint32_t pwmReinits;       // pump PWM found wrong and set up again
  uint32_t battInvalid;      // battery readings refused (rail / spread)
  uint32_t nexTxShort;       // display UART accepted fewer bytes than given
  uint32_t ctrlMaxUs;        // longest control step (readVacuum + PID), microseconds
  uint32_t ctrlMaxGapMs;     // longest time between two control steps (50 ms expected)
  uint32_t msGlitches;       // MS switch: short interference pulses ignored
  uint32_t resumeBlocked;    // therapy not resumed after a reset (safety check failed)
  uint32_t fastSafetyTrips;  // 3.0: fast over-vacuum path switched the pump off
  uint32_t battLowStops;     // 3.0: therapies stopped by "battery low"
  // 2.4
  uint32_t sampOverruns, sampMissed, sampMaxGapUs, sampBursts;   // pressure sampler timing
  uint32_t ctrlDeadlineMisses;                                    // control step later than CTRL_DEADLINE_MS
  uint32_t pwmFreqDev, pwmDutyDev, pwmMaxFreqErrHz;               // PWM deviations seen by the 1 s check
  uint32_t flashWrites, flashMaxMs, flashCtrlMisses;              // diagnostic flash writes and their effect
  uint32_t faultSaves, testCycles;                                // 2.5 / 3.0: early flash saves, profile-2 cycles
  uint32_t parserIncomplete;                                      // display frames left incomplete
  uint32_t taskMaxGapMs[8], taskMisses[8];                        // per watched task (WD_* order)
};

#define RTC_DIAG_MAGIC  0x4C4D4431u   // "LMD1"
#define WARM_MAGIC      0x4C4D5731u   // "LMW1"

// =====================================================================
//  6. GLOBAL STATE
// =====================================================================
// ---- RTOS objects ----
QueueHandle_t     nextionCommandQueue = NULL;   // strings to the display (NexTx task sends them)
QueueHandle_t     touchQueue          = NULL;   // touch events from the display (NexUi task runs them)
QueueHandle_t     nexNumQueue         = NULL;   // answer to a "get xx.val"
QueueHandle_t     ctrlQueue           = NULL;   // UI -> MainControl commands
SemaphoreHandle_t nextionMutex        = NULL;   // one writer at a time on the display UART
SemaphoreHandle_t eepromMutex         = NULL;
HardwareSerial&   nexSerial           = Serial1;

// ---- sensor / PID ----
float vAtmMv   = 3100;
float vac      = 0;
float setpoint = 0;
float integ = 0, lastMeas = 0, dFilt = 0;
volatile float effort = 0;
bool  holding = false;                   // true = target reached, motor off
bool  vacPrimed = false;                 // first valid sample loads the filter directly
bool  targetReached = false;             // used for the essential-performance statistics
volatile bool sensorFault = false;       // confirmed fault (alarm)
volatile bool sampleBad   = false;       // this cycle's sample was invalid
volatile bool pressureOk  = true;
uint8_t sensorBadCount = 0;
uint8_t sensorGoodCount = 0;                     // 2.4: valid readings in a row while a fault is set

// ---- 2.1: background pressure sampler + plausibility ----
emc::PressureRing   pRing;                     // written by the sampler, read under ringMux
portMUX_TYPE        ringMux = portMUX_INITIALIZER_UNLOCKED;
esp_timer_handle_t  samplerTimer = NULL;
#if ESP_ARDUINO_VERSION_MAJOR < 3
esp_adc_cal_characteristics_t adcChars;        // computed ONCE (2.0 recomputed it for every sample)
#define SENSOR_ADC_CH  ADC1_CHANNEL_4          // GPIO5 = ADC1 channel 4 on the ESP32-S3 (GPIOn = ADC1 channel n-1)
#define BATT_ADC2_CH   ADC2_CHANNEL_4          // 2.5: GPIO15 = ADC2 channel 4 on the ESP32-S3 (GPIOn = ADC2 channel n-11)
#define CHARGE_ADC2_CH ADC2_CHANNEL_5          // 3.0: GPIO16 "CHARGE" = ADC2 channel 5
esp_adc_cal_characteristics_t battChars;       // 2.5: ADC2 calibration (computed once)
#endif
volatile int     lastValidBlocks = 0;          // valid 1 ms blocks in the last window (of 100)
volatile uint32_t samplerRate = 0;             // samples per second (should be ~4000)
volatile bool    samplerStalled = false;
emc::JumpFilter  jumpFilter;
emc::RiseDetector riseDet;
volatile bool    plausAlarm = false;           // technical: vacuum rises while the pump is off
float            instVac = 0;                  // unfiltered reading of this cycle (safety cut-off uses it too)

// ---- 2.1: EMC test modes ----

// ---- 2.2: page memory ----
emc::PageMemory   pageMem;                    // page to show again after a display / ESP32 restart
volatile uint32_t lastRestCmdMs = 0;          // when WE last told the display to restart ("rest")
volatile bool     uiResyncRequest = false;     // NexUi asks NexRx for a screen resync (thread-safe hand-over)
volatile bool     hbSeen = false;              // the HMI sends heartbeats (= updated HMI)

// ---- 2.3 ----
emc::TouchGuard   touchGuard;                  // used by the NexRx task only
uint32_t          touchBadSeen = 0;            // parser bad-byte count at the last check (NexRx)
volatile uint32_t endLockUntilMs = 0;          // != 0: END presses ignored until then (after a stop)
TouchEvt          uiEvt;                       // touch event being handled (NexUi task)
volatile bool     battLowWarn = false;         // technical: battery low
volatile bool     battCritical = false;        // technical: battery critical (below 0 %)
volatile float    battVoltage = 0;             // filtered battery voltage (V), 0 = not measured yet
volatile bool     resumeBlockedAlarm = false;  // technical: therapy NOT resumed after a reset
bool              settingsBad = false;         // settings checksum wrong at boot
emc::Debouncer    msDeb;                       // MS switch (not used by the therapy; state for diagnostics)
volatile bool     msPressed = false;
volatile uint32_t pumpDutyNow = MOTOR_PWM_OFF; // last duty written to the pump PWM
volatile uint32_t pumpDutyMs = 0;              // when it was written
uint32_t          samplerStallSinceMs = 0, samplerLastRestartMs = 0;
uint32_t          samplerLowBase = 0, samplerHighBase = 0;   // saturation counts before a sampler restart
volatile bool     persistSensorFault = false;  // MainControl -> Diag task: count it in EEPROM
volatile bool     shuttingDown = false;        // 2.5: a restart is decided: no task writes outputs any more
volatile bool     overVacTrip = false;         // 3.0: fast safety path has switched the vacuum pump off
volatile float    fastVac = 0;                 // 3.0: fast-path vacuum (mmHg), for diagnostics
volatile uint8_t  testProfile = 0;             // 3.0: test load profile 0 = off, 1 = all loads, 2 = ON/OFF cycle
uint32_t          testStartMs = 0;
bool              testPause = false;           // 250/200 mmHg hysteresis of the test profiles
volatile bool     loadFluid = false, loadBuzz = false;
volatile bool     battCharging = false;        // 3.0: charger connected (IO16)
volatile float    battFilteredAdc = 0;         // 3.0: filtered battery ADC (raw counts)
volatile uint16_t battLastRaw = 0, chargeRaw = 0;
// 2.5: battery bursts are taken INSIDE the pressure sampler (one task owns the
// ADC: ADC1 pressure and ADC2 battery are never read at the same time from two
// tasks, which disturbed the battery value). BatteryMon only requests a burst
// and collects the result.
volatile bool     battBurstReq = false;        // BatteryMon -> sampler: take one burst
volatile bool     battBurstDone = false;       // sampler -> BatteryMon: result ready
volatile uint16_t battBurstRaw = 0;            // average raw count of the burst
uint32_t          battAcc = 0;                 // sampler-owned accumulator
uint8_t           battN = 0, battErr = 0;
// ---- 2.4 ----
emc::SampleTiming sTiming;                     // written by the sampler under ringMux
emc::DeadlineMonitor ctrlDl;                   // MainControl step timing
volatile uint32_t ctrlLastStepMs = 0;          // end of the last control step (flash writes are aligned to it)
volatile bool     persistUrgent = false;       // save the log soon (fault during an EMC test)

// ---- 2.1: fault injection (BENCH build only) ----
#if EMC_INJECT
volatile int16_t  injOffsetMv = 0;             // added to every sensor sample (negative = more vacuum)
volatile float    injSineHz = 0, injSineMv = 0;
volatile uint32_t injSpikeUntil = 0, injJumpUntil = 0;
volatile int      injGarbage = 0;              // random bytes the NexRx task feeds into its parser
#endif

// ---- therapy state (owned by the MainControl task) ----
volatile uint8_t therapyMode = MODE_STOPPED;
volatile int  motorflag = 0;
volatile bool motorRunning = false;
volatile int  buzzeron = 0;
volatile bool buzzerSilenced = false;
int p = 0;                               // active setpoint (mmHg)
unsigned long badSince = 0;

volatile PresvaaiState presvaaiCurrentState = IDLE;
uint32_t presvaai_set_pressure = 0;
uint32_t presvaai_run_hours = 0, presvaai_run_minutes = 0;
uint32_t presvaai_rest_hours = 0, presvaai_rest_minutes = 0;

volatile FresvaaPhase fresPhase = FRES_IDLE;
int32_t  count = 0;
uint32_t presvaa_val = 0, ho = 0, mi = 0, h1 = 0, m1 = 0, fv = 0;
volatile bool fluidPhaseOn = false;      // fluid pump wanted by the FRESVAA fluid phase
volatile bool primeOn      = false;      // fluid pump wanted by PRIME
volatile bool fluidOutput  = false;      // what is actually on the pin
uint8_t  fluidStage = 0;                 // 0 = pre-delay, 1 = pumping, 2 = post-delay
uint32_t fluidPhaseStartMs = 0, fluidPumpStartMs = 0, fluidDoneMs = 0;
uint32_t fluidDeliveredMs = 0, fluidUnitShown = 0, primeStartMs = 0;

// ---- countdown (shared by MainControl and Countdown tasks) ----
portMUX_TYPE timerMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t hours = 0, minutes = 0, seconds = 0;
volatile bool countdown_active = false;
volatile bool countdownExpired = false;

// ---- alarms ----
volatile bool displayLostAlarm = false;  // technical: display link lost during therapy
volatile bool paramFault       = false;  // technical: saved settings invalid at boot
volatile bool techSilenced     = false;

// ---- display / misc ----
int savedBrightness = 75;
volatile int  battLevel = -1;
volatile bool battForceSend = false;
volatile bool systemReady = false;

// ---- display link supervision (owned by the NexRx task) ----
volatile uint32_t nexLastRxMs = 0;
volatile bool     nexLinkUp = true;
volatile bool     displaySleeping = false;
volatile uint8_t  nexPage = 0xFF;
uint32_t nexLostSinceMs = 0, nexNextRecoveryMs = 0, nexLastProbeMs = 0, nexLastLenRefreshMs = 0;
uint32_t resyncAtMs = 0, lastResyncMs = 0;
uint8_t  nexRecoveryStep = 0;
bool     resyncPending = false;
const char* resyncWhy = "";

// ---- frame parser (NexRx task) - 2.1: emc::NexParser with sliding resync ----
emc::NexParser    nexParser;
emc::HbSeqChecker hbSeq;

// ---- watchdog ----
static const char* const WD_NAMES[WD_COUNT] = {
  "MainControl", "Countdown", "NexRx", "NexTx", "NexUi", "BatteryMon", "BuzzerMute", "Diag"
};
static const uint32_t WD_TIMEOUT_MS[WD_COUNT] = {
  1500,          3000,        2000,    3000,    3000,    3000,         2000,         5000
};
#define WD_SUPERVISOR_PERIOD_MS  200
// 2.2: tasks that only serve the display, the battery gauge or diagnostics.
// If one of them hangs it is restarted ON ITS OWN: the pump control keeps
// running and the therapy is not interrupted. The others (pump control,
// countdown, buzzer = alarms) still restart the whole controller.

static const bool WD_SOFT[WD_COUNT] = {
  false,         false,       true,    true,    true,    true,         false,        true
};

#define SOFT_RECOVERY_MAX        3        // soft restarts allowed ...
#define SOFT_RECOVERY_WINDOW_MS  600000   // ... within 10 minutes, then a full (warm) restart
struct WdTaskSpec { TaskFunction_t fn; const char* name; uint32_t stack; UBaseType_t prio; BaseType_t core; };
WdTaskSpec          wdSpec[WD_COUNT];
volatile TaskHandle_t wdHandle[WD_COUNT];
emc::RecoveryBudget wdBudget;
#define HW_TWDT_TIMEOUT_S        4
volatile uint32_t wdLastCheckIn[WD_COUNT];
// 2.4: longest allowed time between two check-ins of a task in normal running
// (scheduling delay). Later = counted as a missed deadline for that task.
static const uint32_t WD_DEADLINE_MS[WD_COUNT] = {
  //  Control Countdown NexRx  NexTx  NexUi  Battery Buzzer Diag
      100,    1200,     50,    700,   1000,  100,    150,   400
};
volatile uint32_t wdActiveMask = 0;
portMUX_TYPE wdMux = portMUX_INITIALIZER_UNLOCKED;
volatile int testHang = -1;
volatile uint32_t testNoAckUntil = 0;   // test "noack": do not answer heartbeats until this time
volatile uint32_t testDeafUntil  = 0;   // test "deaf" : ignore everything received until this time
volatile uint32_t testBuzzUntil  = 0;   // 2.3 test "buzz": buzzer on until this time (BENCH)

// ---- reset log ----
RTC_NOINIT_ATTR RtcDiag   rtcDiag;
RTC_NOINIT_ATTR WarmState rtcWarm;
esp_reset_reason_t bootReset = ESP_RST_UNKNOWN;
uint8_t bootCause = CAUSE_NONE, bootCulprit = 0xFF;
bool    bootAbnormal = false;
bool    coldStart = true;               // power-on / brown-out / reset pin (display restarted too)

DiagCounters diag;
// 2.4: counters written by several tasks are incremented under this lock, and
// copies (flash log, reports) are taken under it, so they are consistent.
portMUX_TYPE diagMux = portMUX_INITIALIZER_UNLOCKED;
#define DIAG_INC(f) do { portENTER_CRITICAL(&diagMux); diag.f++; portEXIT_CRITICAL(&diagMux); } while (0)
static inline void diagSnapshot(DiagCounters* out) {
  portENTER_CRITICAL(&diagMux); *out = diag; portEXIT_CRITICAL(&diagMux);
}

// ---- 2.1: event log in RTC memory (survives every reset except power-off) ----
RTC_NOINIT_ATTR emc::EventLog evLog;
portMUX_TYPE evMux = portMUX_INITIALIZER_UNLOCKED;

// ---- 2.1: task handles (stack high-water marks in "diag") ----
#define MAX_TASKS 10
portMUX_TYPE taskMux = portMUX_INITIALIZER_UNLOCKED;   // 2.3: handle swap vs stack check
TaskHandle_t taskHandles[MAX_TASKS];
const char*  taskNames[MAX_TASKS];
int          taskCount = 0;

// =====================================================================
//  7. PROTOTYPES
// =====================================================================
void wdRegister(WdClient c);
void wdCheckIn(WdClient c);
void testHangPoint(int id);
bool testWindow(uint32_t until);
void setupTaskWatchdog();
void forceSafeOutputs();
void controlledRestart(uint8_t cause, uint8_t culprit, const char* why);
void fatalRestart(const char* what);
void startTask(TaskFunction_t fn, const char* name, uint32_t stack, UBaseType_t prio, BaseType_t core);
uint32_t fnv1a(const void* data, size_t len);
void rtcDiagSeal();
void bootReadResetCause();
void bootLogResetToEeprom();
const char* resetReasonName(esp_reset_reason_t r);
const char* wdName(uint8_t id);
void warmSave();
void warmClear();
bool warmValidFor(uint8_t mode);
void eepromLock();
void eepromUnlock();
bool performEepromUpdate(int address, uint8_t value);
void sortU16(uint16_t* a, int n);
float readMv();
void tare();
void initAtmosphere(bool allowTare);
void readVacuum();
void setMotor(float e);
void motorOff();
void resetPid();
void setTargetMmHg(float mmHg);
void controlStep(float dt);
void updateEpStats(float dt);
void updateStatusAndAlarm();
void applyDriveStrength();
void refreshOutputs();
void setCountdown(uint32_t h, uint32_t m, uint32_t s);
void stopCountdown();
bool takeCountdownExpired();
bool timeValid(uint32_t h, uint32_t m);
void ctrlResetPhases();
void ctrlStopAll();
void ctrlStartPresvaa(int sp);
void ctrlStartPresvaai();
void piEnterRun(uint32_t h, uint32_t m, uint32_t s);
void piEnterRest(uint32_t h, uint32_t m, uint32_t s);
void ctrlStartFresvaa();
void fresEnterRun(uint32_t h, uint32_t m, uint32_t s);
void fresEnterFluid(uint32_t alreadyDeliveredMs);
void fresFluidService(uint32_t now);
void fresEnterDwell(uint32_t h, uint32_t m, uint32_t s, bool countCycle);
void onCountdownExpired();
void handleCtrlCmd(const CtrlCmd& c);
void sendCtrl(const CtrlCmd& c);
void restoreTherapyAtBoot(uint8_t savedMode, bool warm);
void resumePresvaai(bool warm);
void resumeFresvaa(bool warm);
void paramInvalidAtBoot(const char* what);
void queueNextionCommand(const char* cmd);
void queueNexf(const char* fmt, ...);
void queueNextionDelay(uint16_t ms);
bool sendNextionCommand(const char* cmd);
void nexUartBegin();
void nexParserReset();
void nexParseByte(uint8_t b);
void nexHandleFrame(const uint8_t* f, uint8_t len);
void nexMarkAlive();
void nexOnPage(uint8_t pg);
void nexOnDisplayBoot();
void requestResync(const char* why, uint32_t delayMs, bool urgent = false);
bool nexGetExpr(const char* expr, int32_t* out);
bool softRecoverTask(uint8_t c);
void nexResync(const char* why);
void nexLinkSupervise();
void nexRecover(uint8_t step);
bool nexGetOnce(const char* obj, int32_t* out);
bool nexGetNumber(const char* obj, uint32_t* out);
void dispatchTouch(const TouchEvt& e);
void uiReadFailed(const char* what);
void uiPresvaaSet();
void uiPresvaaiSet();
void uiFresvaaSet();
void uiEndTherapy();
void uiPrime();
void uiEndFresvaaMotor();
void uiBrightness();
void uiMainMenu();
void watchdogSupervisorTask(void* pv);
void nextionRxTask(void* pv);
void nextionSenderTask(void* pv);
void nextionUiTask(void* pv);
void mainControlTask(void* pv);
void countdownTask(void* pv);
void batteryMonitorTask(void* pv);
void buzzerAndMuteTask(void* pv);
void diagTask(void* pv);
int  getBatteryLevel();
int  computeBatteryLevel();
void printDiagReport();
void pollTestCommands();
void runTestCommand(const char* cmd);
#if EMC_INJECT
void stressCommand(const char* a);
#endif
// 2.1
void evAdd(uint8_t type, uint8_t arg);
void printEventLog();
void samplerStart();
void samplerCallback(void* arg);
bool samplerReading(float* mvOut);
void pumpPwmInit();
void pumpPwmReassert();
void updatePlausibility(float dt);
void runSelfTest();
void nexOnFrame(const uint8_t* f, uint8_t len, void* ctx);
// 2.3
bool techAlarmActive();
bool verifySafeOutputs(const char* when);
uint32_t settingsCrc();
void settingsSeal();
int  settingsCheck();
void eepromCommit();
void eepromIncByte(int addr);
void samplerService();
void fastSafetyCheck();
void pumpPwmCheck();
uint8_t resumeSafetyCheck();
const char* resumeReasonName(uint8_t r);
void classifyBrownout();
void battAdcInit();
float measureBatteryNow();
void resourceMonitor();
void batteryAlarmService(int level);
void printEventLogOf(const emc::EventLog& lg);
void printCountersOf(const DiagCounters& d);
void printTimingReport();
void printDumpAll();
#if EMC_PERSIST_LOG
bool persistSave();
void persistDumpPrevious();
#endif

// Touch events -> handlers (page id, component id, press/release) - same ids as before
static const TouchBinding TOUCH_MAP[] = {
  //                                                                                 critical (2.3)
  {  3,  2, NEX_EV_PRESS,   uiPresvaaSet,      "PRESVAA SET",          true  },   // "set"
  {  4,  5, NEX_EV_PRESS,   uiEndTherapy,      "PRESVAA END",          false },   // "end"
  {  5, 11, NEX_EV_PRESS,   uiPresvaaiSet,     "PRESVAAi SET",         true  },   // "b0"
  {  6,  2, NEX_EV_PRESS,   uiEndTherapy,      "PRESVAAi END (run)",   false },   // "b2"
  {  7,  2, NEX_EV_PRESS,   uiEndTherapy,      "PRESVAAi END (rest)",  false },   // "b2"
  {  8,  5, NEX_EV_PRESS,   uiFresvaaSet,      "FRESVAA SET",          true  },   // "fresvaaset"
  {  8, 12, NEX_EV_PRESS,   uiPrime,           "FRESVAA PRIME",        true  },   // "prime"
  {  8, 11, NEX_EV_PRESS,   uiEndFresvaaMotor, "FRESVAA fluid off",    false },   // "b1"
  {  9,  6, NEX_EV_PRESS,   uiEndTherapy,      "FRESVAA END (run)",    false },   // "b1"
  { 10,  4, NEX_EV_PRESS,   uiEndTherapy,      "FRESVAA END (fluid)",  false },   // "b1"
  { 11,  3, NEX_EV_PRESS,   uiEndTherapy,      "FRESVAA END (dwell)",  false },   // "b1"
  { 13,  2, NEX_EV_RELEASE, uiBrightness,      "brightness slider",    false },   // "h0"
  { 13,  3, NEX_EV_PRESS,   uiMainMenu,        "main menu",            false },   // "b0"
  // END release events are NOT dispatched here: uiEndTherapy takes them from the queue.
};

// 2.3: the six END buttons, position and size read from the HMI file (x, y, w, h)
static const EndButton END_BUTTONS[] = {
  {  4, 5, 381, 239, 92, 28, "page4.end"  },
  {  6, 2, 381, 239, 92, 28, "page6.b2"   },
  {  7, 2, 380, 239, 92, 28, "page7.b2"   },
  {  9, 6, 380, 239, 92, 28, "page9.b1"   },
  { 10, 4, 381, 239, 92, 28, "page10.b1"  },
  { 11, 3, 381, 240, 92, 28, "page11.b1"  },
};


// =====================================================================
//  8. WATCHDOG
//     Layer 1: each task checks in; the supervisor restarts the MCU in a
//              controlled way (outputs safe, cause logged) if one is late.
//     Layer 2: the supervisor feeds the hardware Task Watchdog (TWDT).
//              If the supervisor itself or the scheduler stops, the TWDT
//              panics and resets the chip. It also watches both idle tasks.
//     Layer 3: the Interrupt Watchdog (on by default, 300 ms) resets the
//              chip if interrupts stay blocked.
// =====================================================================
void wdRegister(WdClient c) {
  wdHandle[c] = xTaskGetCurrentTaskHandle();   // 2.2: needed to restart this task on its own
  wdLastCheckIn[c] = millis();
  portENTER_CRITICAL(&wdMux);
  wdActiveMask = wdActiveMask | (1u << c);
  portEXIT_CRITICAL(&wdMux);
}

// 2.4: also records the scheduling delay of every task (gap between check-ins)
void wdCheckIn(WdClient c) {
  uint32_t now = millis();
  uint32_t gap = now - wdLastCheckIn[c];
  wdLastCheckIn[c] = now;
  if (gap > 60000) return;                              // first check-in / after a soft restart
  if (gap > diag.taskMaxGapMs[c]) diag.taskMaxGapMs[c] = gap;
  if (gap > WD_DEADLINE_MS[c]) diag.taskMisses[c]++;
}

void testHangPoint(int id) {
#if EMC_TEST_COMMANDS
  if (testHang == id) {
    LOGF("[TEST] %s blocked forever (simulated hang)\n", wdName((uint8_t)id));
    for (;;) vTaskDelay(pdMS_TO_TICKS(1000));
  }
#else
  (void)id;
#endif
}

bool testWindow(uint32_t until) { return until != 0 && (int32_t)(until - millis()) > 0; }

void setupTaskWatchdog() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  esp_task_wdt_config_t cfg = {};
  cfg.timeout_ms     = HW_TWDT_TIMEOUT_S * 1000;
  cfg.idle_core_mask = (1 << 0) | (1 << 1);
  cfg.trigger_panic  = true;                       // panic -> reboot
  if (esp_task_wdt_reconfigure(&cfg) != ESP_OK) esp_task_wdt_init(&cfg);
#else
  esp_task_wdt_init(HW_TWDT_TIMEOUT_S, true);      // already running: new timeout, panic -> reboot
  enableCore1WDT();                                // core 0 idle task is watched by default
#endif
}

// Pump off, fluid off. Uses IDF calls so it still works if the PWM driver is in a bad state.
void forceSafeOutputs() {
  motorflag = 0;
  gpio_reset_pin((gpio_num_t)MOTOR_PIN);                  // detach PWM, plain GPIO (pull-up on)
  gpio_set_direction((gpio_num_t)MOTOR_PIN, GPIO_MODE_OUTPUT);
  gpio_set_level((gpio_num_t)MOTOR_PIN, 1);               // inverted input: HIGH = pump OFF
  gpio_set_level((gpio_num_t)FLUID_PIN, 0);
  gpio_set_level((gpio_num_t)MOTOR2_PIN, 0);
}

// 2.3: read back that the outputs are in their safe state: pump PWM duty = OFF
// (255, inverted input), fluid pump and unused MOSFET gate LOW. Any mismatch is
// logged and the outputs are forced safe again. true = all were safe.
bool verifySafeOutputs(const char* when) {
  bool ok = true;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  if (ledcRead(MOTOR_PIN) != MOTOR_PWM_OFF) ok = false;
#else
  if (ledcRead(PUMP_LEDC_CHANNEL) != 256 && ledcRead(PUMP_LEDC_CHANNEL) != MOTOR_PWM_OFF) ok = false;   // 255 is stored as 256
#endif
  gpio_set_direction((gpio_num_t)FLUID_PIN, GPIO_MODE_INPUT_OUTPUT);    // level kept, read-back enabled
  gpio_set_direction((gpio_num_t)MOTOR2_PIN, GPIO_MODE_INPUT_OUTPUT);
  if (gpio_get_level((gpio_num_t)FLUID_PIN) != 0) ok = false;
  if (gpio_get_level((gpio_num_t)MOTOR2_PIN) != 0) ok = false;
  if (!ok) {
    evAdd(emc::EV_SAFE_STATE_FAIL, 0);
    SYSF("[SAFE] outputs not in the safe state (%s): forced safe\n", when);
    motorOff();
    gpio_set_level((gpio_num_t)FLUID_PIN, 0);
    gpio_set_level((gpio_num_t)MOTOR2_PIN, 0);
  }
  return ok;
}

// 2.3: one place that says if any technical alarm is active
bool techAlarmActive() {
  return displayLostAlarm || paramFault || plausAlarm || battLowWarn || battCritical || resumeBlockedAlarm;
}

// 2.4: registered with esp_register_shutdown_handler(): runs on EVERY
// esp_restart() (ours, the core's, the TWDT's software path) before the chip
// resets. A panic / hardware watchdog resets the pins to inputs anyway; setup()
// then drives them safe in its first lines (IO6 needs its pull-up - see README).
static void shutdownSafeOutputs() { shuttingDown = true; forceSafeOutputs(); }

void controlledRestart(uint8_t cause, uint8_t culprit, const char* why) {
  shuttingDown = true;                            // 2.5: set FIRST, MainControl stops writing outputs
  forceSafeOutputs();
  if (cause == CAUSE_TASK_HANG) evAdd(emc::EV_WDT_RESTART, culprit);
  rtcDiag.pendingCause = cause;
  rtcDiag.culprit = culprit;
  rtcDiagSeal();
  LOGF("\n[RESTART] %s\n", why);
  Serial.flush();
  esp_restart();
}

void fatalRestart(const char* what) {
  char msg[64];
  snprintf(msg, sizeof(msg), "fatal init error: %s", what);
  LOGLN(msg);
  delay(1000);
  controlledRestart(CAUSE_FATAL_INIT, 0xFF, msg);
}

void startTask(TaskFunction_t fn, const char* name, uint32_t stack, UBaseType_t prio, BaseType_t core) {
  TaskHandle_t h = NULL;
  if (xTaskCreatePinnedToCore(fn, name, stack, NULL, prio, &h, core) != pdPASS) fatalRestart(name);
  if (taskCount < MAX_TASKS) { taskHandles[taskCount] = h; taskNames[taskCount] = name; taskCount++; }
}

// 2.2: same, and remember how the task was made, so the supervisor can make it again
void startWdTask(WdClient c, TaskFunction_t fn, const char* name, uint32_t stack, UBaseType_t prio, BaseType_t core) {
  wdSpec[c].fn = fn; wdSpec[c].name = name; wdSpec[c].stack = stack; wdSpec[c].prio = prio; wdSpec[c].core = core;
  startTask(fn, name, stack, prio, core);
}

// 2.2: restart ONE hung display-side task. Runs in the supervisor.
// Not done (-> full controlled restart instead) when:
//   - the task is not a "soft" task or was not started with startWdTask,
//   - it holds the display or EEPROM lock (deleting it would block others),
//   - more than SOFT_RECOVERY_MAX soft restarts were needed in 10 minutes.
bool softRecoverTask(uint8_t c) {
  if (c >= WD_COUNT || !WD_SOFT[c] || wdSpec[c].fn == NULL) return false;
  TaskHandle_t h = (TaskHandle_t)wdHandle[c];
  if (h == NULL) return false;
  if (xSemaphoreGetMutexHolder(nextionMutex) == h || xSemaphoreGetMutexHolder(eepromMutex) == h) return false;
  if (!wdBudget.allow(millis(), SOFT_RECOVERY_WINDOW_MS, SOFT_RECOVERY_MAX)) return false;

  portENTER_CRITICAL(&wdMux);
  wdActiveMask = wdActiveMask & ~(1u << c);      // not watched until the new task checks in
  portEXIT_CRITICAL(&wdMux);
  wdHandle[c] = NULL;
#if EMC_TEST_COMMANDS
  if (testHang == (int)c) testHang = -1;          // "hang ..." test: the new task must not hang again
#endif
  int slot = -1;                                  // 2.3: nobody may read the stack of a deleted task
  portENTER_CRITICAL(&taskMux);
  for (int i = 0; i < taskCount; i++) if (taskHandles[i] == h) { taskHandles[i] = NULL; slot = i; }
  portEXIT_CRITICAL(&taskMux);
  vTaskDelete(h);
  TaskHandle_t nh = NULL;
  if (xTaskCreatePinnedToCore(wdSpec[c].fn, wdSpec[c].name, wdSpec[c].stack, NULL, wdSpec[c].prio, &nh,
                              wdSpec[c].core) != pdPASS) {
    return false;                                 // could not make it again: full restart
  }
  if (slot >= 0) { portENTER_CRITICAL(&taskMux); taskHandles[slot] = nh; portEXIT_CRITICAL(&taskMux); }
  wdLastCheckIn[c] = millis();
  DIAG_INC(taskRecoveries);
  evAdd(emc::EV_TASK_RECOVERED, c);
  LOGF("[WDT] task %s did not answer: restarted on its own, therapy keeps running\n", WD_NAMES[c]);
  return true;
}

void watchdogSupervisorTask(void* pv) {
  esp_task_wdt_add(NULL);
  for (;;) {
    for (int i = 0; i < WD_COUNT; i++) {
      if (!(wdActiveMask & (1u << i))) continue;
      uint32_t last = wdLastCheckIn[i];          // read first, then the clock: age never negative
      uint32_t age  = millis() - last;
      if (age > WD_TIMEOUT_MS[i]) {
        if (WD_SOFT[i] && softRecoverTask((uint8_t)i)) continue;   // 2.2: therapy keeps running
        char msg[80];
        snprintf(msg, sizeof(msg), "watchdog: task %s silent for %lu ms", WD_NAMES[i], (unsigned long)age);
        controlledRestart(CAUSE_TASK_HANG, (uint8_t)i, msg);
      }
    }
    testHangPoint(WD_SUPERVISOR);   // "hang sup": stop feeding -> the hardware TWDT must reset the chip
    esp_task_wdt_reset();
    vTaskDelay(pdMS_TO_TICKS(WD_SUPERVISOR_PERIOD_MS));
  }
}

// =====================================================================
//  9. RESET LOG + WARM RESTART STATE
// =====================================================================
uint32_t fnv1a(const void* data, size_t len) { return emc::fnv1a(data, (uint32_t)len); }

void rtcDiagSeal() { rtcDiag.crc = fnv1a(&rtcDiag, offsetof(RtcDiag, crc)); }

// ---- 2.1: event log ----
// One line per event: what happened, when (ms since boot) and in which boot.
// During an ESD test, read it with the "log" command after each discharge.
void evAdd(uint8_t type, uint8_t arg) {
  portENTER_CRITICAL(&evMux);
  evLog.add(millis(), (uint16_t)rtcDiag.bootCount, type, arg);
  portEXIT_CRITICAL(&evMux);
}

void printEventLog() {
  static emc::EventLog copy;                     // static: 528 bytes, keep it off the task stack
  portENTER_CRITICAL(&evMux);
  copy = evLog;
  portEXIT_CRITICAL(&evMux);
  Serial.printf("---- event log: now boot %lu, %lu ms ----\n", (unsigned long)rtcDiag.bootCount, (unsigned long)millis());
  printEventLogOf(copy);
}

void printEventLogOf(const emc::EventLog& copy) {
  Serial.printf("---- %u events kept, %lu since power-on ----\n", (unsigned)copy.count, (unsigned long)copy.total);
  for (int i = 0; i < copy.count; i++) {
    const emc::EventEntry& e = copy.at(i);
    if (!copy.entryValid(i)) { Serial.printf("   (entry %d corrupted)\n", i); continue; }   // 2.4
    Serial.printf("boot %3u  %9lu ms  %-26s %u\n", (unsigned)e.boot, (unsigned long)e.ms,
                  emc::eventName(e.type), (unsigned)e.arg);
  }
  Serial.println("----");
}


const char* resetReasonName(esp_reset_reason_t r) {
  switch (r) {
    case ESP_RST_POWERON:   return "POWER_ON";
    case ESP_RST_EXT:       return "EXT_PIN";
    case ESP_RST_SW:        return "SOFTWARE";
    case ESP_RST_PANIC:     return "PANIC";
    case ESP_RST_INT_WDT:   return "INT_WDT";
    case ESP_RST_TASK_WDT:  return "TASK_WDT";
    case ESP_RST_WDT:       return "OTHER_WDT";
    case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
    case ESP_RST_BROWNOUT:  return "BROWNOUT";
    case ESP_RST_SDIO:      return "SDIO";
    default:                return "UNKNOWN";
  }
}

const char* wdName(uint8_t id) {
  if (id < WD_COUNT) return WD_NAMES[id];
  if (id == WD_SUPERVISOR) return "Supervisor";
  return "-";
}

void bootReadResetCause() {
  bootReset = esp_reset_reason();
  bool valid = (bootReset != ESP_RST_POWERON) && rtcDiag.magic == RTC_DIAG_MAGIC &&
               rtcDiag.crc == fnv1a(&rtcDiag, offsetof(RtcDiag, crc));
  if (!valid) {
    memset(&rtcDiag, 0, sizeof(rtcDiag));
    rtcDiag.magic = RTC_DIAG_MAGIC;
    rtcDiag.culprit = 0xFF;
  }
  if (rtcDiag.emcMode > 2) rtcDiag.emcMode = 0;   // 3.0: field = active test profile (0..2)
  bootCause   = rtcDiag.pendingCause;
  bootCulprit = rtcDiag.culprit;
  rtcDiag.pendingCause = CAUSE_NONE;
  rtcDiag.culprit = 0xFF;
  rtcDiag.bootCount++;
  rtcDiagSeal();

  bootAbnormal = bootReset == ESP_RST_PANIC || bootReset == ESP_RST_INT_WDT ||
                 bootReset == ESP_RST_TASK_WDT || bootReset == ESP_RST_WDT ||
                 bootReset == ESP_RST_BROWNOUT ||
                 (bootReset == ESP_RST_SW && (bootCause == CAUSE_TASK_HANG || bootCause == CAUSE_FATAL_INIT));
  // Only the MCU restarted (display kept running) -> no splash page, no long boot delays
  coldStart = !(bootReset == ESP_RST_SW || bootReset == ESP_RST_PANIC || bootReset == ESP_RST_INT_WDT ||
                bootReset == ESP_RST_TASK_WDT || bootReset == ESP_RST_WDT);
}

void bootLogResetToEeprom() {
  uint16_t n = 0;
  EEPROM.get(EEPROM_ADDR_ABN_RESETS, n);
  if (n == 0xFFFF) n = 0;
  if (bootAbnormal) {
    n++;
    EEPROM.put(EEPROM_ADDR_ABN_RESETS, n);
    EEPROM.write(EEPROM_ADDR_LAST_RESET, (uint8_t)bootReset);
    EEPROM.write(EEPROM_ADDR_LAST_HUNG_TASK, bootCulprit);
    eepromCommit();
  }
  SYSF("[BOOT] reset=%s  restartCause=%u  hungTask=%s  boots since power-on=%lu  abnormal resets (total)=%u\n",
                resetReasonName(bootReset), (unsigned)bootCause, wdName(bootCulprit),
                (unsigned long)rtcDiag.bootCount, (unsigned)n);
  if (!bootAbnormal && n > 0) {
    SYSF("[BOOT] last abnormal reset: %s, hung task %s\n",
                  resetReasonName((esp_reset_reason_t)EEPROM.read(EEPROM_ADDR_LAST_RESET)),
                  wdName(EEPROM.read(EEPROM_ADDR_LAST_HUNG_TASK)));
  }
}

void warmSave() {
  WarmState w;
  memset(&w, 0, sizeof(w));
  w.magic     = WARM_MAGIC;
  w.mode      = therapyMode;
  w.piState   = (uint8_t)presvaaiCurrentState;
  w.fresPhase = (uint8_t)fresPhase;
  portENTER_CRITICAL(&timerMux);
  w.h = hours; w.m = minutes; w.s = seconds;
  portEXIT_CRITICAL(&timerMux);
  w.fluidDeliveredMs = fluidDeliveredMs;
  w.count  = count;
  w.vAtmMv = vAtmMv;
  w.crc    = fnv1a(&w, offsetof(WarmState, crc));
  rtcWarm  = w;
}

void warmClear() { rtcWarm.magic = 0; }

bool warmValidFor(uint8_t mode) {
  if (bootReset == ESP_RST_POWERON) return false;
  if (rtcWarm.magic != WARM_MAGIC) return false;
  if (rtcWarm.crc != fnv1a(&rtcWarm, offsetof(WarmState, crc))) return false;
  if (rtcWarm.mode != mode) return false;
  if (rtcWarm.h > MAX_TIMER_HOURS || rtcWarm.m > MAX_TIMER_MINUTES || rtcWarm.s > 59) return false;
  return true;
}

// =====================================================================
//  10. EEPROM HELPERS
// =====================================================================
void eepromLock()   { if (eepromMutex) xSemaphoreTake(eepromMutex, portMAX_DELAY); }
void eepromUnlock() { if (eepromMutex) xSemaphoreGive(eepromMutex); }

bool performEepromUpdate(int address, uint8_t value) {
  if (EEPROM.read(address) != value) { EEPROM.write(address, value); return true; }
  return false;
}

template <typename T>
bool performEepromPut(int address, const T& newValue) {
  T oldValue;
  EEPROM.get(address, oldValue);
  if (memcmp(&oldValue, &newValue, sizeof(T)) != 0) { EEPROM.put(address, newValue); return true; }
  return false;
}

// 2.3: checksum over every saved therapy setting (mode, brightness, PRESVAA,
// FRESVAA incl. the cycle count, PRESVAAi). It is written with EVERY commit.
// At boot a wrong checksum means the settings were corrupted (flash fault,
// ESD during a write): the therapy is then NOT resumed (technical alarm,
// exactly like out-of-range settings in 2.0 - 2.2).
static const uint8_t SETTINGS_ADDR[] = {
  EEPROM_ADDR_MASTER_MODE, EEPROM_ADDR_BRIGHTNESS, EEPROM_ADDR_PRESVAA_PRESSURE,
  EEPROM_ADDR_PRESVAAI_PRESSURE, EEPROM_ADDR_PRESVAAI_RUN_H, EEPROM_ADDR_PRESVAAI_RUN_M,
  EEPROM_ADDR_PRESVAAI_REST_H, EEPROM_ADDR_PRESVAAI_REST_M
};

uint32_t settingsCrc() {
  uint8_t buf[sizeof(SETTINGS_ADDR) + 28];
  int n = 0;
  for (size_t i = 0; i < sizeof(SETTINGS_ADDR); i++) buf[n++] = EEPROM.read(SETTINGS_ADDR[i]);
  for (int a = EEPROM_ADDR_FRESVAA_PRESSURE; a < EEPROM_ADDR_FRESVAA_COUNT + 4; a++) buf[n++] = EEPROM.read(a);   // 20..47
  return emc::fnv1a(buf, (uint32_t)n);
}

void settingsSeal() {
  uint32_t c = settingsCrc();
  performEepromPut(EEPROM_ADDR_SETTINGS_CRC, c);
  performEepromUpdate(EEPROM_ADDR_SEAL, SEAL_MAGIC);
}

// 0 = checksum OK, 1 = never sealed (written by firmware <= 2.2: accepted once), 2 = WRONG
int settingsCheck() {
  if (EEPROM.read(EEPROM_ADDR_SEAL) != SEAL_MAGIC) return 1;
  uint32_t c = 0;
  EEPROM.get(EEPROM_ADDR_SETTINGS_CRC, c);
  return c == settingsCrc() ? 0 : 2;
}

void eepromCommit() { settingsSeal(); EEPROM.commit(); }

void eepromIncByte(int addr) {                   // saturating counter (0xFF = never written)
  uint8_t v = EEPROM.read(addr);
  if (v == 0xFF) v = 0;
  if (v < 254) v++;
  EEPROM.write(addr, v);
}

// =====================================================================
//  11. SENSOR + MOTOR + PID
// =====================================================================
void sortU16(uint16_t* a, int n) { emc::sortU16(a, n); }

// ---------------------------------------------------------------------
// Pump PWM (2.1). 2.0 used analogWrite(), which in core 2.0.14 calls
// ledcSetup() + ledcAttachPin() on EVERY call: the PWM timer was re-
// configured 20 times a second, giving a short glitch on the pump drive
// each time (extra conducted/radiated noise and a pump "tick").
// Now the channel is set up ONCE and only the duty cycle is written.
// ---------------------------------------------------------------------
void pumpPwmInit() {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttachChannel(MOTOR_PIN, PUMP_PWM_HZ, 8, PUMP_LEDC_CHANNEL);
  ledcWrite(MOTOR_PIN, MOTOR_PWM_OFF);
#else
  ledcSetup(PUMP_LEDC_CHANNEL, PUMP_PWM_HZ, 8);
  ledcWrite(PUMP_LEDC_CHANNEL, MOTOR_PWM_OFF);     // duty set BEFORE the pin is connected: no low glitch
  ledcAttachPin(MOTOR_PIN, PUMP_LEDC_CHANNEL);
#endif
}

// ESD can corrupt the GPIO matrix: re-route the PWM signal to the pin (same
// register value, no glitch). Called every second from refreshOutputs().
void pumpPwmReassert() {
#if ESP_ARDUINO_VERSION_MAJOR < 3
  pinMatrixOutAttach(MOTOR_PIN, LEDC_LS_SIG_OUT0_IDX + PUMP_LEDC_CHANNEL, false, false);
#endif
}

static inline void pumpWriteDuty(uint32_t duty) {
  if (shuttingDown && duty != MOTOR_PWM_OFF) duty = MOTOR_PWM_OFF;   // 2.5: only OFF during a restart
  pumpDutyNow = duty;                             // 2.3: remembered for the PWM self-check
  pumpDutyMs  = millis();
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(MOTOR_PIN, duty);
#else
  ledcWrite(PUMP_LEDC_CHANNEL, duty);             // 255 -> full on (= pump OFF, input inverted)
#endif
}

// core 2.0.x stores a written duty of 255 (8 bit = all bits set) as 256
// ("fully on"), and ledcRead() returns 256. Compare read-backs with this.
static inline uint32_t pumpDutyExpected(uint32_t written) {
#if ESP_ARDUINO_VERSION_MAJOR < 3
  return written == 255 ? 256 : written;
#else
  return written;
#endif
}

void setMotor(float e) {                          // effort 0..255 (0 = off)
  e = constrain(e, 0.0f, 255.0f);
  pumpWriteDuty(MOTOR_PWM_OFF - (int)e);
}
void motorOff() { effort = 0; pumpWriteDuty(MOTOR_PWM_OFF); }

// 2.3: every second (MainControl task, the only writer of the duty): the pump
// PWM must still run at 1 kHz with the duty that was written. ESD can upset
// the LEDC registers; if so, the channel is set up again (still OFF first,
// then the wanted duty). The duty is compared only if it was written >= 3 ms
// ago (a new duty takes effect at the next 1 ms PWM period), and a mismatch
// must be seen twice in a row.
void pumpPwmCheck() {
  static uint8_t dutyMiss = 0;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  uint32_t f = ledcReadFreq(MOTOR_PIN);
  uint32_t d = ledcRead(MOTOR_PIN);
#else
  uint32_t f = (uint32_t)ledcReadFreq(PUMP_LEDC_CHANNEL);
  uint32_t d = ledcRead(PUMP_LEDC_CHANNEL);
#endif
  // core 2.0.x: ledcReadFreq() returns 0 while the duty is 0 (= pump at FULL effort,
  // inverted input), so the frequency is only judged when the duty is not 0
  bool freqBad = (d != 0) &&
                 (f < (uint32_t)(PUMP_PWM_HZ - PWM_FREQ_TOL_HZ) || f > (uint32_t)(PUMP_PWM_HZ + PWM_FREQ_TOL_HZ));
  bool dutyChecked = millis() - pumpDutyMs >= 3;
  uint32_t dExp = pumpDutyExpected(pumpDutyNow);
  if (dutyChecked) dutyMiss = (d != dExp) ? (uint8_t)(dutyMiss + 1) : 0;
  // 2.4: every deviation is recorded (also single ones that need no re-init)
  if (d != 0) {
    uint32_t err = f > PUMP_PWM_HZ ? f - PUMP_PWM_HZ : PUMP_PWM_HZ - f;
    if (err > diag.pwmMaxFreqErrHz) diag.pwmMaxFreqErrHz = err;
  }
  if (freqBad) DIAG_INC(pwmFreqDev);
  if (dutyChecked && d != dExp) DIAG_INC(pwmDutyDev);
  if (freqBad || (dutyChecked && d != dExp)) {
    static uint32_t lastEv = 0;
    if (lastEv == 0 || millis() - lastEv > 10000) { lastEv = millis() | 1; evAdd(emc::EV_PWM_DEVIATION, freqBad ? 1 : 2); }
  }
  if (!freqBad && dutyMiss < 2) return;
  uint32_t want = pumpDutyNow;
  pumpPwmInit();                                  // OFF, 1 kHz, pin routed
  pumpWriteDuty(want);
  dutyMiss = 0;
  DIAG_INC(pwmReinits);
  evAdd(emc::EV_PWM_REINIT, freqBad ? 1 : 2);
  LOGF("[PWM] pump PWM was wrong (%lu Hz, duty %lu, expected %lu): set up again\n",
       (unsigned long)f, (unsigned long)d, (unsigned long)want);
}

// ---------------------------------------------------------------------
// Background pressure sampler (2.1)
//   esp_timer, every 250 us (4 kHz), runs in the esp_timer task.
//   2.0 took 16 samples back-to-back (~0.8 ms) once every 50 ms: a 1 kHz
//   ripple (IEC 61000-4-3 uses 80 % AM at 1 kHz) or 50 Hz mains ripple
//   (IEC 61000-4-8) was caught at a random phase and showed up as a
//   pressure error of up to the full ripple size. The 100 ms window spans
//   whole periods of 1 kHz, 50 Hz and 60 Hz, so they average to zero.
// ---------------------------------------------------------------------
void samplerCallback(void* arg) {
  int mv;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  mv = (int)analogReadMilliVolts(SENSOR_PIN);     // core 3.x caches the calibration itself
#else
  int raw = adc1_get_raw(SENSOR_ADC_CH);
  mv = (raw < 0) ? 0 : (int)esp_adc_cal_raw_to_voltage((uint32_t)raw, &adcChars);
#endif
#if EMC_INJECT                                    // bench simulation of interference
  static uint32_t lcg = 1, phase = 0;
  uint32_t now = millis();
  mv += injOffsetMv;
  if (injJumpUntil && (int32_t)(injJumpUntil - now) > 0) mv -= 800;   // ~ +100 mmHg for 60 ms
  if (injSineMv > 0 && injSineHz > 0) {
    phase += (uint32_t)(injSineHz * 4294967296.0f / 4000.0f);        // phase step per 250 us
    mv += (int)(injSineMv * sinf(phase * (6.28318530718f / 4294967296.0f)));
  }
  if (injSpikeUntil && (int32_t)(injSpikeUntil - now) > 0) {
    lcg = lcg * 1664525u + 1013904223u;
    if ((lcg >> 24) % 50 == 0) mv = 3300;                          // ~8 rail spikes per 100 ms
  }
#endif
  if (mv < 0) mv = 0;
  if (mv > 65535) mv = 65535;
#if ESP_ARDUINO_VERSION_MAJOR < 3
  // 2.5: battery burst, one ADC2 sample per 250 us tick, 8 samples = 2 ms
  // (two whole periods of a 1 kHz ripple). Same task as the pressure sample.
  if (battBurstReq && !battBurstDone) {
    int r = 0;
    if (adc2_get_raw(BATT_ADC2_CH, ADC_WIDTH_BIT_12, &r) == ESP_OK) { battAcc += (uint32_t)r; battN++; }
    else if (++battErr > 16) { battErr = 0; battN = 0; battAcc = 0; battBurstReq = false; }   // ADC2 busy: give up this burst
    if (battN >= 8) {
      battBurstRaw = (uint16_t)(battAcc / battN);
      // 3.0: charger input, read 3 times right after the burst (the CHARGE
      // divider is 30M/10M: the ADC sample capacitor needs the extra reads to
      // settle from the battery channel); the last read is used.
      int cr = 0;
      for (int k = 0; k < 3; k++) adc2_get_raw(CHARGE_ADC2_CH, ADC_WIDTH_BIT_12, &cr);
      chargeRaw = (uint16_t)(cr < 0 ? 0 : cr);
      battAcc = 0; battN = 0; battErr = 0;
      battBurstReq = false;
      battBurstDone = true;
    }
  }
#endif
  uint32_t tUs = (uint32_t)esp_timer_get_time();
  portENTER_CRITICAL(&ringMux);
  // 2.4: the block is chosen by the sample's real time (1 ms slots of the
  // timer clock), so esp_timer jitter or a late / lost sample cannot shift the
  // 1 ms blocks (which must each span one 1 kHz period).
  pRing.pushAt((uint16_t)mv, tUs, SENSOR_MV_MIN, SENSOR_MV_MAX);
  sTiming.sample(tUs, SAMPLER_PERIOD_US, SAMPLER_OVERRUN_BURST);   // 2.4: overruns / missed samples
  portEXIT_CRITICAL(&ringMux);
}

void samplerStart() {
#if ESP_ARDUINO_VERSION_MAJOR < 3
  adc1_config_width(ADC_WIDTH_BIT_12);
  adc1_config_channel_atten(SENSOR_ADC_CH, ADC_ATTEN_DB_11);
  esp_adc_cal_characterize(ADC_UNIT_1, ADC_ATTEN_DB_11, ADC_WIDTH_BIT_12, 1100, &adcChars);
  battAdcInit();                                  // 2.5: ADC2 battery channel set up here, once
#endif
  portENTER_CRITICAL(&ringMux);
  pRing.reset();
  portEXIT_CRITICAL(&ringMux);
  esp_timer_create_args_t a = {};
  a.callback = samplerCallback;
  a.dispatch_method = ESP_TIMER_TASK;
  a.name = "psampler";
  if (esp_timer_create(&a, &samplerTimer) != ESP_OK ||
      esp_timer_start_periodic(samplerTimer, SAMPLER_PERIOD_US) != ESP_OK) {
    fatalRestart("pressure sampler");
  }
}

// 3.0: FAST over-vacuum safety path. Runs every 10 ms in MainControl, before
// the PID, independent of the 100 ms window and the 50 ms PID cycle: median of
// the newest 8 x 1 ms blocks (a single wrong block cannot move a median). Two
// checks in a row above OVER_VAC -> vacuum pump OFF at once (~30 ms worst
// case). The pump stays off until the reading is 20 mmHg below the limit for
// 500 ms. A missing fast reading changes nothing here (the normal path then
// has no reading either and pauses the pump).
void fastSafetyCheck() {
  static emc::PressureRing rc;
  static uint8_t over = 0;
  static uint32_t clearSince = 0;
  portENTER_CRITICAL(&ringMux);
  rc = pRing;
  portEXIT_CRITICAL(&ringMux);
  float mv = 0;
  if (!emc::ringFastMv(rc, FAST_SAFETY_BLOCKS, FAST_SAFETY_MIN_VALID, &mv)) return;
  float v = (vAtmMv - mv) / MV_PER_MMHG;
  fastVac = v;
  if (v > OVER_VAC) {
    if (over < 255) over++;
    if (over >= FAST_SAFETY_CONFIRM && !overVacTrip) {
      overVacTrip = true;
      motorOff();
      DIAG_INC(fastSafetyTrips);
      evAdd(emc::EV_OVERVAC_FAST, (uint8_t)(v > 255 ? 255 : v));
      LOGF("[SAFETY] fast path: %.0f mmHg > %.0f -> vacuum pump OFF\n", v, OVER_VAC);
    }
  } else {
    over = 0;
  }
  if (overVacTrip) {
    if (v < OVER_VAC - FAST_SAFETY_RELEASE) {
      if (clearSince == 0) clearSince = millis() | 1;
      else if (millis() - clearSince >= FAST_SAFETY_RELEASE_MS) { overVacTrip = false; clearSince = 0; }
    } else {
      clearSince = 0;
    }
    if (overVacTrip) motorOff();
  }
}

// 2.3: the sampler stopped delivering for 1 s (stuck timer, ADC upset by ESD):
// stop it, set the ADC up again and restart it. At most every 2 s. Meanwhile the
// pump stays paused (no valid reading) and the sensor-fault alarm runs as before.
void samplerService() {
  // 2.4: sampler timing -> counters; repeated overruns -> event (once per burst)
  {
    emc::SampleTiming t;
    portENTER_CRITICAL(&ringMux);
    t = sTiming;
    if (sTiming.repeated) sTiming.clearRepeated();
    portEXIT_CRITICAL(&ringMux);
    diag.sampOverruns = t.late; diag.sampMissed = t.missedEst; diag.sampMaxGapUs = t.maxGapUs; diag.sampBursts = t.bursts;
    if (t.repeated) {
      evAdd(emc::EV_SAMPLER_OVERRUN, (uint8_t)(t.maxConsecLate > 255 ? 255 : t.maxConsecLate));
      LOGF("[SENSOR] repeated sampler overruns (%lu in a row)\n", (unsigned long)t.maxConsecLate);
    }
  }
  if (!samplerStalled || samplerStallSinceMs == 0) return;
  uint32_t now = millis();
  if (now - samplerStallSinceMs < SAMPLER_RESTART_AFTER_MS) return;
  if (samplerLastRestartMs != 0 && now - samplerLastRestartMs < 2000) return;
  samplerLastRestartMs = now;
  if (samplerTimer) esp_timer_stop(samplerTimer);
#if ESP_ARDUINO_VERSION_MAJOR < 3
  adc1_config_width(ADC_WIDTH_BIT_12);
  adc1_config_channel_atten(SENSOR_ADC_CH, ADC_ATTEN_DB_11);
#endif
  portENTER_CRITICAL(&ringMux);
  samplerLowBase  += pRing.lowSamples;
  samplerHighBase += pRing.highSamples;
  pRing.reset();
  sTiming.primed = false;                         // the restart gap is not an overrun
  portEXIT_CRITICAL(&ringMux);
  bool ok = samplerTimer && esp_timer_start_periodic(samplerTimer, SAMPLER_PERIOD_US) == ESP_OK;
  DIAG_INC(samplerRestarts);
  evAdd(emc::EV_SAMPLER_RESTART, ok ? 1 : 0);
  LOGF("[SENSOR] pressure sampler stalled: restarted (%s)\n", ok ? "ok" : "FAILED");
}

// Reading of the last 100 ms window. false = no valid reading (too many bad
// samples in the window, or the sampler has stopped).
bool samplerReading(float* mvOut) {
  static emc::PressureRing copy;                 // static: keep 220 bytes off the caller's stack
  static uint32_t lastSamples = 0, lastMs = 0;
  portENTER_CRITICAL(&ringMux);
  copy = pRing;
  portEXIT_CRITICAL(&ringMux);

  // sampler alive? Expect 4 samples per ms; fewer than half of that = stalled.
  uint32_t now = millis();
  uint32_t el = now - lastMs;
  if (lastMs != 0 && el >= 40) {
    bool stalled = (copy.samples - lastSamples) < el * 2;
    if (stalled && !samplerStalled) { DIAG_INC(samplerStalls); evAdd(emc::EV_SAMPLER_STALL, 0); samplerStallSinceMs = now; }
    if (!stalled) samplerStallSinceMs = 0;
    samplerStalled = stalled;
  }
  if (lastMs == 0 || el >= 40) { lastSamples = copy.samples; lastMs = now; }
  diag.adcLowSamples  = samplerLowBase + copy.lowSamples;      // 2.3: ADC saturation (diagnostics)
  diag.adcHighSamples = samplerHighBase + copy.highSamples;
  if (samplerStalled) { lastValidBlocks = 0; return false; }

  int nv = 0;
  // 3.0: strict reading - full 100 ms window, >= 75 % valid 1 ms blocks, >= 60 % in
  // each 20 ms part (one 50 Hz period). Otherwise no reading: the pump pauses.
  bool ok = emc::ringReadingStrict(copy, SAMPLER_MIN_VALID_PCT, SAMPLER_TRIM_PCT, SAMPLER_MIN_SEG_PCT, mvOut, &nv);
  lastValidBlocks = nv;
  return ok;
}

// Old interface: one reading in mV (or 0 if not valid)
float readMv() {
  float mv = 0;
  return samplerReading(&mv) ? mv : 0.0f;
}

void tare() {                                  // motor off, system vented
  motorOff();
  delay(300);                                  // > 100 ms window: only pump-off samples in it
  float s = 0;
  int n = 0;
  for (int i = 0; i < 16; i++) {
    float mv = 0;
    if (samplerReading(&mv)) { s += mv; n++; }
    delay(20);
  }
  vAtmMv = n ? s / n : 0;
  LOGF("Tare: atmosphere = %.0f mV (%d readings)\n", vAtmMv, n);
}

// Stopped at boot -> tare and save. Resuming a therapy -> the wound may still
// hold vacuum, so use the last saved atmosphere value instead of re-taring.
// 2.3: the saved value has a check word (its bit-inverted copy). A value
// whose check word does not match is not used (default 3100 mV instead, as
// for an out-of-range value). Values saved by <= 2.2 have no check word yet:
// accepted (range check only) and protected from the next tare on.
void initAtmosphere(bool allowTare) {
  uint16_t saved = 0, chk = 0;
  EEPROM.get(EEPROM_ADDR_ATM_MV, saved);
  EEPROM.get(EEPROM_ADDR_ATM_CHECK, chk);
  if (allowTare) {
    tare();
    // 2.5: the MP3V5050V is a gauge sensor: its atmosphere reading hardly
    // drifts between boots. A new tare far from a valid saved value means the
    // line was NOT vented (vacuum still in the wound line): keep the saved one.
    bool savedOk = saved >= ATM_MV_MIN && saved <= ATM_MV_MAX &&
                   (chk == 0x0000 || chk == 0xFFFF || chk == (uint16_t)~saved);
    if (savedOk && fabsf(vAtmMv - saved) > TARE_MAX_DRIFT_MV) {
      evAdd(emc::EV_SETTINGS_BAD, 3);              // 3 = tare refused (not vented)
      SYSF("[BOOT] tare %.0f mV differs from saved %u mV by more than %d mV: line not vented? saved value used\n",
           vAtmMv, (unsigned)saved, TARE_MAX_DRIFT_MV);
      vAtmMv = saved;
      return;
    }
    if (vAtmMv >= ATM_MV_MIN && vAtmMv <= ATM_MV_MAX) {
      uint16_t v = (uint16_t)vAtmMv;
      uint16_t c = (uint16_t)~v;
      bool ch = performEepromPut(EEPROM_ADDR_ATM_MV, v);
      ch |= performEepromPut(EEPROM_ADDR_ATM_CHECK, c);
      if (ch) eepromCommit();
      return;
    }
  }
  bool hasCheck = (chk != 0x0000 && chk != 0xFFFF);
  bool chkOk = !hasCheck || chk == (uint16_t)~saved;
  if (!chkOk) {
    evAdd(emc::EV_SETTINGS_BAD, 2);
    LOGF("[BOOT] saved atmosphere value failed its check word: not used\n");
  }
  vAtmMv = (chkOk && saved >= ATM_MV_MIN && saved <= ATM_MV_MAX) ? saved : 3100;
  LOGF("Using saved atmosphere = %.0f mV\n", vAtmMv);
}

// One invalid reading: ignored (pump paused for that cycle). SENSOR_FAULT_CONFIRM
// invalid readings in a row: confirmed sensor fault -> alarm (as before).
// 2.1: a valid reading then passes the jump filter before the IIR filter.
void readVacuum() {
  float mv = 0;
  bool ok = samplerReading(&mv);
  // 2.5: also invalid: more than SENSOR_ABOVE_ATM_MV above atmosphere (pressure
  // above ambient is impossible here; 3250 mV was far too generous)
  if (!ok || mv < SENSOR_MV_MIN || mv > SENSOR_MV_MAX || mv > vAtmMv + SENSOR_ABOVE_ATM_MV) {
    sampleBad = true;
    DIAG_INC(sensorGlitches);
    if (sensorBadCount < 255) sensorBadCount++;
    sensorGoodCount = 0;
    if (sensorBadCount >= SENSOR_FAULT_CONFIRM && !sensorFault) {
      sensorFault = true; DIAG_INC(sensorFaults);
      persistSensorFault = true;                  // 2.3: counted in EEPROM by the Diag task
      evAdd(emc::EV_SENSOR_FAULT, samplerStalled ? 1 : 0);
    }
    return;
  }
  sampleBad = false;
  sensorBadCount = 0;
  // 2.4: one valid reading is not enough to trust the sensor again: the fault
  // stays (pumps off) until SENSOR_RECOVER_CONFIRM valid readings in a row.
  if (sensorFault) {
    if (sensorGoodCount < 255) sensorGoodCount++;
    if (sensorGoodCount >= SENSOR_RECOVER_CONFIRM) { sensorFault = false; sensorGoodCount = 0; }
  } else {
    sensorGoodCount = 0;
  }
  instVac = (vAtmMv - mv) / MV_PER_MMHG;
  if (!vacPrimed) {                            // no slow ramp from 0 after a restart
    vac = instVac; vacPrimed = true; jumpFilter.reset();
    jumpFilter.update(instVac, JUMP_MAX_MMHG, JUMP_MAX_HOLD, NULL);
    return;
  }
  // A RISE of vacuum while the pump runs is expected (a small volume can be pumped
  // down fast): never held, so the PID sees it without delay (no overshoot).
  // Held are: any jump while the pump is off, and sudden drops.
  bool pumpRising = (effort > 0.0f) && (instVac >= jumpFilter.last);
  bool held = false;
  float v = jumpFilter.update(instVac, pumpRising ? 1e9f : JUMP_MAX_MMHG, JUMP_MAX_HOLD, &held);
  if (held) {
    static uint32_t lastHoldLog = 0;
    DIAG_INC(plausHolds);
    if (millis() - lastHoldLog > 1000) { lastHoldLog = millis(); evAdd(emc::EV_PLAUS_HOLD, (uint8_t)min(255.0f, fabsf(instVac - vac))); }
  }
  vac = (1.0f - VAC_IIR_NEW) * vac + VAC_IIR_NEW * v;
}

// 2.1: with the pump OFF the vacuum can only stay or fall. A reading that
// RISES 25 mmHg for 10 s is not real (e.g. an RF-induced sensor offset):
// technical alarm, so the user is told the display value cannot be trusted.
void updatePlausibility(float dt) {
  bool active = (therapyMode != MODE_STOPPED) && !sampleBad && !sensorFault;
  bool pumpOff = (effort <= 0.0f);
  bool a = riseDet.update(vac, pumpOff, active, (uint32_t)(dt * 1000.0f), RISE_MMHG, RISE_SETTLE_MS, RISE_CONFIRM_MS);
  if (a && !plausAlarm) {
    DIAG_INC(plausRiseAlarms);
    evAdd(emc::EV_PLAUS_RISE, (uint8_t)min(255.0f, vac));
    LOGLN("[ALARM] technical: vacuum reading rises while the pump is off (implausible)");
  }
  plausAlarm = a;
}

void resetPid() { integ = 0; dFilt = 0; lastMeas = vac; holding = false; }

void setTargetMmHg(float mmHg) {
  setpoint = constrain(mmHg, (float)PRESSURE_SETPOINT_MIN, (float)PRESSURE_SETPOINT_MAX);
  resetPid();
  targetReached = false;
}

void controlStep(float dt) {
  readVacuum();
  updatePlausibility(dt);

  if (motorflag != 1) {                        // not running
    motorRunning = false; motorOff(); resetPid(); pressureOk = true; return;
  }
  motorRunning = true;

  // safety: confirmed sensor fault, or over-vacuum on the filtered OR the raw
  // reading (a spike can only stop the pump early, never keep it running)
  // 3.0: + the fast safety path (overVacTrip), checked every 10 ms on its own
  if (sensorFault || overVacTrip || vac > OVER_VAC || (!sampleBad && instVac > OVER_VAC)) {
    loadBuzz = false;                          // 3.1: do not leave the test buzzer on
    motorOff(); resetPid(); pressureOk = false; return;
  }
  if (sampleBad) {                             // single bad reading: pause pump, keep PID state
    motorOff(); return;
  }

  // 3.0: test load profiles (EMC lab). No PID: the vacuum pump runs at full
  // effort with soft start, paused above 250 mmHg, restarted below 200 mmHg.
  //   profile 1: vacuum pump + fluid pump (0.5 s later) + buzzer pulses +
  //              display at full backlight with values every 500 ms
  //   profile 2: 30 s cycle (table): vacuum alone 10 s, off, maximum load
  //              (vacuum + fluid + buzzer), off, fast ON/OFF 1 s steps
  if (testProfile) {
    static const struct { uint16_t atMs; uint8_t vac, fluid, buzz; } SEQ[] = {
      {     0, 1, 0, 0 }, { 10000, 0, 0, 0 }, { 15000, 1, 0, 1 }, { 15500, 1, 1, 1 },
      { 17000, 1, 1, 0 }, { 20000, 0, 0, 0 }, { 22000, 1, 0, 0 }, { 23000, 0, 0, 0 },
      { 24000, 1, 0, 0 }, { 25000, 0, 0, 0 }, { 26000, 1, 0, 0 }, { 27000, 0, 0, 0 },
    };
    if (vac > TEST_HIGH_MMHG) testPause = true;
    else if (vac < TEST_LOW_MMHG) testPause = false;
    bool vacOn = true;
    uint32_t el = millis() - testStartMs;
    if (testProfile == 2) {
      uint32_t ph = el % TEST_CYCLE_MS;
      int k = 0;
      for (int i = 0; i < (int)(sizeof(SEQ) / sizeof(SEQ[0])); i++) if (ph >= SEQ[i].atMs) k = i;
      vacOn = SEQ[k].vac; loadFluid = SEQ[k].fluid; loadBuzz = SEQ[k].buzz;
      diag.testCycles = el / TEST_CYCLE_MS;
    } else {
      loadFluid = el >= 500;
      loadBuzz = (el % 2000) < 200;
    }
    float target = (vacOn && !testPause) ? 255.0f : 0.0f;
    effort = emc::rampUp(effort, target, PUMP_RAMP_PER_S, dt);
    setMotor(effort);
    pressureOk = true;
    return;
  }


  float err = setpoint - vac;

  // reached target -> motor OFF and stay off
  if (!holding && vac >= setpoint) { holding = true; integ = 0; dFilt = 0; targetReached = true; }
  // leak: vacuum dropped RESTART_BAND below target -> PID again
  if (holding && vac < setpoint - RESTART_BAND) { holding = false; integ = 0; dFilt = 0; lastMeas = vac; }

  pressureOk = holding || fabsf(err) <= GOOD_TOL;

  if (holding) { motorOff(); lastMeas = vac; return; }

  // pumping down: PID
  float dMeas = (vac - lastMeas) / dt;         // derivative on measurement
  lastMeas = vac;
  dFilt = 0.7f * dFilt + 0.3f * dMeas;

  float out = Kp * err + integ - Kd * dFilt;
  float sat = constrain(out, 0.0f, 255.0f);
  if (out == sat || (out > 255 && err < 0) || (out < 0 && err > 0)) integ += Ki * err * dt;  // anti-windup
  integ = constrain(integ, 0.0f, 255.0f);

  float target = (sat < 1) ? 0 : MIN_EFFORT + sat * (255 - MIN_EFFORT) / 255.0f;
  // 2.1 soft start: the effort rises at most 850 units/s (0 -> full in ~0.3 s).
  // Smaller motor inrush current = smaller supply dip and less conducted /
  // radiated noise at every pump start. Going down is never limited.
  effort = emc::rampUp(effort, target, PUMP_RAMP_PER_S, dt);
  setMotor(effort);
}

// Essential-performance statistics for the EMC test (only after the target was reached once)
void updateEpStats(float dt) {
  if (motorflag != 1 || !targetReached || sampleBad) return;
  float dev = fabsf(setpoint - vac);
  if (dev > diag.epMaxDevMmHg) diag.epMaxDevMmHg = dev;
  if (!pressureOk) diag.epOutOfTolMs += (uint32_t)(dt * 1000.0f);
}

// Status text (s1/t0 visible when off target) + leak/fault alarm + display values
void updateStatusAndAlarm() {
  static uint32_t lastUi = 0;
  bool bad = (motorflag == 1) && !pressureOk;

  if (!bad) badSince = millis();
  // 2.3: the buzzer sounds ONLY when the set pressure is not reached or not
  // held for 60 s. A sensor fault has no buzzer of its own any more; it stops
  // the pump, so the pressure is off target and this same alarm follows after 60 s.
  if (motorflag == 1 && bad && millis() - badSince >= LEAK_ALARM_MS) {
    if (buzzeron == 0) {
      buzzeron = 1; buzzerSilenced = false; DIAG_INC(alarmEvents);
      evAdd(emc::EV_ALARM_ON, sensorFault ? 1 : 0);
      LOGF("[ALARM] pressure off target for 60 s%s\n", sensorFault ? " (sensor fault)" : "");
    }
  } else {
    if (buzzeron == 1) evAdd(emc::EV_ALARM_OFF, 0);
    buzzeron = 0; buzzerSilenced = false;
  }

  if (millis() - lastUi < 500) return;
  lastUi = millis();
  if (therapyMode == MODE_STOPPED) return;     // nothing to refresh outside a therapy

  // 2.3: sent only when something changed, plus a repair refresh every 3 s
  // (2.2 sent all four commands every 500 ms = ~100 bytes/s of UART traffic).
  static int lastBad = -1, lastShown = -1;
  static uint32_t lastRepair = 0;
  uint32_t repairMs = testProfile ? 500u : 3000u;   // 3.0: profiles: display + UART at maximum normal activity
  bool repair = millis() - lastRepair >= repairMs;
  if (repair) lastRepair = millis();
  if (repair || (int)bad != lastBad) {
    lastBad = (int)bad;
    queueNextionCommand(bad ? "vis s1,1" : "vis s1,0");
    queueNextionCommand(bad ? "vis t0,1" : "vis t0,0");
  }
  if (motorflag == 1) {                        // setpoint when on target, real value otherwise
    int shown = pressureOk ? p : (int)max(vac, 0.0f);
    if (repair || shown != lastShown) {
      lastShown = shown;
      queueNexf("ap.val=%ld", (long)(shown));
      queueNexf("ap2.val=%ld", (long)(shown));
    }
  }
}

// Slower edges on switching outputs = less radiated / conducted noise
void applyDriveStrength() {
#if EMC_SLOW_EDGES
  gpio_set_drive_capability((gpio_num_t)MOTOR_PIN,        GPIO_DRIVE_CAP_1);   // ~10 mA
  gpio_set_drive_capability((gpio_num_t)FLUID_PIN,        GPIO_DRIVE_CAP_0);   // ~5 mA, through 1k gate R
  gpio_set_drive_capability((gpio_num_t)BUZZER_PIN,       GPIO_DRIVE_CAP_0);
  gpio_set_drive_capability((gpio_num_t)NEXTION_TX,       GPIO_DRIVE_CAP_0);
  gpio_set_drive_capability((gpio_num_t)LEVEL_SHIFTER_EN, GPIO_DRIVE_CAP_0);
#endif
}

// ESD can upset GPIO configuration registers: re-assert them every second
void refreshOutputs() {
  pumpPwmReassert();                           // 2.1: PWM routing to the pump pin
  pumpPwmCheck();                              // 2.3: PWM frequency + duty still right?
  gpio_set_direction((gpio_num_t)FLUID_PIN, GPIO_MODE_INPUT_OUTPUT);
  gpio_set_direction((gpio_num_t)MOTOR2_PIN, GPIO_MODE_INPUT_OUTPUT);
  digitalWrite(MOTOR2_PIN, LOW);
  applyDriveStrength();
}

// =====================================================================
//  12. THERAPY CONTROL  (runs in the MainControl task, or in setup()
//      before the tasks start; the UI only sends commands)
// =====================================================================
void setCountdown(uint32_t h, uint32_t m, uint32_t s) {
  portENTER_CRITICAL(&timerMux);
  hours = h; minutes = m; seconds = s;
  countdownExpired = false;
  countdown_active = true;
  portEXIT_CRITICAL(&timerMux);
}

void stopCountdown() {
  portENTER_CRITICAL(&timerMux);
  countdown_active = false;
  countdownExpired = false;
  hours = 0;
  minutes = 0;
  seconds = 0;
  portEXIT_CRITICAL(&timerMux);
}

bool takeCountdownExpired() {
  portENTER_CRITICAL(&timerMux);
  bool e = countdownExpired;
  countdownExpired = false;
  portEXIT_CRITICAL(&timerMux);
  return e;
}

bool timeValid(uint32_t h, uint32_t m) { return h <= MAX_TIMER_HOURS && m <= MAX_TIMER_MINUTES; }

void ctrlResetPhases() {
  motorflag = 0;
  testProfile = 0; loadFluid = false; loadBuzz = false;   // 3.0: a normal therapy ends a test profile
  motorOff();
  stopCountdown();
  fresPhase = FRES_IDLE;
  presvaaiCurrentState = IDLE;
  fluidPhaseOn = false;
  primeOn = false;
  fluidStage = 0;
  buzzeron = 0;
  buzzerSilenced = false;
}

void ctrlStopAll() {
  ctrlResetPhases();
  if (rtcDiag.emcMode) {                       // 3.0: a test profile ends with a stop (END hold, "load 0")
    rtcDiag.emcMode = 0; rtcDiagSeal();
    evAdd(emc::EV_TEST_PROFILE, 0);
  }
  motorRunning = false;
  therapyMode = MODE_STOPPED;
  count = 0;
  eepromLock();
  if (performEepromUpdate(EEPROM_ADDR_MASTER_MODE, MODE_STOPPED)) eepromCommit();
  eepromUnlock();
  warmClear();
  evAdd(emc::EV_THERAPY_STOP, 0);
  LOGLN("[SYSTEM] All modes stopped. State saved.");
  queueNexf("page %ld", (long)(PAGE_HOME));
}

// ---- PRESVAA ----
void ctrlStartPresvaa(int sp) {
  if (rtcDiag.emcMode) { rtcDiag.emcMode = 0; rtcDiagSeal(); }   // 3.0 (re-set by CMD_TEST_PROFILE)
  LOGLN("[PRESVAA] start");
  ctrlResetPhases();
  evAdd(emc::EV_THERAPY_START, MODE_PRESVAA);
  p = constrain(sp, PRESSURE_SETPOINT_MIN, PRESSURE_SETPOINT_MAX);
  therapyMode = MODE_PRESVAA;
  setTargetMmHg(p);
  motorflag = 1;
  motorRunning = true;
  badSince = millis();
  queueNexf("page %ld", (long)(PAGE_PRESVAA_RUN));
  queueNextionDelay(100);
  queueNexf("ppres.val=%ld", (long)(p));
}

// ---- PRESVAAi ----
void ctrlStartPresvaai() {
  LOGLN("[PRESVAAi] start");
  ctrlResetPhases();
  evAdd(emc::EV_THERAPY_START, MODE_PRESVAAI);
  p = constrain((int)presvaai_set_pressure, PRESSURE_SETPOINT_MIN, PRESSURE_SETPOINT_MAX);
  therapyMode = MODE_PRESVAAI;
  piEnterRun(presvaai_run_hours, presvaai_run_minutes, 0);
}

void piEnterRun(uint32_t h, uint32_t m, uint32_t s) {
  presvaaiCurrentState = PRESVAAI_RUNNING;
  setTargetMmHg(p);
  motorflag = 1;
  motorRunning = true;
  badSince = millis();
  buzzeron = 0;
  setCountdown(h, m, s);
  queueNexf("page %ld", (long)(PAGE_PRESVAAI_RUN));
  queueNextionDelay(50);
  queueNexf("n16.val=%ld", (long)(p));
  queueNexf("runh.val=%ld", (long)(h));
  queueNexf("runm.val=%ld", (long)(m));
}

void piEnterRest(uint32_t h, uint32_t m, uint32_t s) {
  presvaaiCurrentState = PRESVAAI_RESTING;
  motorflag = 0;
  motorOff();
  buzzeron = 0;
  setCountdown(h, m, s);
  queueNexf("page %ld", (long)(PAGE_PRESVAAI_REST));
  queueNextionDelay(50);
  queueNexf("resth.val=%ld", (long)(h));
  queueNexf("restm.val=%ld", (long)(m));
}

// ---- FRESVAA ----
void ctrlStartFresvaa() {
  LOGLN("[FRESVAA] start");
  ctrlResetPhases();
  evAdd(emc::EV_THERAPY_START, MODE_FRESVAA);
  therapyMode = MODE_FRESVAA;
  count = 0;
  queueNexf("page9.fh.val=%ld", (long)(ho));
  queueNexf("page9.fm.val=%ld", (long)(mi));
  fresEnterRun(ho, mi, 0);
}

void fresEnterRun(uint32_t h, uint32_t m, uint32_t s) {    // was fresvaa_task()
  fluidPhaseOn = false;
  fluidStage = 0;
  p = constrain((int)presvaa_val, PRESSURE_SETPOINT_MIN, PRESSURE_SETPOINT_MAX);
  setTargetMmHg(p);
  setCountdown(h, m, s);
  fresPhase = FRES_RUN;
  queueNexf("page10.f0.val=%ld", (long)(fv));
  queueNextionCommand("page page9");
  queueNextionDelay(150);
  queueNexf("n18.val=%ld", (long)(p));
  queueNexf("n0.val=%ld", (long)(count));
  motorflag = 1;
  motorRunning = true;
  badSince = millis();
  buzzeron = 0;
}

// The old fluid() blocked the control task for fv x 540 ms. Now it is a
// small state machine served every 10 ms; timing and screen updates are the same.
void fresEnterFluid(uint32_t alreadyDeliveredMs) {
  LOGLN("[FRESVAA] Run done -> Fluid");
  motorflag = 0;
  motorOff();
  stopCountdown();
  fresPhase = FRES_FLUID;
  fluidStage = 0;
  fluidPhaseStartMs = millis();
  fluidDeliveredMs = alreadyDeliveredMs;
  fluidUnitShown = 0;
  buzzeron = 0;
  queueNexf("page %ld", (long)(PAGE_FRESVAA_FLUID));
  queueNextionDelay(20);
  queueNexf("page10.f0.val=%ld", (long)(fv));
}

void fresFluidService(uint32_t now) {
  const uint32_t total = fv * FLUID_MS_PER_UNIT;
  switch (fluidStage) {
    case 0:                                              // short pause before pumping
      if (now - fluidPhaseStartMs >= FLUID_PRE_DELAY_MS) {
        fluidStage = 1;
        fluidPumpStartMs = now - fluidDeliveredMs;       // continue where it stopped (warm restart)
      }
      break;
    case 1: {                                            // pumping
      static uint32_t lastSvc = 0;
      if (sensorFault && lastSvc != 0 && now - lastSvc < 1000) fluidPumpStartMs += now - lastSvc;   // 2.4: paused, time frozen
      lastSvc = now;
      uint32_t done = now - fluidPumpStartMs;
      if (done >= total) {
        fluidPhaseOn = false;
        fluidDeliveredMs = total;
        fluidStage = 2;
        fluidDoneMs = now;
        break;
      }
      fluidPhaseOn = true;
      fluidDeliveredMs = done;
      uint32_t unit = done / FLUID_MS_PER_UNIT + 1;
      if (unit != fluidUnitShown) {                      // same anti-flicker sequence as before
        fluidUnitShown = unit;
        queueNextionCommand("vis page10.n0,0");
        queueNextionDelay(30);
        queueNexf("page10.n0.val=%ld", (long)(unit));
        queueNextionDelay(30);
        queueNextionCommand("vis page10.n0,1");
      }
      break;
    }
    default:                                             // pause, then dwell
      fluidPhaseOn = false;
      if (now - fluidDoneMs >= FLUID_POST_DELAY_MS) fresEnterDwell(h1, m1, 0, true);
      break;
  }
}

void fresEnterDwell(uint32_t h, uint32_t m, uint32_t s, bool countCycle) {
  LOGLN("[FRESVAA] Fluid done -> Dwell");
  fluidPhaseOn = false;
  fluidStage = 0;
  motorflag = 0;
  motorOff();
  buzzeron = 0;
  setCountdown(h, m, s);
  fresPhase = FRES_DWELL;
  queueNexf("page %ld", (long)(PAGE_FRESVAA_DWELL));
  if (countCycle) {
    count++;
    eepromLock();
    if (performEepromPut(EEPROM_ADDR_FRESVAA_COUNT, count)) eepromCommit();
    eepromUnlock();
  }
}

void onCountdownExpired() {
  if (therapyMode == MODE_PRESVAAI) {
    if (presvaaiCurrentState == PRESVAAI_RUNNING) {
      LOGLN("[PRESVAAi] Run done -> REST");
      piEnterRest(presvaai_rest_hours, presvaai_rest_minutes, 0);
    } else if (presvaaiCurrentState == PRESVAAI_RESTING) {
      LOGLN("[PRESVAAi] Rest done -> RUN");
      piEnterRun(presvaai_run_hours, presvaai_run_minutes, 0);
    }
  } else if (therapyMode == MODE_FRESVAA) {
    if (fresPhase == FRES_RUN) {
      fresEnterFluid(0);
    } else if (fresPhase == FRES_DWELL) {
      LOGLN("[FRESVAA] Dwell done -> Run");
      fresEnterRun(ho, mi, 0);
    }
  }
}

// 3.1: the SET handlers save the mode to EEPROM BEFORE the start command gets
// here. If the start is refused, that saved mode must go back to "stopped";
// otherwise the next restart would resume a therapy that never ran.
static void refuseStartBattLow() {
  LOGLN("[BATT] start refused: battery low");
  if (therapyMode != MODE_STOPPED) return;       // a running therapy keeps its saved mode
  eepromLock();
  if (performEepromUpdate(EEPROM_ADDR_MASTER_MODE, MODE_STOPPED)) eepromCommit();
  eepromUnlock();
}

void handleCtrlCmd(const CtrlCmd& c) {
  switch (c.type) {
    case CMD_STOP:
      // 2.3: a stop from the END hold (a[0] = 1) when nothing runs any more is
      // ignored: the safe stop sequence never runs twice for one END hold.
      if (c.a[0] == 1 && therapyMode == MODE_STOPPED) break;
      ctrlStopAll();
      break;
    case CMD_START_PRESVAA:
      if (battLowWarn) { refuseStartBattLow(); break; }   // 3.1
      ctrlStartPresvaa((int)c.a[0]);
      break;
    case CMD_START_PRESVAAI:
      if (battLowWarn) { refuseStartBattLow(); break; }   // 3.1
      presvaai_set_pressure = c.a[0];
      presvaai_run_hours = c.a[1];  presvaai_run_minutes = c.a[2];
      presvaai_rest_hours = c.a[3]; presvaai_rest_minutes = c.a[4];
      ctrlStartPresvaai();
      break;
    case CMD_START_FRESVAA:
      if (battLowWarn) { refuseStartBattLow(); break; }   // 3.1
      presvaa_val = c.a[0]; ho = c.a[1]; mi = c.a[2]; h1 = c.a[3]; m1 = c.a[4]; fv = c.a[5];
      ctrlStartFresvaa();
      break;
    case CMD_PRIME_TOGGLE:
      if (therapyMode != MODE_STOPPED) { LOGLN("[PRIME] ignored: therapy running"); break; }
      if (battLowWarn && !primeOn) { LOGLN("[BATT] PRIME refused: battery low"); break; }   // 3.0
      primeOn = !primeOn;
      primeStartMs = millis();
      LOGF("[PRIME] fluid pump %s\n", primeOn ? "ON" : "OFF");
      break;
    case CMD_TEST_PROFILE:                       // 3.0: test load profiles
      if (c.a[0] == 0 || c.a[0] > 2) { if (testProfile || rtcDiag.emcMode) ctrlStopAll(); break; }
      if (battLowWarn) break;
      ctrlStartPresvaa(PRESSURE_SETPOINT_MAX);
      testProfile = (uint8_t)c.a[0];
      testStartMs = millis(); testPause = false;
      rtcDiag.emcMode = testProfile; rtcDiagSeal(); // survives an ESD / watchdog reset
      evAdd(emc::EV_TEST_PROFILE, testProfile);
      queueNextionCommand("dim=100");            // full backlight = worst case for the display
      break;
    case CMD_BATT_LOW:                           // 3.0: battery low (as the ST7789 device)
      primeOn = false;
      if (therapyMode != MODE_STOPPED) {
        DIAG_INC(battLowStops);
        evAdd(emc::EV_BATT_LOW_STOP, (uint8_t)(battLevel < 0 ? 0 : battLevel));
        ctrlStopAll();                           // pumps off + MODE_STOPPED saved = run state cleared
      }
      break;
    case CMD_FLUID_OFF:
      primeOn = false;
      if (fresPhase != FRES_FLUID) fluidPhaseOn = false;
      break;
    case CMD_FLUID_OFF_HOME:
      primeOn = false;
      if (fresPhase != FRES_FLUID) fluidPhaseOn = false;
      queueNexf("page %ld", (long)(PAGE_HOME));
      break;
    default:
      break;
  }
}


void sendCtrl(const CtrlCmd& c) {
  if (xQueueSend(ctrlQueue, &c, pdMS_TO_TICKS(100)) != pdPASS) LOGLN("[UI] control queue full: command lost");
}

// ---- restore after a reset ----
void paramInvalidAtBoot(const char* what) {
  LOGF("[BOOT] saved %s settings are not plausible: therapy NOT resumed\n", what);
  ctrlResetPhases();
  therapyMode = MODE_STOPPED;
  if (performEepromUpdate(EEPROM_ADDR_MASTER_MODE, MODE_STOPPED)) eepromCommit();
  paramFault = true;                           // technical alarm until MUTE is pressed
  queueNexf("page %ld", (long)(PAGE_HOME));
}

void resumePresvaai(bool warm) {
  presvaai_set_pressure = EEPROM.read(EEPROM_ADDR_PRESVAAI_PRESSURE);
  presvaai_run_hours    = EEPROM.read(EEPROM_ADDR_PRESVAAI_RUN_H);
  presvaai_run_minutes  = EEPROM.read(EEPROM_ADDR_PRESVAAI_RUN_M);
  presvaai_rest_hours   = EEPROM.read(EEPROM_ADDR_PRESVAAI_REST_H);
  presvaai_rest_minutes = EEPROM.read(EEPROM_ADDR_PRESVAAI_REST_M);
  if (!timeValid(presvaai_run_hours, presvaai_run_minutes) ||
      !timeValid(presvaai_rest_hours, presvaai_rest_minutes)) { paramInvalidAtBoot("PRESVAAi"); return; }

  ctrlResetPhases();
  p = constrain((int)presvaai_set_pressure, PRESSURE_SETPOINT_MIN, PRESSURE_SETPOINT_MAX);
  therapyMode = MODE_PRESVAAI;
  if (warm && rtcWarm.piState == PRESVAAI_RESTING) {
    LOGLN("Resuming PRESVAAi (warm): REST phase, remaining time kept");
    piEnterRest(rtcWarm.h, rtcWarm.m, rtcWarm.s);
  } else if (warm && rtcWarm.piState == PRESVAAI_RUNNING) {
    LOGLN("Resuming PRESVAAi (warm): RUN phase, remaining time kept");
    piEnterRun(rtcWarm.h, rtcWarm.m, rtcWarm.s);
  } else {
    LOGLN("Resuming PRESVAAi mode...");
    piEnterRun(presvaai_run_hours, presvaai_run_minutes, 0);
  }
}

void resumeFresvaa(bool warm) {
  EEPROM.get(EEPROM_ADDR_FRESVAA_PRESSURE, presvaa_val);
  EEPROM.get(EEPROM_ADDR_FRESVAA_RUN_H, ho);
  EEPROM.get(EEPROM_ADDR_FRESVAA_RUN_M, mi);
  EEPROM.get(EEPROM_ADDR_FRESVAA_DWELL_H, h1);
  EEPROM.get(EEPROM_ADDR_FRESVAA_DWELL_M, m1);
  EEPROM.get(EEPROM_ADDR_FRESVAA_FLUID_VOL, fv);
  EEPROM.get(EEPROM_ADDR_FRESVAA_COUNT, count);
  if (presvaa_val > 1000 || !timeValid(ho, mi) || !timeValid(h1, m1) ||
      fv > MAX_FLUID_UNITS || count < 0) { paramInvalidAtBoot("FRESVAA"); return; }

  ctrlResetPhases();
  therapyMode = MODE_FRESVAA;
  if (warm && rtcWarm.count >= 0) {
    count = rtcWarm.count;
    switch (rtcWarm.fresPhase) {
      case FRES_FLUID:
        LOGF("Resuming FRESVAA (warm): FLUID phase, %lu ms already delivered\n",
                      (unsigned long)rtcWarm.fluidDeliveredMs);
        p = constrain((int)presvaa_val, PRESSURE_SETPOINT_MIN, PRESSURE_SETPOINT_MAX);
        fresEnterFluid(min(rtcWarm.fluidDeliveredMs, fv * FLUID_MS_PER_UNIT));
        return;
      case FRES_DWELL:
        LOGLN("Resuming FRESVAA (warm): DWELL phase, remaining time kept");
        p = constrain((int)presvaa_val, PRESSURE_SETPOINT_MIN, PRESSURE_SETPOINT_MAX);
        fresEnterDwell(rtcWarm.h, rtcWarm.m, rtcWarm.s, false);
        return;
      case FRES_RUN:
        LOGLN("Resuming FRESVAA (warm): RUN phase, remaining time kept");
        fresEnterRun(rtcWarm.h, rtcWarm.m, rtcWarm.s);
        return;
      default:
        break;
    }
  }
  LOGLN("Resuming FRESVAA mode (RUN phase).");
  fresEnterRun(ho, mi, 0);
}

// 2.5 NOTE (risk file): a saved therapy mode restarts the pump after ANY
// reset, also after a power cycle (after the resume safety check). This is the
// existing behaviour since 2.0; confirm it is intended in the risk analysis.
// 2.5 NOTE: a sensor fault while no vacuum is regulated (FRESVAA fluid / dwell,
// PRESVAAi rest) is logged (event "sensor-fault") and stops the fluid pump,
// but has no buzzer and nothing on the display (by decision: only the 60 s
// pressure alarm sounds, nothing extra is drawn). Review in the risk file.
void restoreTherapyAtBoot(uint8_t savedMode, bool warm) {
  switch (savedMode) {
    case MODE_STOPPED:
      break;
    case MODE_PRESVAA:
      LOGLN("Resuming Presvaa state...");
      ctrlStartPresvaa(EEPROM.read(EEPROM_ADDR_PRESVAA_PRESSURE));
      break;
    case MODE_PRESVAAI:
      resumePresvaai(warm);
      break;
    case MODE_FRESVAA:
      resumeFresvaa(warm);
      break;
    default:
      if (performEepromUpdate(EEPROM_ADDR_MASTER_MODE, MODE_STOPPED)) eepromCommit();
      break;
  }
}

// 2.3: safety check before a therapy is resumed after a reset (ESD, brown-out,
// watchdog, power-on with a saved therapy). Never resumed blindly:
//   1. saved settings checksum must be right
//   2. outputs must be in their safe state (read back; forced safe if not)
//   3. a VALID pressure reading within 1 s (sampler running, sensor in range)
//   4. no over-vacuum on that reading
#define RESUME_OK        0
#define RESUME_SETTINGS  1
#define RESUME_OUTPUTS   2
#define RESUME_SENSOR    3
#define RESUME_OVERVAC   4
const char* resumeReasonName(uint8_t r) {
  switch (r) {
    case RESUME_SETTINGS: return "saved settings checksum wrong";
    case RESUME_OUTPUTS:  return "outputs not in the safe state";
    case RESUME_SENSOR:   return "no valid pressure reading";
    case RESUME_OVERVAC:  return "over-vacuum on the pressure reading";
    default:              return "ok";
  }
}

uint8_t resumeSafetyCheck() {
  if (settingsBad) return RESUME_SETTINGS;
  if (!verifySafeOutputs("before resume") && !verifySafeOutputs("before resume, 2nd check")) return RESUME_OUTPUTS;
  float mv = 0;
  bool ok = false;
  uint32_t t0 = millis();
  while (millis() - t0 < RESUME_SENSOR_WAIT_MS) {
    if (samplerReading(&mv) && mv >= SENSOR_MV_MIN && mv <= SENSOR_MV_MAX) { ok = true; break; }
    delay(50);
  }
  if (!ok) return RESUME_SENSOR;
  if ((vAtmMv - mv) / MV_PER_MMHG > OVER_VAC) return RESUME_OVERVAC;
  return RESUME_OK;
}

// =====================================================================
//  13. NEXTION LINK LAYER  (replaces the ITEAD library)
// =====================================================================
// Queue holds fixed char buffers (copying String objects through a queue is unsafe).
void queueNextionCommand(const char* cmd) {
  NexCmd c;
  strlcpy(c.s, cmd, sizeof(c.s));
  if (xQueueSend(nextionCommandQueue, &c, 0) != pdPASS) DIAG_INC(nexQueueDrops);
}

// 2.5: printf-style, written straight into the fixed queue buffer. Replaces
// "text" + String(x), which allocated heap several times a second (heap
// fragmentation over days of running).
void queueNexf(const char* fmt, ...) {
  NexCmd c;
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(c.s, sizeof(c.s), fmt, ap);
  va_end(ap);
  if (xQueueSend(nextionCommandQueue, &c, 0) != pdPASS) DIAG_INC(nexQueueDrops);
}

// Pause the sender (keeps the old vTaskDelay() spacing without blocking the caller)
void queueNextionDelay(uint16_t ms) {
  NexCmd c;
  memset(&c, 0, sizeof(c));
  c.s[0] = NEX_DELAY_MARK;
  c.s[1] = (char)(ms & 0xFF);
  c.s[2] = (char)(ms >> 8);
  if (xQueueSend(nextionCommandQueue, &c, 0) != pdPASS) DIAG_INC(nexQueueDrops);
}

// Command + FF FF FF in ONE write, under the mutex: bytes of two tasks never mix
bool sendNextionCommand(const char* cmd) {
  uint8_t buf[NEX_CMD_MAX + 3];
  size_t n = strnlen(cmd, sizeof(buf) - 3);
  memcpy(buf, cmd, n);
  buf[n] = 0xFF; buf[n + 1] = 0xFF; buf[n + 2] = 0xFF;
  if (xSemaphoreTake(nextionMutex, pdMS_TO_TICKS(200)) != pdTRUE) { DIAG_INC(nexTxDrops); return false; }
  size_t w = nexSerial.write(buf, n + 3);
  xSemaphoreGive(nextionMutex);
  if (w != n + 3) DIAG_INC(nexTxShort);            // 2.3: UART TX error counter
  return true;
}

#if NEX_COUNT_UART_ERRORS
void onNexUartError(hardwareSerial_error_t err) {
  DIAG_INC(nexUartErrors);
  diag.nexLastUartErr = (uint8_t)err;
}
#endif

void nexUartBegin() {
  nexSerial.begin(NEX_BAUD, SERIAL_8N1, NEXTION_RX, NEXTION_TX);
#if NEX_COUNT_UART_ERRORS
  nexSerial.onReceiveError(onNexUartError);
#endif
}

// ---- frame parser ----
// 2.1: emc::NexParser (emc_core.h). 2.0 threw away everything up to the next
// FF FF FF after a bad frame ("hunting"), so a stray byte from the HMI (old
// printh lines without FF FF FF) or ESD noise could swallow the NEXT touch
// event. The new parser drops one byte and re-reads the rest, so the touch
// event is still found. Only frame types this firmware uses are accepted.
void nexOnFrame(const uint8_t* f, uint8_t len, void* ctx) { (void)ctx; nexHandleFrame(f, len); }

void nexParserReset() { nexParser.reset(); }

void nexParseByte(uint8_t b) { nexParser.feedAt(b, millis()); }   // 2.4: with arrival time

void nexHandleFrame(const uint8_t* f, uint8_t len) {
  if (len == 0) { diag.nexBadBytes += 3; return; }
  switch (f[0]) {
    case 0x65:                                              // touch event
      if (len != 4) break;
      nexMarkAlive();
      {
        // 2.3: touch guard. Duplicated frames are dropped; a press that could
        // start a motor (SET, PRIME) is refused inside a noise burst.
        uint32_t now = millis();
        uint32_t bb = nexParser.badBytes;
        touchGuard.noise(now, bb - touchBadSeen, TOUCH_NOISE_MIN_BYTES);
        touchBadSeen = bb;
        bool critical = false;
        for (size_t i = 0; i < sizeof(TOUCH_MAP) / sizeof(TOUCH_MAP[0]); i++)
          if (TOUCH_MAP[i].page == f[1] && TOUCH_MAP[i].comp == f[2] && TOUCH_MAP[i].event == f[3]) critical = TOUCH_MAP[i].critical;
        emc::TouchGuard::Verdict v = touchGuard.check(now, f[1], f[2], f[3], critical, TOUCH_DUP_MS, TOUCH_QUIET_MS);
        if (v != emc::TouchGuard::ACCEPT) {
          if (v == emc::TouchGuard::DUPLICATE) DIAG_INC(touchDuplicates); else DIAG_INC(touchNoisy);
          evAdd(emc::EV_TOUCH_REJECTED, (uint8_t)v);
          LOGF("[UI] touch page %u comp %u %s: %s\n", (unsigned)f[1], (unsigned)f[2], f[3] ? "press" : "release",
               v == emc::TouchGuard::DUPLICATE ? "duplicate frame dropped" : "refused (noise on the display cable), press again");
          return;
        }
        TouchEvt e = { f[1], f[2], f[3] };
        if (xQueueSend(touchQueue, &e, 0) != pdPASS) DIAG_INC(nexQueueDrops);
      }
      return;
    case 0x66:                                              // answer to "sendme"
      if (len != 2) break;
      nexMarkAlive();
      nexOnPage(f[1]);
      return;
    case 0x71:                                              // answer to "get"
      if (len != 5) break;
      nexMarkAlive();
      {
        int32_t v = (int32_t)((uint32_t)f[1] | ((uint32_t)f[2] << 8) | ((uint32_t)f[3] << 16) | ((uint32_t)f[4] << 24));
        xQueueOverwrite(nexNumQueue, &v);
      }
      return;
    case NEX_HB_HEAD1:                                      // heartbeat from the HMI -> answer it
      if (len != 4 || f[1] != NEX_HB_HEAD2 || f[3] > 99) break;
      nexMarkAlive();
      DIAG_INC(nexHb);
      hbSeen = true;
      {
        int r = hbSeq.check(f[3]);                          // 2.1: lost / repeated heartbeats
        if (r == 1) DIAG_INC(hbGaps);
        else if (r == 2) DIAG_INC(hbRepeats);
      }
      if (!testWindow(testNoAckUntil)) sendNextionCommand(NEX_ACK_CMD);
      nexOnPage(f[2]);
      return;
    case 0x88:                                              // "ready" after power-on / rest
      nexMarkAlive();
      nexOnDisplayBoot();
      return;
    case 0x00:                                              // 00 00 00 = start-up, 00 = invalid instruction
      if (len == 3 && f[1] == 0 && f[2] == 0) { nexMarkAlive(); nexOnDisplayBoot(); return; }
      break;
    case 0x86:                                              // display went to sleep
      nexMarkAlive();
      displaySleeping = true;
      return;
    case 0x01: case 0x87: case 0x89: case 0xFD: case 0xFE:
      nexMarkAlive();
      return;
    default:
      break;
  }
  if (len == 1 && f[0] <= 0x24) {                           // error code from the display (bkcmd=2)
    nexMarkAlive();
    DIAG_INC(nexErrFrames);
    diag.nexLastErr = f[0];
    return;
  }
  DIAG_INC(nexErrFrames);                                      // well-formed but not expected here
}

void nexMarkAlive() {
  DIAG_INC(nexFrames);
  nexLastRxMs = millis();
  displaySleeping = false;
  if (!nexLinkUp) {
    nexLinkUp = true;
    displayLostAlarm = false;
    nexRecoveryStep = 0;
    LOGF("[NEX] link restored after %lu ms\n", (unsigned long)(millis() - nexLostSinceMs));
    evAdd(emc::EV_LINK_UP, 0);
    requestResync("link restored", NEX_RESYNC_DELAY_MS);
  }
}

// 2.4: therapy RUN pages are never remembered / restored. They are only
// shown by a running therapy (nexResync puts them back itself). Before this
// fix a reset with a therapy that was NOT resumed brought the display back
// on a run page with all values 0, and END there just went to the home page.
static bool isRunPage(uint8_t pg) {
  return pg == PAGE_PRESVAA_RUN || pg == PAGE_PRESVAAI_RUN || pg == PAGE_PRESVAAI_REST ||
         pg == 9 || pg == PAGE_FRESVAA_FLUID || pg == PAGE_FRESVAA_DWELL;
}

void nexOnPage(uint8_t pg) {
  nexPage = pg;
  // 2.2: remember the page the user is on (not the splash or keyboard page),
  // also in RTC memory so it survives an ESP32 restart
  if (!isRunPage(pg) && pageMem.seen(pg, PAGE_BOOT, PAGE_KEYBOARD, PAGE_MAX)) {
    portENTER_CRITICAL(&evMux);
    rtcDiag.uiPage = pg;
    rtcDiagSeal();
    portEXIT_CRITICAL(&evMux);
  }
  // The splash page is only reached by a display restart. Its start-up frames
  // can be lost (ESD), so the page id alone is enough to put the screen back.
  if (systemReady && therapyMode == MODE_STOPPED && isRunPage(pg)) {   // 2.4
    static uint32_t lastHome = 0;
    if (lastHome == 0 || millis() - lastHome > 3000) { lastHome = millis() | 1; queueNexf("page %ld", (long)(PAGE_HOME)); }
  }
  if (pg == PAGE_BOOT && systemReady) {
    if (!pageMem.frozen) pageMem.displayRestarted();
    requestResync("HMI on its boot page", 0, true);
  }
}


// The display sends its start-up frames (00 00 00 FF FF FF, 88 FF FF FF)
// after power-on and after every restart.
// 2.2: the event log says WHO restarted it: arg 1 = we sent "rest" in the
// last 5 s, arg 0 = it restarted by itself (ESD, power dip on its 5 V, its
// own heartbeat watchdog). The page the user was on is put back BEFORE the
// splash page's 2 s timer can open the main menu (urgent resync).
void nexOnDisplayBoot() {
  static uint32_t lastBootMs = 0;
  uint32_t now = millis();
  bool dup = lastBootMs != 0 && now - lastBootMs < 1000;   // 00 00 00 and 88 of the same start-up
  lastBootMs = now;
  if (dup) return;
  DIAG_INC(nexDisplayBoots);
  bool ours = lastRestCmdMs != 0 && now - lastRestCmdMs < 5000;
  if (!ours && systemReady) DIAG_INC(displaySelfRestarts);
  hbSeq.restart();
  if (systemReady) pageMem.displayRestarted();   // power-on: keep the normal splash -> menu
  evAdd(emc::EV_DISPLAY_BOOT, ours ? 1 : 0);
  LOGF("[NEX] display (re)started %s\n", ours ? "(by our rest command)" : "BY ITSELF");
  if (systemReady) requestResync("display restarted", NEX_RESYNC_DELAY_MS, true);
}

// urgent = after a display restart: may not wait for the 2 s minimum gap,
// otherwise the splash page's own timer opens the menu first.
void requestResync(const char* why, uint32_t delayMs, bool urgent) {
  uint32_t now = millis();
  if (resyncPending) {
    if (urgent && (int32_t)(resyncAtMs - (now + delayMs)) > 0) resyncAtMs = now + delayMs;
    return;                                    // one is already scheduled
  }
  if (!urgent && lastResyncMs != 0 && now - lastResyncMs < NEX_RESYNC_MIN_GAP_MS) {
    uint32_t wait = NEX_RESYNC_MIN_GAP_MS - (now - lastResyncMs);
    if (wait > delayMs) delayMs = wait;
  }
  resyncWhy = why;
  resyncAtMs = now + delayMs;
  resyncPending = true;
}

// Put the screen back to what the controller is doing (after a display
// restart or a lost link).
void nexResync(const char* why) {
  lastResyncMs = millis();
  DIAG_INC(nexResyncs);
  LOGF("[NEX] resync: %s (HMI page %u)\n", why, (unsigned)nexPage);
  uint8_t backTo = pageMem.restoreTarget(PAGE_MAIN_MENU);   // 2.2: page to show when stopped
  if (isRunPage(backTo)) backTo = PAGE_HOME;                // 2.4: no run page without a therapy

  queueNextionCommand("bkcmd=2");
  if (testProfile) queueNextionCommand("dim=100");   // 3.0: keep full backlight during a test profile
  else queueNexf("dim=%ld", (long)(savedBrightness));

  uint32_t h, m;
  portENTER_CRITICAL(&timerMux);
  h = hours; m = minutes;
  portEXIT_CRITICAL(&timerMux);

  switch (therapyMode) {
    case MODE_PRESVAA:
      queueNexf("page %ld", (long)(PAGE_PRESVAA_RUN));
      queueNextionDelay(100);
      queueNexf("ppres.val=%ld", (long)(p));
      break;
    case MODE_PRESVAAI:
      if (presvaaiCurrentState == PRESVAAI_RESTING) {
        queueNexf("page %ld", (long)(PAGE_PRESVAAI_REST));
        queueNextionDelay(50);
        queueNexf("resth.val=%ld", (long)(h));
        queueNexf("restm.val=%ld", (long)(m));
      } else {
        queueNexf("page %ld", (long)(PAGE_PRESVAAI_RUN));
        queueNextionDelay(50);
        queueNexf("n16.val=%ld", (long)(p));
        queueNexf("runh.val=%ld", (long)(h));
        queueNexf("runm.val=%ld", (long)(m));
      }
      break;
    case MODE_FRESVAA:
      if (fresPhase == FRES_FLUID) {
        queueNexf("page %ld", (long)(PAGE_FRESVAA_FLUID));
        queueNextionDelay(20);
        queueNexf("page10.f0.val=%ld", (long)(fv));
        queueNexf("page10.n0.val=%ld", (long)(fluidUnitShown));
      } else if (fresPhase == FRES_DWELL) {
        queueNexf("page %ld", (long)(PAGE_FRESVAA_DWELL));
        queueNextionDelay(50);
        queueNexf("page11.f0.val=%ld", (long)(h));
        queueNexf("page11.n0.val=%ld", (long)(m));
      } else {
        queueNexf("page10.f0.val=%ld", (long)(fv));
        queueNextionCommand("page page9");
        queueNextionDelay(150);
        queueNexf("n18.val=%ld", (long)(p));
        queueNexf("n0.val=%ld", (long)(count));
        queueNexf("page9.fh.val=%ld", (long)(h));
        queueNexf("page9.fm.val=%ld", (long)(m));
      }
      break;
    default:                                   // stopped: the page the user was on (clears any xstr text)
      queueNexf("page %ld", (long)(backTo));
      if (backTo != nexPage) {                 // it really had to be put back
        DIAG_INC(pageRestores);
        evAdd(emc::EV_PAGE_RESTORED, backTo);
        LOGF("[NEX] page %u shown again\n", (unsigned)backTo);
      }
      break;
  }
  battForceSend = true;
}

// Runs every 5 ms in the NexRx task
void nexLinkSupervise() {
  uint32_t now = millis();

  if (resyncPending && (int32_t)(now - resyncAtMs) >= 0) {
    resyncPending = false;
    nexResync(resyncWhy);
  }
  if (uiResyncRequest) {                       // requested by the NexUi task (END hint / hold cancelled)
    uiResyncRequest = false;
    requestResync("repaint after a message", 0);
  }
  if (now - nexLastLenRefreshMs >= 1000) {    // keep the level shifter enabled (re-asserted)
    nexLastLenRefreshMs = now;
    digitalWrite(LEVEL_SHIFTER_EN, HIGH);
  }
  if (displaySleeping) { nexLastRxMs = now; return; }

  uint32_t silent = now - nexLastRxMs;
  if (silent >= NEX_PROBE_AFTER_MS && now - nexLastProbeMs >= NEX_PROBE_PERIOD_MS) {
    nexLastProbeMs = now;                      // works even with an HMI that has no heartbeat yet
    DIAG_INC(nexProbes);
    sendNextionCommand("sendme");
  }

  if (nexLinkUp) {
    if (silent >= NEX_LINK_TIMEOUT_MS) {
      nexLinkUp = false;
      nexLostSinceMs = nexLastRxMs;
      nexRecoveryStep = 0;
      nexNextRecoveryMs = now;
      DIAG_INC(nexLinkLosses);
      LOGF("[NEX] link LOST (nothing received for %lu ms)\n", (unsigned long)silent);
      evAdd(emc::EV_LINK_LOST, 0);
      // 2.4: defined state on communication loss. The therapy keeps running
      // under closed-loop control; PRIME (switched by hand on the screen, so
      // it could no longer be switched off) is turned OFF.
      if (primeOn) { CtrlCmd c; memset(&c, 0, sizeof(c)); c.type = CMD_FLUID_OFF; sendCtrl(c); }
    }
    return;
  }

  if ((int32_t)(now - nexNextRecoveryMs) >= 0) {
    nexRecover(nexRecoveryStep);
    nexRecoveryStep = emc::LinkRecoveryPlan::next(nexRecoveryStep);          // 2.4: plan tested on the PC
    nexNextRecoveryMs = now + emc::LinkRecoveryPlan::gapAfter(nexRecoveryStep, NEX_RECOVERY_GAP_MS,
                                                              NEX_RECOVERY_FAST_STEPS, NEX_RECOVERY_SLOW_MS);
  }

  bool alarm = (therapyMode != MODE_STOPPED) && (now - nexLostSinceMs >= NEX_LOST_ALARM_MS);
  if (alarm && !displayLostAlarm) {
    LOGLN("[NEX] display lost during therapy -> technical alarm");
    evAdd(emc::EV_TECH_ALARM, 1);
  }
  displayLostAlarm = alarm;
}

// Even steps: reset the level shifter and the UART. Odd steps: restart the display.
void nexRecover(uint8_t step) {
  DIAG_INC(nexRecoveries);
  if ((step & 1) == 0) {
    LOGLN("[NEX] recovery: level shifter OE pulse + UART re-init");
    if (xSemaphoreTake(nextionMutex, pdMS_TO_TICKS(500)) == pdTRUE) {
      digitalWrite(LEVEL_SHIFTER_EN, LOW);
      vTaskDelay(pdMS_TO_TICKS(5));
      digitalWrite(LEVEL_SHIFTER_EN, HIGH);
      vTaskDelay(pdMS_TO_TICKS(5));
      nexUartBegin();
      applyDriveStrength();
      while (nexSerial.available() > 0) nexSerial.read();
      xSemaphoreGive(nextionMutex);
    }
    nexParserReset();
    sendNextionCommand("");                    // FF FF FF ends any half-received command
    sendNextionCommand("sendme");
  } else {
    LOGLN("[NEX] recovery: restart display (rest)");
    DIAG_INC(nexDisplayRestarts);
    lastRestCmdMs = millis();
    sendNextionCommand("");
    sendNextionCommand("rest");
  }
}

// ---- reading values from the display ----
// 2.2: "get <expr>" for a system variable, e.g. tch0 (finger x, 0 = no touch)
bool nexGetExpr(const char* expr, int32_t* out) {
  char cmd[24];
  snprintf(cmd, sizeof(cmd), "get %s", expr);
  xQueueReset(nexNumQueue);
  if (!sendNextionCommand(cmd)) return false;
  return xQueueReceive(nexNumQueue, out, pdMS_TO_TICKS(NEX_GET_TIMEOUT_MS)) == pdPASS;
}

bool nexGetOnce(const char* obj, int32_t* out) {
  char cmd[40];
  snprintf(cmd, sizeof(cmd), "get %s.val", obj);
  xQueueReset(nexNumQueue);
  if (!sendNextionCommand(cmd)) return false;
  return xQueueReceive(nexNumQueue, out, pdMS_TO_TICKS(NEX_GET_TIMEOUT_MS)) == pdPASS;
}

// A value is accepted only if two reads in a row agree (a corrupted byte on
// the cable cannot silently change a therapy setting). Bounded: never loops forever.
bool nexGetNumber(const char* obj, uint32_t* out) {
  for (int attempt = 0; attempt < NEX_GET_ATTEMPTS; attempt++) {
    wdCheckIn(WD_NEX_UI);
    int32_t a = 0, b = 0;
    if (nexGetOnce(obj, &a) && nexGetOnce(obj, &b) && a == b && a >= 0) {
      *out = (uint32_t)a;
      return true;
    }
    DIAG_INC(nexGetRetries);
    vTaskDelay(pdMS_TO_TICKS(100));
  }
  DIAG_INC(nexGetFails);
  return false;
}

// =====================================================================
//  14. UI HANDLERS (NexUi task). They read values and send commands to
//      MainControl; they never switch outputs themselves.
// =====================================================================
void dispatchTouch(const TouchEvt& e) {
  for (size_t i = 0; i < sizeof(TOUCH_MAP) / sizeof(TOUCH_MAP[0]); i++) {
    const TouchBinding& b = TOUCH_MAP[i];
    if (b.page == e.page && b.comp == e.comp && b.event == e.event) {
      LOGF("[UI] %s\n", b.name);
      uiEvt = e;                                   // 2.3: the handler may need page / component
      // 2.5: the touch frame has no checksum: one flipped byte can turn e.g. an
      // END frame into "PRESVAA SET". A press that can start a pump is used only
      // if the display really shows that page right now (system variable dp).
      if (b.critical) {
        int32_t dp = -1;
        if (!nexGetExpr("dp", &dp) || dp != (int32_t)e.page) {
          DIAG_INC(touchNoisy);
          evAdd(emc::EV_TOUCH_REJECTED, 3);      // 3 = page check failed
          LOGF("[UI] %s ignored: display is on page %ld, not %u\n", b.name, (long)dp, (unsigned)e.page);
          return;
        }
      }
      b.fn();
      return;
    }
  }
}

void uiReadFailed(const char* what) {
  LOGF("[UI] could not read %s from the display: command ignored, press again\n", what);
}

void uiPresvaaSet() {
  vTaskDelay(pdMS_TO_TICKS(200));
  uint32_t v = 0;
  if (!nexGetNumber("sval", &v)) { uiReadFailed("sval"); return; }
  int sp = constrain((int)v, PRESSURE_SETPOINT_MIN, PRESSURE_SETPOINT_MAX);

  eepromLock();
  bool changed = false;
  changed |= performEepromUpdate(EEPROM_ADDR_PRESVAA_PRESSURE, (uint8_t)sp);
  changed |= performEepromUpdate(EEPROM_ADDR_MASTER_MODE, MODE_PRESVAA);
  if (changed) eepromCommit();
  eepromUnlock();

  CtrlCmd c;
  memset(&c, 0, sizeof(c));
  c.type = CMD_START_PRESVAA;
  c.a[0] = (uint32_t)sp;
  sendCtrl(c);
}

void uiPresvaaiSet() {
  vTaskDelay(pdMS_TO_TICKS(200));
  uint32_t pv = 0, rh = 0, rm = 0, th = 0, tm = 0;
  if (!nexGetNumber("n16", &pv) || !nexGetNumber("h1", &rh) || !nexGetNumber("m1", &rm) ||
      !nexGetNumber("h2", &th)  || !nexGetNumber("m2", &tm)) { uiReadFailed("PRESVAAi settings"); return; }
  if (!timeValid(rh, rm) || !timeValid(th, tm)) {
    LOGLN("[UI] PRESVAAi times out of range: not started");
    return;
  }
  pv = constrain(pv, (uint32_t)PRESSURE_SETPOINT_MIN, (uint32_t)PRESSURE_SETPOINT_MAX);

  eepromLock();
  bool changed = false;
  changed |= performEepromUpdate(EEPROM_ADDR_PRESVAAI_PRESSURE, (uint8_t)pv);
  changed |= performEepromUpdate(EEPROM_ADDR_PRESVAAI_RUN_H, (uint8_t)rh);
  changed |= performEepromUpdate(EEPROM_ADDR_PRESVAAI_RUN_M, (uint8_t)rm);
  changed |= performEepromUpdate(EEPROM_ADDR_PRESVAAI_REST_H, (uint8_t)th);
  changed |= performEepromUpdate(EEPROM_ADDR_PRESVAAI_REST_M, (uint8_t)tm);
  changed |= performEepromUpdate(EEPROM_ADDR_MASTER_MODE, MODE_PRESVAAI);
  if (changed) eepromCommit();
  eepromUnlock();

  CtrlCmd c;
  memset(&c, 0, sizeof(c));
  c.type = CMD_START_PRESVAAI;
  c.a[0] = pv; c.a[1] = rh; c.a[2] = rm; c.a[3] = th; c.a[4] = tm;
  sendCtrl(c);
}

void uiFresvaaSet() {
  vTaskDelay(pdMS_TO_TICKS(200));
  CtrlCmd off;
  memset(&off, 0, sizeof(off));
  off.type = CMD_FLUID_OFF;
  sendCtrl(off);
  vTaskDelay(pdMS_TO_TICKS(300));
  sendNextionCommand("page 8");

  uint32_t pv = 0, rh = 0, rm = 0, dh = 0, dm = 0, vol = 0;
  if (!nexGetNumber("n17", &pv) || !nexGetNumber("h1", &rh) || !nexGetNumber("m1", &rm) ||
      !nexGetNumber("h2", &dh)  || !nexGetNumber("m2", &dm) || !nexGetNumber("f0", &vol)) {
    uiReadFailed("FRESVAA settings");
    return;
  }
  if (!timeValid(rh, rm) || !timeValid(dh, dm) || vol > MAX_FLUID_UNITS) {
    LOGLN("[UI] FRESVAA settings out of range: not started");
    return;
  }
  pv = constrain(pv, (uint32_t)PRESSURE_SETPOINT_MIN, (uint32_t)PRESSURE_SETPOINT_MAX);
  int32_t zero = 0;

  eepromLock();
  bool changed = false;
  changed |= performEepromPut(EEPROM_ADDR_FRESVAA_PRESSURE, pv);
  changed |= performEepromPut(EEPROM_ADDR_FRESVAA_RUN_H, rh);
  changed |= performEepromPut(EEPROM_ADDR_FRESVAA_RUN_M, rm);
  changed |= performEepromPut(EEPROM_ADDR_FRESVAA_DWELL_H, dh);
  changed |= performEepromPut(EEPROM_ADDR_FRESVAA_DWELL_M, dm);
  changed |= performEepromPut(EEPROM_ADDR_FRESVAA_FLUID_VOL, vol);
  changed |= performEepromPut(EEPROM_ADDR_FRESVAA_COUNT, zero);
  changed |= performEepromUpdate(EEPROM_ADDR_MASTER_MODE, MODE_FRESVAA);
  if (changed) eepromCommit();
  eepromUnlock();

  CtrlCmd c;
  memset(&c, 0, sizeof(c));
  c.type = CMD_START_FRESVAA;
  c.a[0] = pv; c.a[1] = rh; c.a[2] = rm; c.a[3] = dh; c.a[4] = dm; c.a[5] = vol;
  sendCtrl(c);
}

// 2.3: END must be HELD for 5 s to stop a therapy. NO popup, NO message box,
// NO confirmation page.
//   The END PRESS event only starts the checks. Then, every 200 ms, the finger
//   position is read from the display (system variables tch0 = x, tch1 = y;
//   0 = no finger). NOTHING is drawn on the display (no box, no countdown,
//   no bar): the only visible sign is the button's own pressed colour.
//     - finger still down ON the END button   -> keep going, therapy runs on
//     - 5 s reached, >= 20 real answers        -> the normal safe stop (CMD_STOP)
//     - finger lifted / END release event / finger off the button / slid /
//       page changed / display did not answer twice in a row
//                                              -> cancelled at once, therapy runs on
//   A short tap, a phantom touch (ESD / RF), a duplicated or corrupted frame
//   can never stop a therapy: at the first read the finger is not there.
//   After a stop, END presses are ignored for 3 s (one stop sequence only).
//   Pumps and control are NOT touched during the hold: they run in the
//   MainControl task; this runs in the NexUi task (watchdog check-in per read).
//   The rules are emc::EndHold (emc_core.h), tested on the PC.
static const EndButton* endButtonFor(uint8_t page, uint8_t comp) {
  for (size_t i = 0; i < sizeof(END_BUTTONS) / sizeof(END_BUTTONS[0]); i++)
    if (END_BUTTONS[i].page == page && END_BUTTONS[i].comp == comp) return &END_BUTTONS[i];
  return NULL;
}

static bool endReadFinger(int32_t* x, int32_t* y) {
  return nexGetExpr("tch0", x) && nexGetExpr("tch1", y);
}

// An END release event of this button waiting in the touch queue? (taken out)
static bool endReleaseQueued(const EndButton* b) {
  TouchEvt e;
  if (xQueuePeek(touchQueue, &e, 0) != pdPASS) return false;
  if (e.page == b->page && e.comp == b->comp && e.event == NEX_EV_RELEASE) {
    xQueueReceive(touchQueue, &e, 0);
    return true;
  }
  return false;
}

// END presses / releases still queued after a stop are thrown away
static void endDrainQueue() {
  TouchEvt e;
  while (xQueuePeek(touchQueue, &e, 0) == pdPASS && endButtonFor(e.page, e.comp) != NULL)
    xQueueReceive(touchQueue, &e, 0);
}

static const char* endCancelName(uint8_t r) {
  switch (r) {
    case emc::EndHold::CANCEL_RELEASED:  return "released before 5 s";
    case emc::EndHold::CANCEL_MOVED:     return "finger moved";
    case emc::EndHold::CANCEL_NO_ANSWER: return "display did not answer (enough)";
    case emc::EndHold::CANCEL_OUTSIDE:   return "finger not on the END button";
    case emc::EndHold::CANCEL_PAGE:      return "page changed";
    default:                             return "?";
  }
}

void uiEndTherapy() {
  uint32_t now = millis();
  uint32_t lock = endLockUntilMs;
  if (lock != 0 && (int32_t)(lock - now) > 0) {     // a stop was just done: no second stop sequence
    DIAG_INC(endLocked);
    return;
  }
  endLockUntilMs = 0;
  if (therapyMode == MODE_STOPPED) {               // nothing runs (old therapy page still shown): home page only
    queueNexf("page %ld", (long)(PAGE_HOME));
    return;
  }
  const EndButton* b = endButtonFor(uiEvt.page, uiEvt.comp);
  if (b == NULL) return;
  DIAG_INC(endAsked);

  const emc::EndRegion area = { b->x - END_MARGIN_PX, b->y - END_MARGIN_PX,
                                b->x + b->w + END_MARGIN_PX, b->y + b->h + END_MARGIN_PX };
  emc::EndHold h;
  int32_t x = 0, y = 0;
  bool ok = endReadFinger(&x, &y);
  emc::EndHold::Result r = h.begin(millis(), ok, x, y, area);
  if (r != emc::EndHold::HOLDING) {                // a tap, a phantom touch or no answer: nothing shown
    DIAG_INC(endCancelled);
    if (r == emc::EndHold::CANCEL_OUTSIDE) DIAG_INC(endOutsideCancels);
    evAdd(emc::EV_END_CANCELLED, (uint8_t)r);
    LOGF("[UI] END tap (%s): therapy continues. Hold END 5 s to stop\n", endCancelName((uint8_t)r));
    return;
  }
  uint8_t page0 = nexPage;
  evAdd(emc::EV_END_ASKED, b->page);
  LOGF("[UI] END held on %s: keep holding 5 s to stop\n", b->name);
  uint32_t nextPoll = millis() + END_POLL_MS;      // fixed 200 ms schedule: the reads (~50 ms) do not stretch it
  for (;;) {
    wdCheckIn(WD_NEX_UI);
    int32_t wait = (int32_t)(nextPoll - millis());
    if (wait < 20) { wait = 20; nextPoll = millis() + 20; }
    vTaskDelay(pdMS_TO_TICKS(wait));
    nextPoll += END_POLL_MS;
    if (therapyMode == MODE_STOPPED) return;      // stopped some other way meanwhile
    bool released = endReleaseQueued(b);
    bool pageOk = (nexPage == page0);
    ok = released ? true : endReadFinger(&x, &y);
    r = h.update(millis(), ok, x, y, released, pageOk, END_HOLD_MS, END_MAX_MOVE_PX, END_MIN_GOOD_READS);
    if (r == emc::EndHold::HOLDING) continue;
    if (r == emc::EndHold::CONFIRMED) {
      DIAG_INC(endHeldStops);
      evAdd(emc::EV_END_HELD, b->page);
      LOGF("[UI] END held 5 s (%u position answers): therapy stops\n", (unsigned)h.goodReads);
      uint32_t until = millis() + END_LOCK_MS;
      endLockUntilMs = until ? until : 1;
      CtrlCmd c; memset(&c, 0, sizeof(c)); c.type = CMD_STOP; c.a[0] = 1;   // 1 = from the END hold
      sendCtrl(c);                                   // the existing safe stop; shows the home page
      endDrainQueue();
      return;
    }
    DIAG_INC(endCancelled);
    if (r == emc::EndHold::CANCEL_RELEASED && released) DIAG_INC(endReleaseCancels);
    if (r == emc::EndHold::CANCEL_OUTSIDE) DIAG_INC(endOutsideCancels);
    evAdd(emc::EV_END_CANCELLED, (uint8_t)r);
    LOGF("[UI] END hold cancelled (%s): therapy continues\n", endCancelName((uint8_t)r));
    return;
  }
}


void uiPrime() {
  CtrlCmd c;
  memset(&c, 0, sizeof(c));
  c.type = CMD_PRIME_TOGGLE;
  sendCtrl(c);
}

void uiEndFresvaaMotor() {
  CtrlCmd c;
  memset(&c, 0, sizeof(c));
  c.type = CMD_FLUID_OFF_HOME;
  sendCtrl(c);
}

void uiBrightness() {
  uint32_t v = 0;
  if (!nexGetNumber("h0", &v)) { uiReadFailed("h0"); return; }
  if (v > 100) v = 100;
  int brightness = map((long)v, 0, 100, 20, 100);
  savedBrightness = brightness;
  eepromLock();
  if (performEepromUpdate(EEPROM_ADDR_BRIGHTNESS, (uint8_t)brightness)) eepromCommit();
  eepromUnlock();
  char command[16];
  snprintf(command, sizeof(command), "dims=%d", brightness);
  sendNextionCommand(command);
}

void uiMainMenu() { sendNextionCommand("page 1"); }

// =====================================================================
//  15. RTOS TASKS
// =====================================================================
void nextionRxTask(void* pv) {                  // owns the UART receive side and the link supervision
  wdRegister(WD_NEX_RX);
  for (;;) {
    wdCheckIn(WD_NEX_RX);
    testHangPoint(WD_NEX_RX);
    int budget = 64;
    while (budget-- > 0 && nexSerial.available() > 0) {
      uint8_t b = (uint8_t)nexSerial.read();
      if (!testWindow(testDeafUntil)) nexParseByte(b);
    }
#if EMC_INJECT
    if (injGarbage > 0) {                        // "garbage": random bytes, as ESD / burst would produce
      static emc::Lcg rng(0xC0FFEE);
      for (int i = 0; i < 32 && injGarbage > 0; i++, injGarbage--) {
        uint8_t g = (uint8_t)(rng.next() >> 24);
        if (g == 0x65) g = 0x64;                 // noise must not form a real touch event by itself
        nexParseByte(g);
      }
    }
#endif
    nexParser.poll(millis(), NEX_PARSE_TIMEOUT_MS);   // 2.4: drop frames left incomplete
    diag.parserIncomplete = nexParser.incomplete;
    {                                            // 2.3: noise seen by the parser (for the touch guard)
      uint32_t bb = nexParser.badBytes;
      touchGuard.noise(millis(), bb - touchBadSeen, TOUCH_NOISE_MIN_BYTES);
      touchBadSeen = bb;
    }
    nexLinkSupervise();
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

void nextionSenderTask(void* pv) {
  wdRegister(WD_NEX_TX);
  NexCmd c;
  for (;;) {
    wdCheckIn(WD_NEX_TX);
    testHangPoint(WD_NEX_TX);
    if (xQueueReceive(nextionCommandQueue, &c, pdMS_TO_TICKS(500)) != pdPASS) continue;
    if (c.s[0] == NEX_DELAY_MARK) {
      uint16_t ms = (uint16_t)((uint8_t)c.s[1] | ((uint16_t)(uint8_t)c.s[2] << 8));
      vTaskDelay(pdMS_TO_TICKS(ms));
      continue;
    }
    sendNextionCommand(c.s);
  }
}

void nextionUiTask(void* pv) {
  wdRegister(WD_NEX_UI);
  xQueueReset(touchQueue);                       // touches made while booting are dropped
  TouchEvt e;
  for (;;) {
    wdCheckIn(WD_NEX_UI);
    testHangPoint(WD_NEX_UI);
    if (xQueueReceive(touchQueue, &e, pdMS_TO_TICKS(200)) == pdPASS) dispatchTouch(e);
  }
}

void mainControlTask(void* pv) {
  wdRegister(WD_CONTROL);
  uint32_t lastPid = millis(), lastWarm = 0, lastRefresh = 0;
  CtrlCmd cmd;
  for (;;) {
    wdCheckIn(WD_CONTROL);
    testHangPoint(WD_CONTROL);

    while (xQueueReceive(ctrlQueue, &cmd, 0) == pdPASS) handleCtrlCmd(cmd);
    fastSafetyCheck();                           // 3.0: every 10 ms, before the PID
    uint32_t now = millis();
    if (now - lastPid >= PID_DT_MS) {
      float dt = (now - lastPid) / 1000.0f;
      if (now - lastPid > diag.ctrlMaxGapMs) diag.ctrlMaxGapMs = now - lastPid;   // 2.3: timing watch
      if (ctrlDl.tick(now, CTRL_DEADLINE_MS)) {                                    // 2.4: missed deadline
        DIAG_INC(ctrlDeadlineMisses);
        static uint32_t lastEv = 0;
        if (lastEv == 0 || now - lastEv > 1000) { lastEv = now | 1; evAdd(emc::EV_DEADLINE_MISS, WD_CONTROL); }
      }
      lastPid = now;
      uint32_t t0 = micros();
      controlStep(dt);
      uint32_t us = micros() - t0;
      if (us > diag.ctrlMaxUs) diag.ctrlMaxUs = us;
      ctrlDl.runTime(us);
      ctrlLastStepMs = millis();
      updateEpStats(dt);
      updateStatusAndAlarm();
    }

    samplerService();                            // 2.3: restart a stalled pressure sampler
    if (takeCountdownExpired()) onCountdownExpired();
    if (fresPhase == FRES_FLUID) fresFluidService(now);

    if (primeOn && PRIME_MAX_MS > 0 && now - primeStartMs >= PRIME_MAX_MS) {
      primeOn = false;
      LOGLN("[PRIME] auto-off after PRIME_MAX_MS");
    }

    // Fluid pump: single place that drives the pin, re-written every 10 ms
    bool want = fluidPhaseOn || primeOn;
    if (testProfile) want = loadFluid;          // 3.0: test load profiles
    // 2.4: confirmed sensor fault = defined safe state: fluid pump OFF too
    // (the FRESVAA fluid time is frozen meanwhile, see fresFluidService)
    if (sensorFault) want = false;
    fluidOutput = want;
    if (!shuttingDown) digitalWrite(FLUID_PIN, want ? HIGH : LOW);   // 2.5: no write during a restart

    if (now - lastWarm >= WARM_SAVE_MS)       { lastWarm = now;    warmSave(); }
    if (now - lastRefresh >= OUTPUT_REFRESH_MS) { lastRefresh = now; refreshOutputs(); }

    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

void countdownTask(void* pv) {
  wdRegister(WD_COUNTDOWN);
  TickType_t xLastWakeTime = xTaskGetTickCount();
  const TickType_t xFrequency = pdMS_TO_TICKS(1000);

  for (;;) {
    vTaskDelayUntil(&xLastWakeTime, xFrequency);
    wdCheckIn(WD_COUNTDOWN);
    testHangPoint(WD_COUNTDOWN);

    bool active;
    uint32_t h, m;
    portENTER_CRITICAL(&timerMux);
    active = countdown_active;
    if (active) {
      if (hours == 0 && minutes == 0 && seconds == 0) {
        countdown_active = false;
        countdownExpired = true;
      } else if (seconds == 0) {
        if (minutes == 0) { if (hours > 0) { hours = hours - 1; minutes = 59; } }
        else minutes = minutes - 1;
        seconds = 59;
      } else {
        seconds = seconds - 1;
      }
    }
    h = hours; m = minutes;
    portEXIT_CRITICAL(&timerMux);
    if (!active) continue;

    if (therapyMode == MODE_FRESVAA && fresPhase == FRES_RUN) {
      queueNexf("page9.fh.val=%ld", (long)(h));
      queueNexf("page9.fm.val=%ld", (long)(m));
    } else if (therapyMode == MODE_FRESVAA && fresPhase == FRES_DWELL) {   // dwell page (anti-flicker)
      queueNextionCommand("vis page11.f0,0");
      queueNextionDelay(10);                     // 3.0: pause in the SENDER, this task never blocks
      queueNexf("page11.f0.val=%ld", (long)(h));
      queueNextionDelay(10);
      queueNextionCommand("vis page11.f0,1");
      queueNextionCommand("vis page11.n0,0");
      queueNextionDelay(10);
      queueNexf("page11.n0.val=%ld", (long)(m));
      queueNextionDelay(10);
      queueNextionCommand("vis page11.n0,1");
    } else if (presvaaiCurrentState == PRESVAAI_RUNNING) {
      queueNexf("page6.runh.val=%ld", (long)(h));
      queueNexf("page6.runm.val=%ld", (long)(m));
    } else if (presvaaiCurrentState == PRESVAAI_RESTING) {
      queueNexf("page7.resth.val=%ld", (long)(h));
      queueNexf("page7.restm.val=%ld", (long)(m));
    }
  }
}

void onMutePressed() {
  evAdd(emc::EV_MUTE, 0);
  if (buzzeron == 1 && !buzzerSilenced) {
    buzzerSilenced = true;
    LOGLN("[Buzzer] Muted.");
  } else if (techAlarmActive() && !techSilenced) {
    techSilenced = true;
    paramFault = false;                          // settings alarm is acknowledged by MUTE
    resumeBlockedAlarm = false;                  // 2.3: "therapy not resumed" is acknowledged by MUTE too
    LOGLN("[Buzzer] Technical alarm muted.");
  }
}

// Mute button (debounced) + buzzer.
// Clinical alarm (leak / sensor): continuous tone, as before.
// Technical alarm (display lost / settings invalid): short beep every 1.5 s.
void buzzerAndMuteTask(void* pv) {
  wdRegister(WD_BUZZER);
  uint8_t lowTicks = 0;
  bool longPressDone = false;                    // 2.1: the 5 s EMC-exit press was handled
  bool toneOn = false;
  uint32_t patternStart = millis();

  for (;;) {
    wdCheckIn(WD_BUZZER);
    testHangPoint(WD_BUZZER);

    // 2.3: MS switch (SW1). Not used by the therapy; debounced and its
    // interference pulses counted, so the input is verified for later use.
    if (msDeb.update(digitalRead(MS_SWITCH_PIN) == LOW, MS_DEBOUNCE_TICKS)) msPressed = msDeb.state;
    diag.msGlitches = msDeb.glitches;

    if (digitalRead(MUTE_PIN) == LOW) {
      if (lowTicks < 255) lowTicks++;
    } else {
      if (longPressDone) { /* EMC exit already handled */ }
      else if (lowTicks >= MUTE_MIN_TICKS) onMutePressed();   // acts on release, as before
      else if (lowTicks > 0) DIAG_INC(muteGlitches);              // too short: noise, ignored
      lowTicks = 0;
      longPressDone = false;
    }

    bool techActive = techAlarmActive();
    if (!techActive) techSilenced = false;
    bool clinical = (buzzeron == 1) && !buzzerSilenced;
    bool tech     = techActive && !techSilenced;

    // 2.3: ONLY the clinical pressure alarm sounds. Technical faults (sensor,
    // display link, settings, plausibility, battery, resume blocked) are kept
    // as flags + event log entries, without the buzzer.
    bool want = clinical;
#if TEST_PROFILE_BUZZER
    if (testProfile && loadBuzz) want = true;   // 3.0: buzzer as a test load (pulses only)
#endif
#if TECH_ALARM_SOUND
    // 2.5: optional technical-alarm beep (see TECH_ALARM_SOUND, section 0)
    if (!want && tech) want = ((millis() - patternStart) % TECH_BEEP_PERIOD_MS) < TECH_BEEP_ON_MS;
#else
    (void)tech; (void)patternStart;
#endif
#if EMC_INJECT
    if (testBuzzUntil != 0 && (int32_t)(testBuzzUntil - millis()) > 0) want = true;   // "buzz <ms>" test command
#endif

    if (want && !toneOn)       { tone(BUZZER_PIN, BUZZER_FREQ); toneOn = true; }
    else if (!want && toneOn)  { noTone(BUZZER_PIN);            toneOn = false; }

    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

void batteryMonitorTask(void* pv) {
  wdRegister(WD_BATTERY);
  int lastSent = -2;
  uint32_t lastSendMs = 0;
  for (;;) {
    wdCheckIn(WD_BATTERY);
    testHangPoint(WD_BATTERY);
    int level = getBatteryLevel();               // takes one 1 ms burst every call (10 ms)
    battLevel = level;
    batteryAlarmService(level);                  // 2.3
    uint32_t now = millis();
    // send on change, and every 5 s anyway (repairs the bar after a display glitch)
    if (level != -1 && (level != lastSent || now - lastSendMs >= 5000 || battForceSend)) {
      battForceSend = false;
      lastSent = level;
      lastSendMs = now;
      queueNexf("j0.val=%ld", (long)(level));
    }
    vTaskDelay(pdMS_TO_TICKS(10));               // = BATT_BURST_PERIOD_MS (section 16)
  }
}

// =====================================================================
//  16. BATTERY (R1 = 30k, R2 = 10k -> divider ratio 4.0)
//      0-100 % in 1 % steps: burst sampling (2.1) -> trimmed mean -> EMA filter
//      -> % -> hysteresis/slew (filter, % and hysteresis unchanged)
// =====================================================================
// 3.0: percent and "battery low" come from the FILTERED RAW ADC value, with
// the thresholds of the ST7789 device (section 4). The voltage is only shown
// in the diagnostics (calibrated mV, see battRawToV).
const float BATT_HYST_PCT  = 2.0f;     // shown % only changes once the real % is this far away
// 2.1: sampling spread in time. 2.0 took 32 samples in 3.2 ms every 200 ms:
// mains (50/60 Hz) and 1 kHz ripple were caught at a random phase. Now:
//   every 10 ms : burst of 8 samples, 125 us apart = exactly 1 ms (one 1 kHz period)
//   every 200 ms: 20 bursts (10 periods of 50 Hz, 12 of 60 Hz), sorted,
//                 2 lowest + 2 highest dropped, rest averaged.
#define BATT_BURST_N       8           // samples per burst
#define BATT_BURST_STEP_US 125         // 8 x 125 us = 1 ms
#define BATT_BURST_PERIOD_MS 10        // one burst every 10 ms
#define BATT_BURSTS        20          // bursts per reading (200 ms)
#define BATT_BURST_TRIM    2           // lowest/highest bursts thrown away

// 2.5: ADC2 battery channel: 12 bit, 11 dB, eFuse calibration (once)
void battAdcInit() {
#if ESP_ARDUINO_VERSION_MAJOR < 3
  adc2_config_channel_atten(BATT_ADC2_CH, ADC_ATTEN_DB_11);
  adc2_config_channel_atten(CHARGE_ADC2_CH, ADC_ATTEN_DB_11);   // 3.0: charger input
  esp_adc_cal_characterize(ADC_UNIT_2, ADC_ATTEN_DB_11, ADC_WIDTH_BIT_12, 1100, &battChars);
#endif
}

// 2.5: raw count -> battery voltage (calibrated mV at the pin, divider 30k/10k)
static float battRawToV(float raw) {
#if ESP_ARDUINO_VERSION_MAJOR < 3
  float pinMv = (float)esp_adc_cal_raw_to_voltage((uint32_t)(raw + 0.5f), &battChars);
#else
  float pinMv = raw / ADC_RESOLUTION * ADC_REF_VOLTAGE * 1000.0f;
#endif
  return (pinMv / 1000.0f) * ((R1 + R2) / R2) * BATT_CAL_GAIN - BATT_CAL_OFFSET;
}

// One burst (raw average). 2.5: taken by the pressure sampler (core 2.x);
// returns false if it did not complete within 20 ms.
static bool batteryBurst(uint16_t* out) {
#if ESP_ARDUINO_VERSION_MAJOR < 3
  battBurstDone = false;
  battBurstReq = true;
  for (int i = 0; i < 20 && !battBurstDone; i++) vTaskDelay(pdMS_TO_TICKS(1));
  if (!battBurstDone) { battBurstReq = false; return false; }
  battBurstDone = false;
  *out = battBurstRaw;
  return true;
#else
  uint32_t sum = 0;
  for (int i = 0; i < BATT_BURST_N; i++) { sum += analogRead(BATT_ADC_PIN); delayMicroseconds(BATT_BURST_STEP_US); }
  *out = (uint16_t)(sum / BATT_BURST_N);
  return true;
#endif
}

static uint16_t battBursts[BATT_BURSTS];
volatile float  battLastRawV = 0;               // 2.5: last unfiltered reading (V), for "adc"
static int      battBurstCount = 0;

// 3.0: one reading every 200 ms (20 bursts of 8 samples, taken by the
// sampler). Measured ALL the time, also while the pumps run (as on the ST7789
// device; its thresholds include the load). 2.1-2.5 held the value while a
// pump ran - with a pump running for a long time "battery low" was never seen.
int getBatteryLevel() {
  static int cachedLevel = -1;
  uint16_t raw = 0;
  if (!batteryBurst(&raw)) return cachedLevel;     // burst not done: next time
  battBursts[battBurstCount++] = raw;
  if (battBurstCount >= BATT_BURSTS) {
    battBurstCount = 0;
    // refuse an implausible reading (ADC rail = wire open / shorted or ADC
    // saturated by RF / ESD; too much spread = heavy interference)
    int bad = emc::battBurstsPlausible(battBursts, BATT_BURSTS, BATT_BURST_TRIM, BATT_RAIL_LO, BATT_RAIL_HI, BATT_MAX_SPREAD);
    if (bad) {
      static uint32_t lastLog = 0;
      DIAG_INC(battInvalid);
      if (lastLog == 0 || millis() - lastLog > 60000) { lastLog = millis() | 1; evAdd(emc::EV_BATT_INVALID, (uint8_t)bad); }
    } else {
      cachedLevel = computeBatteryLevel();
    }
  }
  return cachedLevel;
}

int computeBatteryLevel() {
  // 1. 20 burst averages, sorted, 2 lowest + 2 highest dropped, rest averaged (raw counts)
  float adc = emc::trimmedMeanU16(battBursts, BATT_BURSTS, BATT_BURST_TRIM);
  battLastRaw = (uint16_t)adc;
  battLastRawV = battRawToV(adc);

  // 2. EMA filter on the raw value (as the ST7789 device: 0.1 per second)
  static bool first = true;
  static float filtered = 0;
  if (first) { filtered = adc; first = false; }
  else filtered = BAT_EMA_ALPHA * adc + (1.0f - BAT_EMA_ALPHA) * filtered;
  battFilteredAdc = filtered;
  battVoltage = battRawToV(filtered);             // diagnostics only

  // 3. charger input (confirmed over CHARGE_CONFIRM readings)
  static uint8_t chg = 0;
  bool chNow = chargeRaw > CHARGE_ADC_ON;
  if (chNow != battCharging) { if (++chg >= CHARGE_CONFIRM) { battCharging = chNow; chg = 0; } }
  else chg = 0;

  // 4. percent: BAT_ADC_LOW = 0 %, BAT_ADC_FULL = 100 %
  float pct = (filtered - BAT_ADC_LOW) / (BAT_ADC_FULL - BAT_ADC_LOW) * 100.0f;
  pct = constrain(pct, 0.0f, 100.0f);

  // 5. shown value only moves when the real value has really moved
  static int shown = -1;
  if (shown == -1) shown = (int)(pct + 0.5f);
  else if (fabsf(pct - shown) >= BATT_HYST_PCT) shown = (int)(pct + 0.5f);
  return constrain(shown, 0, 100);
}

// 3.0: battery low, as on the ST7789 device:
//   filtered ADC < BAT_ADC_LOW                    -> LOW
//   filtered ADC > BAT_ADC_RECOVER or charging    -> not low
// When it becomes LOW: the therapy is stopped (pumps off) and the saved run
// state is cleared (MODE_STOPPED in EEPROM), so the device does NOT restart
// the therapy after it is switched off / the battery is changed. New starts
// and PRIME are refused while it is low. No text, no page (j0 shows 0 %);
// the event log has "battery-low-stop". BENCH_TEST_NO_BATTERY = 1 disables it.
void batteryAlarmService(int level) {
  if (level < 0) return;
  float f = battFilteredAdc;
#if BENCH_TEST_NO_BATTERY
  battLowWarn = false;
  (void)f;
#else
  if (!battLowWarn && f < BAT_ADC_LOW) {
    battLowWarn = true;
    evAdd(emc::EV_BATT_LOW, (uint8_t)level);
    LOGF("[BATT] battery LOW (ADC %.0f < %.0f): therapy stopped, run state cleared\n", f, BAT_ADC_LOW);
    CtrlCmd c; memset(&c, 0, sizeof(c)); c.type = CMD_BATT_LOW; sendCtrl(c);
  } else if (battLowWarn && (f > BAT_ADC_RECOVER || battCharging)) {
    battLowWarn = false;
    LOGF("[BATT] battery recovered (ADC %.0f%s)\n", f, battCharging ? ", charging" : "");
  }
#endif
}

// one battery reading right now (20 bursts, ~200 ms), used at boot to
// classify a brown-out reset. Returns the raw ADC value, 0 = not plausible.
float measureBatteryNow() {
  uint16_t b[BATT_BURSTS];
  for (int i = 0; i < BATT_BURSTS; i++) { if (!batteryBurst(&b[i])) b[i] = 0; delay(BATT_BURST_PERIOD_MS); }
  if (emc::battBurstsPlausible(b, BATT_BURSTS, BATT_BURST_TRIM, BATT_RAIL_LO, BATT_RAIL_HI, BATT_MAX_SPREAD) != 0) return 0.0f;
  return emc::trimmedMeanU16(b, BATT_BURSTS, BATT_BURST_TRIM);
}

// brown-out reset -> was the battery really low (supply problem), or was it a
// short dip (motor inrush, ESD on the supply, loose contact)? Logged and
// counted in EEPROM. 3.0: judged with the raw BAT_ADC_LOW threshold.
void classifyBrownout() {
  if (bootReset != ESP_RST_BROWNOUT) return;
  float raw = measureBatteryNow();
  uint8_t cls = (raw <= 1.0f) ? 0 : (raw < BAT_ADC_LOW ? 1 : 2);
  evAdd(emc::EV_BROWNOUT, cls);
  eepromIncByte(EEPROM_ADDR_BROWNOUTS);
  eepromCommit();
  SYSF("[BOOT] brown-out reset: battery ADC %.0f -> %s\n", raw,
                cls == 1 ? "battery LOW (real supply problem)" : cls == 2 ? "battery OK (short supply dip / ESD / inrush)" : "battery not measurable");
}

// =====================================================================
//  17. DIAGNOSTICS: telemetry + test commands on the debug UART (H1)
// =====================================================================

void printDiagReport() {
  uint16_t n = 0;
  EEPROM.get(EEPROM_ADDR_ABN_RESETS, n);
  if (n == 0xFFFF) n = 0;
  Serial.println("---------------- DIAG ----------------");
  Serial.printf("fw %s  uptime %lu s  this boot: %s\n", FW_VERSION, (unsigned long)(millis() / 1000), resetReasonName(bootReset));
  Serial.printf("abnormal resets total %u, last: %s, hung task: %s\n", (unsigned)n,
                resetReasonName((esp_reset_reason_t)EEPROM.read(EEPROM_ADDR_LAST_RESET)),
                wdName(EEPROM.read(EEPROM_ADDR_LAST_HUNG_TASK)));
  Serial.printf("display link %s, HMI page %u, heartbeats %lu, frames %lu, bad bytes %lu, UART errors %lu (last %u)\n",
                nexLinkUp ? "UP" : "LOST", (unsigned)nexPage, (unsigned long)diag.nexHb, (unsigned long)diag.nexFrames,
                (unsigned long)(diag.nexBadBytes + nexParser.badBytes), (unsigned long)diag.nexUartErrors,
                (unsigned)diag.nexLastUartErr);
  Serial.printf("display errors %lu (last 0x%02X), link losses %lu, recoveries %lu, display restarts %lu, display boots %lu, resyncs %lu\n",
                (unsigned long)diag.nexErrFrames, (unsigned)diag.nexLastErr, (unsigned long)diag.nexLinkLosses,
                (unsigned long)diag.nexRecoveries, (unsigned long)diag.nexDisplayRestarts,
                (unsigned long)diag.nexDisplayBoots, (unsigned long)diag.nexResyncs);
  Serial.printf("tx drops %lu, queue drops %lu, get retries %lu, get fails %lu\n",
                (unsigned long)diag.nexTxDrops, (unsigned long)diag.nexQueueDrops,
                (unsigned long)diag.nexGetRetries, (unsigned long)diag.nexGetFails);
  Serial.printf("sensor glitches %lu, sensor faults %lu, mute glitches %lu, alarms %lu\n",
                (unsigned long)diag.sensorGlitches, (unsigned long)diag.sensorFaults,
                (unsigned long)diag.muteGlitches, (unsigned long)diag.alarmEvents);
  Serial.printf("essential performance: max deviation %.1f mmHg, time off target %lu ms\n",
                diag.epMaxDevMmHg, (unsigned long)diag.epOutOfTolMs);
  Serial.printf("pressure sampler %lu samples/s, valid blocks %d/100, stalls %lu, jump holds %lu, rise alarms %lu\n",
                (unsigned long)samplerRate, (int)lastValidBlocks, (unsigned long)diag.samplerStalls,
                (unsigned long)diag.plausHolds, (unsigned long)diag.plausRiseAlarms);
  Serial.printf("heartbeat gaps %lu, repeats %lu; END asked %lu, cancelled %lu; EMC mode %u%s\n",
                (unsigned long)diag.hbGaps, (unsigned long)diag.hbRepeats, (unsigned long)diag.endAsked,
                (unsigned long)diag.endCancelled, 0u, "");
  Serial.printf("END held-stops %lu; pages restored %lu; display self-restarts %lu; tasks restarted (soft) %lu\n",
                (unsigned long)diag.endHeldStops, (unsigned long)diag.pageRestores,
                (unsigned long)diag.displaySelfRestarts, (unsigned long)diag.taskRecoveries);
  {                                              // 2.3
    uint8_t bo = EEPROM.read(EEPROM_ADDR_BROWNOUTS), sf = EEPROM.read(EEPROM_ADDR_SENSOR_FAULTS);
    int sc = settingsCheck();
    Serial.printf("2.3: touch duplicates %lu, refused in noise %lu; END release-cancels %lu, off-button %lu, locked %lu\n",
                  (unsigned long)diag.touchDuplicates, (unsigned long)diag.touchNoisy, (unsigned long)diag.endReleaseCancels,
                  (unsigned long)diag.endOutsideCancels, (unsigned long)diag.endLocked);
    Serial.printf("2.3: sampler restarts %lu, ADC low %lu / high %lu samples, PWM re-inits %lu, UART short writes %lu\n",
                  (unsigned long)diag.samplerRestarts, (unsigned long)diag.adcLowSamples, (unsigned long)diag.adcHighSamples,
                  (unsigned long)diag.pwmReinits, (unsigned long)diag.nexTxShort);
    Serial.printf("2.3: battery %.2f V (%d %%)%s%s, invalid readings %lu; MS switch %s, glitches %lu\n",
                  (float)battVoltage, (int)battLevel, battLowWarn ? " LOW" : "", battCritical ? " CRITICAL" : "",
                  (unsigned long)diag.battInvalid, msPressed ? "pressed" : "released", (unsigned long)diag.msGlitches);
    Serial.printf("2.3: control step max %lu us, max gap between steps %lu ms; resume blocked %lu\n",
                  (unsigned long)diag.ctrlMaxUs, (unsigned long)diag.ctrlMaxGapMs, (unsigned long)diag.resumeBlocked);
    Serial.printf("2.3: EEPROM: brown-outs %u, sensor faults %u, settings checksum %s\n",
                  (unsigned)(bo == 0xFF ? 0 : bo), (unsigned)(sf == 0xFF ? 0 : sf),
                  sc == 0 ? "OK" : sc == 1 ? "not sealed yet" : "WRONG");
  }
  Serial.printf("profile %s, CPU %lu MHz, events logged %lu\n", FW_PROFILE_NAME,
                (unsigned long)getCpuFrequencyMhz(), (unsigned long)evLog.total);
  Serial.printf("free heap %lu bytes, min free heap %lu bytes\n",
                (unsigned long)ESP.getFreeHeap(), (unsigned long)ESP.getMinFreeHeap());
  Serial.print("stack left (bytes):");
  for (int i = 0; i < taskCount; i++) {
    unsigned hw = 0;
    portENTER_CRITICAL(&taskMux);
    if (taskHandles[i]) hw = (unsigned)uxTaskGetStackHighWaterMark(taskHandles[i]);
    portEXIT_CRITICAL(&taskMux);
    Serial.printf(" %s=%u", taskNames[i], hw);
  }
  Serial.println();
  Serial.println("--------------------------------------");
}

#if EMC_TEST_COMMANDS
static void stPrint(const char* line) { LOGLN(line); wdCheckIn(WD_DIAG); }   // 2.5: watchdog fed per test line

// "selftest": the logic checks of emc_core.h (same as on the PC) + live
// checks of THIS device. Prints PASS/FAIL per line and a summary.
void runSelfTest() {
  Serial.println("==== SELF-TEST part 1: logic (same code as host_tests on the PC) ====");
  wdCheckIn(WD_DIAG);
  emc::TestStats st = emc::runSelfTests(stPrint);
  wdCheckIn(WD_DIAG);
  Serial.println("==== SELF-TEST part 2: live checks on this device ====");
  char d[100];

  // 1. sampler rate (expected 4000 samples/s)
  uint32_t s0, s1;
  portENTER_CRITICAL(&ringMux); s0 = pRing.samples; portEXIT_CRITICAL(&ringMux);
  uint32_t t0 = micros();
  vTaskDelay(pdMS_TO_TICKS(500));
  portENTER_CRITICAL(&ringMux); s1 = pRing.samples; portEXIT_CRITICAL(&ringMux);
  uint32_t us = micros() - t0;
  float rate = (s1 - s0) * 1e6f / (float)us;
  snprintf(d, sizeof(d), "%.0f samples/s (expected 4000)", rate);
  emc::tReport(stPrint, st, rate > 3800 && rate < 4200, "pressure sampler running at 4 kHz", d);

  // 2. a valid reading with nearly all blocks valid (sensor connected and in range)
  static emc::PressureRing rc;                  // own copy: MainControl's reader state is not touched
  portENTER_CRITICAL(&ringMux); rc = pRing; portEXIT_CRITICAL(&ringMux);
  float mv = 0;
  int nv = 0;
  bool ok = emc::ringReading(rc, SAMPLER_MIN_VALID_PCT, SAMPLER_TRIM_PCT, &mv, &nv);
  snprintf(d, sizeof(d), "%.0f mV, %d/100 valid blocks, vac %.1f mmHg", mv, nv, vac);
  emc::tReport(stPrint, st, ok && nv >= 90, "pressure reading valid", d);

  // 3. CPU clock
  snprintf(d, sizeof(d), "%lu MHz (build setting %d)", (unsigned long)getCpuFrequencyMhz(), EMC_CPU_MHZ);
  emc::tReport(stPrint, st, getCpuFrequencyMhz() == EMC_CPU_MHZ, "CPU clock", d);

  // 4. pump PWM: set once, 1 kHz (core 2.0.x reads 0 Hz while the pump runs at full effort: run with the pump not at 100 %)
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  uint32_t f = ledcReadFreq(MOTOR_PIN);
#else
  uint32_t f = (uint32_t)ledcReadFreq(PUMP_LEDC_CHANNEL);
#endif
  snprintf(d, sizeof(d), "%lu Hz on LEDC channel %d", (unsigned long)f, PUMP_LEDC_CHANNEL);
  emc::tReport(stPrint, st, f >= 990 && f <= 1010, "pump PWM frequency", d);

  // 5. event log in RTC memory: write + read back
  uint32_t before = evLog.total;
  evAdd(emc::EV_NONE, 0xEE);
  const emc::EventEntry& last = evLog.at(evLog.count - 1);
  ok = evLog.valid() && evLog.total == before + 1 && last.type == emc::EV_NONE && last.arg == 0xEE;
  snprintf(d, sizeof(d), "%lu events since power-on", (unsigned long)evLog.total);
  emc::tReport(stPrint, st, ok, "event log write / read back", d);

  // 6. all watched tasks alive
  uint32_t all = (1u << WD_COUNT) - 1;
  snprintf(d, sizeof(d), "mask 0x%02lX of 0x%02lX", (unsigned long)wdActiveMask, (unsigned long)all);
  emc::tReport(stPrint, st, wdActiveMask == all, "all tasks registered with the watchdog", d);

  // 7. stacks: every task keeps > 512 bytes spare
  unsigned minStack = 0xFFFF; const char* minName = "-";
  for (int i = 0; i < taskCount; i++) {
    unsigned hw = 0xFFFF;
    portENTER_CRITICAL(&taskMux);
    if (taskHandles[i]) hw = (unsigned)uxTaskGetStackHighWaterMark(taskHandles[i]);
    portEXIT_CRITICAL(&taskMux);
    if (hw < minStack) { minStack = hw; minName = taskNames[i]; }
  }
  snprintf(d, sizeof(d), "smallest spare: %s %u bytes", minName, minStack);
  emc::tReport(stPrint, st, minStack > 512, "task stacks", d);

  // 8. heap
  snprintf(d, sizeof(d), "min free %lu bytes", (unsigned long)ESP.getMinFreeHeap());
  emc::tReport(stPrint, st, ESP.getMinFreeHeap() > 30000, "heap", d);

  // 9. display handshake (needs the updated HMI)
  snprintf(d, sizeof(d), "link %s, heartbeats %lu, gaps %lu", nexLinkUp ? "UP" : "LOST",
           (unsigned long)diag.nexHb, (unsigned long)diag.hbGaps);
  emc::tReport(stPrint, st, nexLinkUp && hbSeen, "display heartbeat (updated HMI)", d);

  // 10. END hold needs the finger position: "get tch0" and "get tch1" must answer (0 = nobody touching)
  {
    int32_t tx = -1, ty = -1;
    bool got = false;
    for (int i = 0; i < 3 && !got; i++) got = nexGetExpr("tch0", &tx) && nexGetExpr("tch1", &ty);
    snprintf(d, sizeof(d), got ? "tch0 = %ld, tch1 = %ld (do not touch the screen)" : "no answer from the display", (long)tx, (long)ty);
    emc::tReport(stPrint, st, got && tx == 0 && ty == 0, "END hold: finger position readable (tch0/tch1)", d);
  }
  // 11. 2.3: saved settings checksum
  {
    int sc = settingsCheck();
    snprintf(d, sizeof(d), sc == 0 ? "checksum OK" : sc == 1 ? "not sealed yet" : "checksum WRONG");
    emc::tReport(stPrint, st, sc == 0, "saved settings checksum", d);
  }
  // 12. 2.3: outputs read back (pump PWM duty, fluid, MOSFET1 gate) - only meaningful with the pumps off
  if (therapyMode == MODE_STOPPED && !primeOn) {
    bool ok2 = verifySafeOutputs("selftest");
    emc::tReport(stPrint, st, ok2, "outputs in the safe state (therapy stopped)", ok2 ? "pump OFF, fluid OFF, MOTOR2 LOW" : "forced safe");
  }

  Serial.printf("==== SELF-TEST RESULT: %d passed, %d failed ====\n", st.pass, st.fail);
}

void runTestCommand(const char* cmd) {
  if (!strcmp(cmd, "help") || !strcmp(cmd, "?")) {
    Serial.println("commands: diag | clr | clrresets | log | plog | clrlog | selftest | cpu [80|160|240] | page <n> |");
    Serial.println("          rest | reboot | noack <s> | deaf <s> | hang <ctrl|count|rx|tx|ui|batt|buzz|diag|sup>");
    Serial.println("          hang rx|tx|ui|batt|diag: task restarted on its own, therapy keeps running (2.2)");
#if EMC_INJECT
    Serial.println("          inj sine <Hz> <mV> | inj spike | inj jump | inj rise | inj off | touch <page> <comp> [ev] | garbage [n]");
    Serial.println("          stress <minutes> | stress off   (display faults while a therapy runs; PASS = therapy never stopped)");
    Serial.println("          adc            (pressure IO5 + battery IO15: raw, mV, mmHg, V - pin and filter check)");
    Serial.println("          timing | dump  (timing records | everything stored, as the EMC build prints it)");
    Serial.println("          load 0|1|2     (test load: 0 off, 1 all loads, 2 = 30 s ON/OFF cycle with maximum load)");
    Serial.println("          buzz <ms>      (buzzer on for <ms>, 1..5000: driver check)");
    Serial.println("          status         (which alarms / faults are active, and which one sounds)");
#endif
  } else if (!strncmp(cmd, "noack ", 6) || !strncmp(cmd, "deaf ", 5)) {
    bool noack = (cmd[0] == 'n');
    long s = atol(cmd + (noack ? 6 : 5));
    if (s < 1 || s > 600) { Serial.println("[TEST] seconds must be 1..600"); return; }
    uint32_t until = millis() + (uint32_t)s * 1000u;
    if (until == 0) until = 1;
    if (noack) testNoAckUntil = until; else testDeafUntil = until;
    Serial.printf("[TEST] %s for %ld s\n", noack ? "not answering display heartbeats" : "ignoring all display data", s);
  } else if (!strcmp(cmd, "diag")) {
    printDiagReport();
  } else if (!strcmp(cmd, "clr")) {
    portENTER_CRITICAL(&diagMux); memset(&diag, 0, sizeof(diag)); portEXIT_CRITICAL(&diagMux);
    nexParser.badBytes = 0;
    Serial.println("[TEST] counters cleared");
  } else if (!strcmp(cmd, "clrresets")) {
    uint16_t zero = 0;
    eepromLock();
    EEPROM.put(EEPROM_ADDR_ABN_RESETS, zero);
    EEPROM.write(EEPROM_ADDR_LAST_RESET, 0);
    EEPROM.write(EEPROM_ADDR_LAST_HUNG_TASK, 0xFF);
    eepromCommit();
    eepromUnlock();
    Serial.println("[TEST] reset counters cleared");
  } else if (!strcmp(cmd, "log")) {
    printEventLog();
#if EMC_PERSIST_LOG
  } else if (!strcmp(cmd, "plog")) {               // 2.3: the copy saved in flash
    persistDumpPrevious();
#endif
  } else if (!strcmp(cmd, "clrlog")) {
    portENTER_CRITICAL(&evMux);
    evLog.clear();
    portEXIT_CRITICAL(&evMux);
    Serial.println("[TEST] event log cleared");
  } else if (!strcmp(cmd, "selftest")) {
    runSelfTest();
  } else if (!strncmp(cmd, "cpu", 3)) {
    long m = atol(cmd + 3);
    if (m == 80 || m == 160 || m == 240) {
      setCpuFrequencyMhz((uint32_t)m);
      Serial.printf("[TEST] CPU set to %lu MHz (until the next reset)\n", (unsigned long)getCpuFrequencyMhz());
    } else {
      Serial.printf("[TEST] CPU %lu MHz, APB %lu Hz\n", (unsigned long)getCpuFrequencyMhz(), (unsigned long)getApbFrequency());
    }
  } else if (!strncmp(cmd, "page ", 5)) {
    char c2[16];
    snprintf(c2, sizeof(c2), "page %d", atoi(cmd + 5));
    sendNextionCommand(c2);
  } else if (!strcmp(cmd, "rest")) {
    Serial.println("[TEST] restarting the display (the page you are on must come back)");
    lastRestCmdMs = millis();
    sendNextionCommand("");
    sendNextionCommand("rest");
  } else if (!strcmp(cmd, "reboot")) {
    controlledRestart(CAUSE_TEST_REBOOT, 0xFF, "test command 'reboot'");
  } else if (!strncmp(cmd, "hang ", 5)) {
    static const char* const names[] = { "ctrl", "count", "rx", "tx", "ui", "batt", "buzz", "diag", "sup" };
    for (int i = 0; i <= WD_SUPERVISOR; i++) {
      if (!strcmp(cmd + 5, names[i])) {
        if (i < WD_COUNT && WD_SOFT[i])
          Serial.printf("[TEST] simulating a hang of %s - expect: task restarted on its own, therapy keeps running\n", wdName((uint8_t)i));
        else
          Serial.printf("[TEST] simulating a hang of %s - expect a watchdog restart (warm, therapy resumes)\n", wdName((uint8_t)i));
        testHang = i;
        return;
      }
    }
    Serial.println("[TEST] unknown task name");
#if EMC_INJECT
  } else if (!strncmp(cmd, "inj ", 4)) {
    const char* a = cmd + 4;
    if (!strncmp(a, "sine", 4)) {
      float hz = 0, mvA = 0;
      if (sscanf(a + 4, "%f %f", &hz, &mvA) != 2 || hz <= 0 || hz > 1900 || mvA < 0 || mvA > 1500) {
        Serial.println("[INJ] inj sine <Hz 1..1900> <mV 0..1500>"); return;
      }
      injSineHz = hz; injSineMv = mvA;
      Serial.printf("[INJ] %.0f mV sine at %.0f Hz added to the sensor signal: watch 'vac' stay steady\n", mvA, hz);
    } else if (!strcmp(a, "spike")) {
      injSpikeUntil = millis() + 2000;
      Serial.println("[INJ] rail spikes (~8 per 100 ms) for 2 s: 'vac' must not move, no alarm");
    } else if (!strcmp(a, "jump")) {
      injJumpUntil = millis() + 60;
      Serial.println("[INJ] 60 ms jump of ~100 mmHg: with the pump OFF (hold=1) 'jumpHold' counts up, pump does not react");
    } else if (!strcmp(a, "rise")) {
      injOffsetMv = -250;
      Serial.println("[INJ] +32 mmHg offset held: once the pump is OFF (target reached), a technical alarm follows after ~12 s. 'inj off' ends it");
    } else if (!strcmp(a, "off")) {
      injOffsetMv = 0; injSineHz = 0; injSineMv = 0; injSpikeUntil = 0; injJumpUntil = 0;
      Serial.println("[INJ] all injections off");
    } else {
      Serial.println("[INJ] inj sine <Hz> <mV> | spike | jump | rise | off");
    }
  } else if (!strncmp(cmd, "touch ", 6)) {
    int pg = -1, comp = -1, ev = 1;
    if (sscanf(cmd + 6, "%d %d %d", &pg, &comp, &ev) < 2 || pg < 0 || pg > 255 || comp < 0 || comp > 255) {
      Serial.println("[INJ] touch <page> <component> [0|1]"); return;
    }
    TouchEvt e = { (uint8_t)pg, (uint8_t)comp, (uint8_t)(ev ? 1 : 0) };
    if (xQueueSend(touchQueue, &e, 0) != pdPASS) Serial.println("[INJ] touch queue full");
    else Serial.printf("[INJ] simulated touch page %d comp %d %s\n", pg, comp, ev ? "press" : "release");
  } else if (!strncmp(cmd, "stress", 6)) {
    stressCommand(cmd + 6);
  } else if (!strcmp(cmd, "timing")) {
    printTimingReport();
  } else if (!strcmp(cmd, "dump")) {
    printDumpAll();
  } else if (!strncmp(cmd, "load ", 5)) {
    CtrlCmd c; memset(&c, 0, sizeof(c)); c.type = CMD_TEST_PROFILE; c.a[0] = (uint32_t)atoi(cmd + 5);
    sendCtrl(c);
    Serial.printf("[TEST] load profile %d\n", atoi(cmd + 5));
  } else if (!strcmp(cmd, "adc")) {                // 2.3: ADC pin mapping and filtering check
    float mv = 0;
    int nv = 0;
    static emc::PressureRing rc;
    portENTER_CRITICAL(&ringMux); rc = pRing; portEXIT_CRITICAL(&ringMux);
    bool ok = emc::ringReading(rc, SAMPLER_MIN_VALID_PCT, SAMPLER_TRIM_PCT, &mv, &nv);
#if ESP_ARDUINO_VERSION_MAJOR < 3
    int raw = adc1_get_raw(SENSOR_ADC_CH);
#else
    int raw = analogRead(SENSOR_PIN);
#endif
    Serial.printf("[ADC] pressure IO%d (ADC1 ch %d): single raw %d, 100 ms window %.1f mV (%s, %d/100 blocks valid)\n",
                  SENSOR_PIN, SENSOR_PIN - 1, raw, mv, ok ? "valid" : "NOT valid", nv);
    Serial.printf("[ADC] atmosphere %.0f mV -> vacuum filtered %.1f mmHg, unfiltered %.1f mmHg, sampler %lu samples/s\n",
                  vAtmMv, vac, instVac, (unsigned long)samplerRate);
    Serial.printf("[ADC] ADC samples below 40 mV: %lu, above 3250 mV: %lu\n",
                  (unsigned long)diag.adcLowSamples, (unsigned long)diag.adcHighSamples);
    // 3.0: the values the battery task has measured (no extra burst: that would
    // steal a burst from the battery task)
    float sum = battLastRaw * 8.0f;
    float pin = battRawToV(sum / 8.0f) / ((R1 + R2) / R2);
    Serial.printf("[ADC] battery IO%d (ADC2 ch %d): last reading raw %.0f (pin %.3f V, ~%.2f V), filtered raw %.0f (~%.2f V), %d %%\n",
                  BATT_ADC_PIN, BATT_ADC_PIN - 11, sum / 8.0f, pin, battRawToV(sum / 8.0f),
                  (float)battFilteredAdc, (float)battVoltage, (int)battLevel);
    Serial.printf("[ADC] thresholds raw: low %.0f, recover %.0f, full %.0f; battery %s; charger IO16 raw %u -> %s\n",
                  BAT_ADC_LOW, BAT_ADC_RECOVER, BAT_ADC_FULL, battLowWarn ? "LOW" : "ok",
                  (unsigned)chargeRaw, battCharging ? "charging" : "not charging");
  } else if (!strncmp(cmd, "buzz", 4)) {           // 2.3: buzzer driver check
    long ms = atol(cmd + 4);
    if (ms < 1 || ms > 5000) { Serial.println("[TEST] buzz <ms 1..5000>"); return; }
    uint32_t until = millis() + (uint32_t)ms;
    testBuzzUntil = until ? until : 1;
    Serial.printf("[TEST] buzzer on for %ld ms\n", ms);
  } else if (!strcmp(cmd, "status")) {             // 2.3: which alarm is active, which sounds
    Serial.printf("[STATUS] therapy mode %u, pump %s, vac %.1f / set %.0f mmHg, pressure %s for %lu s\n",
                  (unsigned)therapyMode, motorflag == 1 ? "controlled" : "off", vac, setpoint,
                  pressureOk ? "on target" : "OFF target",
                  (unsigned long)((motorflag == 1 && !pressureOk) ? (millis() - badSince) / 1000 : 0));
    Serial.printf("[STATUS] BUZZER alarm (pressure 60 s): %s%s\n", buzzeron == 1 ? "ON" : "off",
                  (buzzeron == 1 && buzzerSilenced) ? " (muted)" : "");
    Serial.printf("[STATUS] silent faults: sensor %d, display link lost %d, settings %d, plausibility %d, "
                  "battery low %d / critical %d, resume blocked %d\n",
                  (int)sensorFault, (int)displayLostAlarm, (int)paramFault, (int)plausAlarm,
                  (int)battLowWarn, (int)battCritical, (int)resumeBlockedAlarm);
  } else if (!strncmp(cmd, "garbage", 7)) {
    int n = atoi(cmd + 7);
    if (n <= 0 || n > 100000) n = 2000;
    injGarbage = n;
    Serial.printf("[INJ] %d random bytes fed into the display parser: link must stay UP, touches still work\n", n);
#endif
  } else {
    Serial.println("[TEST] unknown command, type help");
  }
}

void pollTestCommands() {
  static char line[40];
  static uint8_t n = 0;
  while (Serial.available() > 0) {
    char ch = (char)Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') {
      line[n] = 0;
      if (n > 0) runTestCommand(line);
      n = 0;
    } else if (n < sizeof(line) - 1) {
      line[n++] = ch;
    }
  }
}
#endif

#if EMC_INJECT
// =====================================================================
// 2.2: "stress <minutes>" - display fault soak test for the bench.
//   Start a therapy first (e.g. PRESVAA 125 on the test jar). Every 20 s
//   one display fault is made, in this order, again and again:
//     1. 3000 random bytes into the display parser (ESD / burst on the cable)
//     2. ignore the display for 6 s   -> link lost, recovery, resync
//     3. phantom END press (no finger) -> must NOT stop the therapy
//     4. restart the display ("rest") -> therapy page comes back
//     5. do not answer heartbeats 12 s -> "CONTROLLER NOT RESPONDING", then back
//     6. pressure spikes on the sensor signal for 2 s
//   PASS = the therapy ran the whole time.
// =====================================================================
volatile bool     stressOn = false;
uint32_t          stressEndMs = 0, stressNextMs = 0, stressStartMs = 0;
uint8_t           stressStep = 0, stressMode = MODE_STOPPED;
bool              stressStopped = false;
uint32_t          stressLinkLoss0 = 0, stressBoots0 = 0, stressRestores0 = 0;

void stressCommand(const char* a) {
  while (*a == ' ') a++;
  if (!strcmp(a, "off")) { stressOn = false; Serial.println("[STRESS] stopped by command"); return; }
  long m = atol(a);
  if (m < 1 || m > 600) { Serial.println("[STRESS] stress <minutes 1..600> | stress off"); return; }
  if (therapyMode == MODE_STOPPED) { Serial.println("[STRESS] start a therapy first (e.g. PRESVAA 125 or 'emc 1')"); return; }
  uint32_t now = millis();
  stressStartMs = now; stressEndMs = now + (uint32_t)m * 60000u; stressNextMs = now + 5000;
  stressStep = 0; stressMode = therapyMode; stressStopped = false;
  stressLinkLoss0 = diag.nexLinkLosses; stressBoots0 = diag.nexDisplayBoots; stressRestores0 = diag.nexResyncs;
  diag.epMaxDevMmHg = 0;
  stressOn = true;
  Serial.printf("[STRESS] %ld min of display faults, one every 20 s. Do not touch the device.\n", m);
}

static void stressPhantomEnd() {
  for (size_t i = 0; i < sizeof(TOUCH_MAP) / sizeof(TOUCH_MAP[0]); i++) {
    if (TOUCH_MAP[i].page == nexPage && TOUCH_MAP[i].fn == uiEndTherapy) {
      TouchEvt e = { TOUCH_MAP[i].page, TOUCH_MAP[i].comp, NEX_EV_PRESS };
      xQueueSend(touchQueue, &e, 0);
      LOGLN("[STRESS] phantom END press (no finger): therapy must continue");
      return;
    }
  }
  LOGLN("[STRESS] phantom END press skipped (no END button on this page)");
}

void stressService() {
  if (!stressOn) return;
  uint32_t now = millis();
  if (therapyMode == MODE_STOPPED && !stressStopped) {
    stressStopped = true;
    Serial.println("[STRESS] !!! therapy STOPPED during the stress test");
  }
  if ((int32_t)(now - stressEndMs) >= 0) {
    stressOn = false;
    bool pass = !stressStopped && therapyMode == stressMode;
    Serial.printf("[STRESS] ==== RESULT: %s ==== %lu min, therapy %s, link losses %lu, display restarts %lu, "
                  "resyncs %lu, max deviation %.1f mmHg\n", pass ? "PASS" : "FAIL",
                  (unsigned long)((now - stressStartMs) / 60000), pass ? "ran the whole time" : "STOPPED",
                  (unsigned long)(diag.nexLinkLosses - stressLinkLoss0), (unsigned long)(diag.nexDisplayBoots - stressBoots0),
                  (unsigned long)(diag.nexResyncs - stressRestores0), diag.epMaxDevMmHg);
    injSpikeUntil = 0;
    return;
  }
  if ((int32_t)(now - stressNextMs) < 0) return;
  stressNextMs = now + 20000;
  switch (stressStep++ % 6) {
    case 0: injGarbage = 3000; Serial.println("[STRESS] 3000 random bytes into the display parser"); break;
    case 1: testDeafUntil = now + 6000; Serial.println("[STRESS] display ignored for 6 s (link lost + recovery)"); break;
    case 2: stressPhantomEnd(); break;
    case 3: lastRestCmdMs = now; sendNextionCommand(""); sendNextionCommand("rest");
            Serial.println("[STRESS] display restarted: the therapy page must come back"); break;
    case 4: testNoAckUntil = now + 12000; Serial.println("[STRESS] heartbeats not answered for 12 s"); break;
    default: injSpikeUntil = now + 2000; Serial.println("[STRESS] pressure spikes for 2 s"); break;
  }
}
#endif

// 2.3: free heap and task stacks are watched in EVERY build (every 5 s).
// Below the limit: one event in the log (not repeated).
void resourceMonitor() {
  static uint32_t last = 0;
  static bool heapLogged = false, stackLogged = false;
  uint32_t now = millis();
  if (now - last < 5000) return;
  last = now;
  if (!heapLogged && ESP.getMinFreeHeap() < HEAP_LOW_BYTES) {
    heapLogged = true;
    evAdd(emc::EV_RESOURCE_LOW, 1);
    LOGF("[DIAG] free heap low: %lu bytes\n", (unsigned long)ESP.getMinFreeHeap());
  }
  if (stackLogged) return;
  for (int i = 0; i < taskCount; i++) {
    unsigned hw = 0xFFFF;
    portENTER_CRITICAL(&taskMux);
    if (taskHandles[i]) hw = (unsigned)uxTaskGetStackHighWaterMark(taskHandles[i]);
    portEXIT_CRITICAL(&taskMux);
    if (hw < STACK_LOW_BYTES) {
      stackLogged = true;
      evAdd(emc::EV_RESOURCE_LOW, (uint8_t)(10 + i));
      LOGF("[DIAG] task %s stack low: %u bytes spare\n", taskNames[i], hw);
      break;
    }
  }
}

// Counters in a compact form (used for the saved log of the previous session)
void printCountersOf(const DiagCounters& d) {
  Serial.printf("2.4 timing: EMC test faults %lu, load cycles %lu, sampler overruns %lu (bursts %lu, longest gap %lu us), "
                "control deadlines missed %lu, PWM freq/duty deviations %lu/%lu, flash writes %lu (max %lu ms, %lu misses)\n",
                (unsigned long)d.faultSaves, 0ul, (unsigned long)d.sampOverruns,
                (unsigned long)d.sampBursts, (unsigned long)d.sampMaxGapUs, (unsigned long)d.ctrlDeadlineMisses,
                (unsigned long)d.pwmFreqDev, (unsigned long)d.pwmDutyDev, (unsigned long)d.flashWrites,
                (unsigned long)d.flashMaxMs, (unsigned long)d.flashCtrlMisses);
  Serial.print("2.4 task longest gaps (ms):");
  for (int i = 0; i < WD_COUNT; i++) Serial.printf(" %s=%lu/%lu", WD_NAMES[i], (unsigned long)d.taskMaxGapMs[i], (unsigned long)d.taskMisses[i]);
  Serial.println();
  Serial.printf("display: link losses %lu, recoveries %lu, display boots %lu (by itself %lu), resyncs %lu, pages restored %lu\n",
                (unsigned long)d.nexLinkLosses, (unsigned long)d.nexRecoveries, (unsigned long)d.nexDisplayBoots,
                (unsigned long)d.displaySelfRestarts, (unsigned long)d.nexResyncs, (unsigned long)d.pageRestores);
  Serial.printf("display UART: frames %lu, bad bytes %lu, UART errors %lu, error frames %lu, heartbeat gaps %lu / repeats %lu, short writes %lu\n",
                (unsigned long)d.nexFrames, (unsigned long)d.nexBadBytes, (unsigned long)d.nexUartErrors,
                (unsigned long)d.nexErrFrames, (unsigned long)d.hbGaps, (unsigned long)d.hbRepeats, (unsigned long)d.nexTxShort);
  Serial.printf("touch: duplicates %lu, refused in noise %lu; END asked %lu, cancelled %lu, held-stops %lu, locked %lu\n",
                (unsigned long)d.touchDuplicates, (unsigned long)d.touchNoisy, (unsigned long)d.endAsked,
                (unsigned long)d.endCancelled, (unsigned long)d.endHeldStops, (unsigned long)d.endLocked);
  Serial.printf("pressure: glitches %lu, faults %lu, jumps held %lu, rise alarms %lu, sampler stalls %lu / restarts %lu, ADC low %lu / high %lu\n",
                (unsigned long)d.sensorGlitches, (unsigned long)d.sensorFaults, (unsigned long)d.plausHolds,
                (unsigned long)d.plausRiseAlarms, (unsigned long)d.samplerStalls, (unsigned long)d.samplerRestarts,
                (unsigned long)d.adcLowSamples, (unsigned long)d.adcHighSamples);
  Serial.printf("essential performance: max deviation %.1f mmHg, time off target %lu ms; alarms %lu\n",
                d.epMaxDevMmHg, (unsigned long)d.epOutOfTolMs, (unsigned long)d.alarmEvents);
  Serial.printf("other: PWM re-inits %lu, battery invalid %lu, mute glitches %lu, MS glitches %lu, tasks restarted %lu, "
                "control step max %lu us / gap %lu ms, resume blocked %lu\n",
                (unsigned long)d.pwmReinits, (unsigned long)d.battInvalid, (unsigned long)d.muteGlitches,
                (unsigned long)d.msGlitches, (unsigned long)d.taskRecoveries, (unsigned long)d.ctrlMaxUs,
                (unsigned long)d.ctrlMaxGapMs, (unsigned long)d.resumeBlocked);
}

#if EMC_PERSIST_LOG
// 2.3: the event log lives in RTC memory and is lost when the power is
// switched off. In the lab builds the log and the counters are also saved to
// flash (NVS, key "leomedlog/last") at most once a minute, only if something
// changed. At the next boot they are printed on the debug UART: after the
// chamber test, connect the cable, switch on, read. No cable is needed
// during the test.
#define PERSIST_MAGIC 0x4C4D5032u                 // "LMP2"
struct PersistBlob {
  uint32_t         magic, version, bootCount, upMs;
  DiagCounters     d;
  emc::EventLog    log;
  uint32_t         crc;
};
static PersistBlob persistBuf;                    // static: ~720 bytes, not on a task stack

// 2.4: a flash write stalls both CPU cores for a few ms (cache off). It is
// started right AFTER a control step (most time to the next one), its duration
// is measured, and control deadlines missed during it are counted.
// 2.4: true = a flash write now cannot disturb the outputs: both pumps are
// off (therapy holding / stopped / pump pause). A flash write stalls both CPU
// cores for a few ms; with the pumps off there is nothing to regulate.
// 3.1: also allowed while a test load profile runs: there is no PID then, and
// the PWM and the pins hold their state during the write.
static bool flashQuietWindow() { return testProfile != 0 || (effort <= 0.0f && !fluidOutput && pumpDutyNow == MOTOR_PWM_OFF); }

volatile bool faultWatchReprime = false;         // 3.1: set after a flash write, see faultWatch()

bool persistSave() {
  uint32_t w0 = millis();
  while (millis() - ctrlLastStepMs > 5 && millis() - w0 < 60) vTaskDelay(1);
  if (!flashQuietWindow()) return false;          // 3.0: tell the caller, it tries again soon
  uint32_t miss0 = diag.ctrlDeadlineMisses;
  uint32_t t0 = millis();
  persistBuf.magic = PERSIST_MAGIC;
  persistBuf.version = 31;                        // 3.1: shown as "fw 31" in the saved log
  persistBuf.bootCount = rtcDiag.bootCount;
  persistBuf.upMs = millis();
  diagSnapshot(&persistBuf.d);                     // 2.4: consistent copy
  portENTER_CRITICAL(&evMux);
  persistBuf.log = evLog;
  portEXIT_CRITICAL(&evMux);
  persistBuf.crc = emc::fnv1a(&persistBuf, (uint32_t)offsetof(PersistBlob, crc));
  Preferences pr;
  if (pr.begin("leomedlog", false)) {
    // 2.5: two slots. At the FIRST save after a boot the old "last" (the
    // session before this boot, e.g. before a power cut) is copied to "prev",
    // so a power cycle no longer overwrites the evidence.
    static bool rolled = false;
    if (!rolled) {
      rolled = true;
      static PersistBlob old;
      if (pr.getBytes("last", &old, sizeof(old)) == sizeof(old)) pr.putBytes("prev", &old, sizeof(old));
    }
    pr.putBytes("last", &persistBuf, sizeof(persistBuf));
    pr.end();
  }
  uint32_t ms = millis() - t0;
  DIAG_INC(flashWrites);
  if (ms > diag.flashMaxMs) diag.flashMaxMs = ms;
  vTaskDelay(pdMS_TO_TICKS(CTRL_DEADLINE_MS));    // let the next control step happen, then compare
  uint32_t missed = diag.ctrlDeadlineMisses - miss0;
  diag.flashCtrlMisses += missed;
  if (missed || ms > FLASH_SLOW_MS) evAdd(emc::EV_FLASH_SLOW, (uint8_t)(ms > 255 ? 255 : ms));
  faultWatchReprime = true;                       // 3.1: delays caused by this write are not a new fault
  return true;
}

// 2.5: prints both flash slots ("prev" = session before the last boot that
// saved, "last" = latest save). BENCH: at boot and with "plog".
static void persistDumpSlot(const char* key) {
  Preferences pr;
  size_t n = 0;
  if (pr.begin("leomedlog", true)) { n = pr.getBytes(key, &persistBuf, sizeof(persistBuf)); pr.end(); }
  if (n != sizeof(persistBuf) || persistBuf.magic != PERSIST_MAGIC ||
      persistBuf.crc != emc::fnv1a(&persistBuf, (uint32_t)offsetof(PersistBlob, crc))) {
    Serial.printf("[LOG] slot '%s': no valid saved log\n", key);
    return;
  }
  Serial.printf("==== SAVED LOG '%s' (flash): fw %lu, boot %lu, saved %lu s after that boot ====\n", key,
                (unsigned long)persistBuf.version, (unsigned long)persistBuf.bootCount, (unsigned long)(persistBuf.upMs / 1000));
  printCountersOf(persistBuf.d);
  printEventLogOf(persistBuf.log);
  Serial.println("==== END OF SAVED LOG ====");
}

void persistDumpPrevious() {
  persistDumpSlot("prev");
  persistDumpSlot("last");
}
#endif


// 2.5: (replaces the EMC-test fault watch of 2.4) any NEW fault requests an
// early flash save (within ~2 s, in a pumps-off window). The faults are
// already in the event log; this only makes sure the log reaches flash.
static void faultWatch() {
  static uint32_t last = 0, c[9];
  static bool primed = false;
  uint32_t now = millis();
  if (now - last < 100) return;
  last = now;
  uint32_t v[9] = { diag.sensorFaults, diag.nexLinkLosses, diag.plausRiseAlarms, diag.sampBursts,
                    diag.ctrlDeadlineMisses, diag.pwmReinits, diag.taskRecoveries, diag.alarmEvents,
                    diag.fastSafetyTrips };      // 3.1
  if (faultWatchReprime) { faultWatchReprime = false; primed = false; }   // 3.1
  if (!primed) { memcpy(c, v, sizeof(c)); primed = true; return; }
  if (memcmp(c, v, sizeof(c)) != 0) { memcpy(c, v, sizeof(c)); persistUrgent = true; DIAG_INC(faultSaves); }
}

// 3.0: timing report (BENCH "timing", both builds "dump")
void printTimingReport() {             // 2.4: timing records
    Serial.printf("[TIMING] sampler: overruns %lu, ~missed samples %lu, longest gap %lu us, repeated-overrun bursts %lu\n",
                  (unsigned long)diag.sampOverruns, (unsigned long)diag.sampMissed, (unsigned long)diag.sampMaxGapUs,
                  (unsigned long)diag.sampBursts);
    Serial.printf("[TIMING] control: missed deadlines (> %d ms) %lu, longest gap %lu ms, longest step %lu us\n",
                  CTRL_DEADLINE_MS, (unsigned long)diag.ctrlDeadlineMisses, (unsigned long)diag.ctrlMaxGapMs,
                  (unsigned long)diag.ctrlMaxUs);
    for (int i = 0; i < WD_COUNT; i++)
      Serial.printf("[TIMING] task %-11s longest gap %5lu ms (limit %4lu), late %lu\n", WD_NAMES[i],
                    (unsigned long)diag.taskMaxGapMs[i], (unsigned long)WD_DEADLINE_MS[i], (unsigned long)diag.taskMisses[i]);
    Serial.printf("[TIMING] PWM: frequency deviations %lu (max %lu Hz), duty deviations %lu, re-inits %lu\n",
                  (unsigned long)diag.pwmFreqDev, (unsigned long)diag.pwmMaxFreqErrHz, (unsigned long)diag.pwmDutyDev,
                  (unsigned long)diag.pwmReinits);
    Serial.printf("[TIMING] flash writes %lu, longest %lu ms, control deadlines missed during them %lu; parser incomplete %lu\n",
                  (unsigned long)diag.flashWrites, (unsigned long)diag.flashMaxMs, (unsigned long)diag.flashCtrlMisses,
                  (unsigned long)diag.parserIncomplete);
    Serial.printf("[TIMING] faults that triggered an early log save %lu\n", (unsigned long)diag.faultSaves);
  Serial.printf("[TIMING] fast safety trips %lu (fast vacuum %.1f mmHg), battery-low stops %lu, test profile %u\n",
                (unsigned long)diag.fastSafetyTrips, (float)fastVac, (unsigned long)diag.battLowStops, (unsigned)testProfile);
}

// 3.0: everything that is stored, printed once ("dump" in both builds)
void printDumpAll() {
  Serial.printf("\n==== LEO MED fw %s (%s) - DUMP at %lu s, boot %lu, reset %s ====\n", FW_VERSION, FW_PROFILE_NAME,
                (unsigned long)(millis() / 1000), (unsigned long)rtcDiag.bootCount, resetReasonName(bootReset));
  printDiagReport();
  printTimingReport();
  printEventLog();
#if EMC_PERSIST_LOG
  persistDumpPrevious();
#endif
  Serial.println("==== END OF DUMP ====");
}

#if !EMC_TEST_COMMANDS
// 3.0 (EMC build): the ONLY serial input. "dump" prints all stored data once;
// "load 0|1|2" selects a test load profile and prints nothing. Anything else
// is ignored silently. Nothing is ever sent without "dump".
void pollDumpCommand() {
  static char line[16];
  static uint8_t n = 0;
  while (Serial.available() > 0) {
    char ch = (char)Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') {
      line[n] = 0;
      if (!strcmp(line, "dump")) printDumpAll();
      else if (!strncmp(line, "load ", 5) && line[5] >= '0' && line[5] <= '2' && line[6] == 0) {
        CtrlCmd c; memset(&c, 0, sizeof(c)); c.type = CMD_TEST_PROFILE; c.a[0] = (uint32_t)(line[5] - '0');
        sendCtrl(c);
      }
      n = 0;
    } else if (n < sizeof(line) - 1) {
      line[n++] = ch;
    } else {
      n = 0;                                      // too long: noise, start again
    }
  }
}
#endif

void diagTask(void* pv) {
  wdRegister(WD_DIAG);
  uint32_t lastRate = 0, lastSamples = 0;
  for (;;) {
    wdCheckIn(WD_DIAG);
    testHangPoint(WD_DIAG);
    uint32_t now = millis();
    if (now - lastRate >= 1000) {                 // sampler rate, samples per second
      uint32_t sNow;
      portENTER_CRITICAL(&ringMux); sNow = pRing.samples; portEXIT_CRITICAL(&ringMux);
      if (lastRate) samplerRate = (uint32_t)((uint64_t)(sNow - lastSamples) * 1000u / (now - lastRate));
      lastSamples = sNow; lastRate = now;
    }
#if EMC_TEST_COMMANDS
    pollTestCommands();
#else
    pollDumpCommand();                            // 3.0: EMC build: "dump" / "load" only
#endif
#if EMC_INJECT
    stressService();
#endif
    resourceMonitor();                            // 2.3: heap + stacks, every build
    faultWatch();                                 // 2.5
    if (persistSensorFault) {                     // 2.3: confirmed sensor faults counted in EEPROM
      persistSensorFault = false;
      eepromLock();
      eepromIncByte(EEPROM_ADDR_SENSOR_FAULTS);
      eepromCommit();
      eepromUnlock();
    }
#if EMC_PERSIST_LOG
    {
      static uint32_t lastPersist = 0, lastSig = 0;
      // 2.4: writes happen only in a quiet window (pumps off). The log is also
      // in RTC memory, so nothing is lost while a write waits for its window.
      // A pending write waits at most 5 min; in EMC modes 3/4 the pumps pause
      // regularly (250/200 mmHg hysteresis, load-cycle OFF phases).
      // 3.0 fix: lastPersist is updated only when the write really happened
      // (2.4/2.5 skipped a whole period when the quiet window closed meanwhile)
      if (persistUrgent && now - lastPersist >= 2000 && flashQuietWindow()) {   // new fault: within ~2 s
        if (persistSave()) { persistUrgent = false; lastPersist = now; lastSig = 0; }
      }
      if (now - lastPersist >= PERSIST_PERIOD_MS && flashQuietWindow()) {
        uint32_t sig = emc::fnv1a((const void*)&diag, sizeof(diag)) ^ evLog.total;
        if (sig == lastSig) lastPersist = now;
        else if (persistSave()) { lastSig = sig; lastPersist = now; }
      }
    }
#endif
    vTaskDelay(pdMS_TO_TICKS(50));
  }
}

// =====================================================================
//  18. SETUP / LOOP
// =====================================================================

void setup() {
  // ---- 1. outputs to the safe state before anything else ----
  pinMode(MOTOR_PIN, OUTPUT);   digitalWrite(MOTOR_PIN, HIGH);    // pump PWM input is inverted: HIGH = off
  pinMode(FLUID_PIN, OUTPUT);   digitalWrite(FLUID_PIN, LOW);
  pinMode(MOTOR2_PIN, OUTPUT);  digitalWrite(MOTOR2_PIN, LOW);
  pinMode(BUZZER_PIN, OUTPUT);  digitalWrite(BUZZER_PIN, LOW);
  pinMode(MUTE_PIN, INPUT_PULLUP);
  pinMode(MS_SWITCH_PIN, INPUT_PULLUP);
  pinMode(LEVEL_SHIFTER_EN, OUTPUT); digitalWrite(LEVEL_SHIFTER_EN, LOW);

  // 2.1: lower CPU clock = weaker clock harmonics in the radiated emission scan
  setCpuFrequencyMhz(EMC_CPU_MHZ);
  Serial.begin(115200);                            // 3.0: both builds listen (EMC: transmits only after "dump")
  bootReadResetCause();
  SYSF("\n=== LEO MED NPWT controller  fw %s  (%s build, CPU %lu MHz) ===\n",
                FW_VERSION, FW_PROFILE_NAME, (unsigned long)getCpuFrequencyMhz());

  // 2.1: event log - kept over resets, cleared at power-on or if corrupted
  if (bootReset == ESP_RST_POWERON || !evLog.valid()) evLog.clear();
  evAdd(emc::EV_BOOT, (uint8_t)bootReset);
#if EMC_BOOT_DUMP
  // 2.3: what happened before (also after power-off). 2.4: in EMC_LAB only after a
  // POWER-ON reset (= after the chamber test, cable connected), never after an
  // ESD / watchdog reset inside the chamber.
  persistDumpPrevious();                           // 2.5: BENCH build only (EMC_BOOT_DUMP)
#endif

  // ---- 2. RTOS objects ----
  nextionCommandQueue = xQueueCreate(40, sizeof(NexCmd));
  touchQueue          = xQueueCreate(8, sizeof(TouchEvt));
  nexNumQueue         = xQueueCreate(1, sizeof(int32_t));
  ctrlQueue           = xQueueCreate(8, sizeof(CtrlCmd));
  nextionMutex        = xSemaphoreCreateMutex();
  eepromMutex         = xSemaphoreCreateMutex();
  if (!nextionCommandQueue || !touchQueue || !nexNumQueue || !ctrlQueue || !nextionMutex || !eepromMutex) {
    fatalRestart("RTOS objects");                 // was: while(1); -> now a logged restart
  }

  // ---- 3. EEPROM + reset log ----
  if (!EEPROM.begin(EEPROM_SIZE)) SYSLN("[BOOT] EEPROM.begin failed");
  {                                                // 2.3: settings checksum, BEFORE anything is written
    int sc = settingsCheck();
    if (sc == 2) {
      settingsBad = true;
      evAdd(emc::EV_SETTINGS_BAD, 1);
      SYSLN("[BOOT] saved settings FAILED their checksum: a therapy will NOT be resumed");
    } else if (sc == 1) {
      settingsSeal();
      EEPROM.commit();
      LOGF("[BOOT] settings checksum created (first start with 2.3)\n");
    }
  }
  bootLogResetToEeprom();

  esp_register_shutdown_handler(shutdownSafeOutputs);   // 2.4: outputs safe on every restart

  // ---- 4. watchdog ----
  setupTaskWatchdog();
  startTask(watchdogSupervisorTask, "WdSupervisor", 4096, 10, 1);

  // ---- 5. ADC + pump PWM ----
  analogReadResolution(12);
  // 2.5: battery ADC2 channel is set up in samplerStart() -> battAdcInit()
  pumpPwmInit();                                   // 2.1: PWM set up once, output = OFF
  motorOff();
  delay(5);                                        // a new LEDC duty is applied at the next 1 ms PWM period
  verifySafeOutputs("boot");                       // 2.3: read back: pump OFF, fluid OFF, MOTOR2 LOW
  touchGuard.reset();
  msDeb.reset(digitalRead(MS_SWITCH_PIN) == LOW);
  msPressed = msDeb.state;
  samplerStart();                                  // 2.1: 4 kHz pressure sampling from now on
  classifyBrownout();                              // 2.3: only after a brown-out reset (~200 ms).
                                                   // 2.5: moved after samplerStart (battery bursts come from the sampler)
  nexParser.begin(nexOnFrame, NULL);
  hbSeq.reset();
  pageMem.reset();
  wdBudget.reset();

  // ---- 6. display link ----
  digitalWrite(LEVEL_SHIFTER_EN, HIGH);
  delay(100);
  nexUartBegin();
  applyDriveStrength();
  nexLastRxMs = millis();
  startWdTask(WD_NEX_RX, nextionRxTask, "NexRx", 4096, 6, 0);   // answers heartbeats from now on

  sendNextionCommand("");                          // FF FF FF: end any half-received command
  sendNextionCommand("bkcmd=2");                   // display reports errors only (its default)
  if (coldStart) {
    sendNextionCommand("page 0");                  // same as the old nexInit()
    delay(500);
  }
  savedBrightness = EEPROM.read(EEPROM_ADDR_BRIGHTNESS);
  if (savedBrightness < 20 || savedBrightness > 100) {
    savedBrightness = 75;
    performEepromUpdate(EEPROM_ADDR_BRIGHTNESS, savedBrightness);
    eepromCommit();
  }
  char dimsCommand[16];
  // dims= is stored in the display's flash: only on a cold start; a warm restart uses dim=
  snprintf(dimsCommand, sizeof(dimsCommand), coldStart ? "dims=%d" : "dim=%d", savedBrightness);
  sendNextionCommand(dimsCommand);
  if (coldStart) delay(1500);

  // ---- 7. (2.5: EMC test-mode selection removed) ----

  // 3.0: remember a running test profile BEFORE the therapy restore (which clears it)
  uint8_t resumeProfile = (bootReset != ESP_RST_POWERON && rtcDiag.emcMode >= 1 && rtcDiag.emcMode <= 2) ? rtcDiag.emcMode : 0;

  // ---- 8. restore the therapy ----
  int savedMode = EEPROM.read(EEPROM_ADDR_MASTER_MODE);
  bool warm = (savedMode >= MODE_PRESVAA && savedMode <= MODE_PRESVAAI) && warmValidFor((uint8_t)savedMode);
  LOGF("Found saved mode on startup: %d (%s)\n", savedMode,
                warm ? "warm restart: phase and remaining time restored" : "cold start");
  bool rtcAtmOk  = rtcWarm.magic == WARM_MAGIC && rtcWarm.crc == fnv1a(&rtcWarm, offsetof(WarmState, crc)) &&
                   rtcWarm.vAtmMv >= ATM_MV_MIN && rtcWarm.vAtmMv <= ATM_MV_MAX;
  if (warm && rtcAtmOk) {
    vAtmMv = rtcWarm.vAtmMv;
    LOGF("Using atmosphere from before the reset = %.0f mV\n", vAtmMv);
  } else {
    initAtmosphere(savedMode == MODE_STOPPED || savedMode > MODE_PRESVAAI);
  }
  delay(150);                                      // pressure window filled (100 ms)
  vac = 0;
  vacPrimed = false;
  readVacuum();
  // 3.0: the therapy ALWAYS comes back after a reset (the therapy must not
  // stop). The safety check still runs: outputs are forced safe, and a missing
  // pressure reading or an over-vacuum only keeps the pump OFF (the control
  // loop and the fast safety path do that) - it no longer cancels the therapy.
  // Only CORRUPTED SETTINGS stop the resume (the set values are unknown).
  {
    bool wantsResume = savedMode >= MODE_PRESVAA && savedMode <= MODE_PRESVAAI;
    uint8_t why = wantsResume ? resumeSafetyCheck() : RESUME_OK;
    if (why == RESUME_SETTINGS) {
      DIAG_INC(resumeBlocked);
      evAdd(emc::EV_RESUME_BLOCKED, why);
      SYSF("[BOOT] therapy NOT resumed: %s\n", resumeReasonName(why));
      paramInvalidAtBoot("(checksum)");            // mode cleared, technical flag
    } else {
      if (why != RESUME_OK) {                      // logged, but resumed: the pump waits for a valid reading
        evAdd(emc::EV_RESUME_BLOCKED, why);
        SYSF("[BOOT] resume note: %s (pump stays off until the reading is valid)\n", resumeReasonName(why));
      }
      restoreTherapyAtBoot((uint8_t)savedMode, warm);
    }
  }

  // ---- 9. tasks ----
  startWdTask(WD_NEX_TX,    nextionSenderTask,  "NexSender",   3072, 4, 0);
  startWdTask(WD_NEX_UI,    nextionUiTask,      "NexUi",       4096, 5, 0);
  startWdTask(WD_CONTROL,   mainControlTask,    "MainControl", 6144, 2, 1);
  startWdTask(WD_COUNTDOWN, countdownTask,      "Countdown",   3072, 4, 1);
  startWdTask(WD_BATTERY,   batteryMonitorTask, "BatteryMon",  3072, 1, 0);
  startWdTask(WD_BUZZER,    buzzerAndMuteTask,  "BuzzerMute",  3072, 1, 1);
  startWdTask(WD_DIAG,      diagTask,           "Diag",        6144, 1, 0);   // 6 KB for "selftest"
  systemReady = true;
  // 2.2: reset while the user was on a menu / info page (therapy stopped):
  // show that page again. A plain power-on keeps the normal splash -> menu.
  if (bootReset != ESP_RST_POWERON && therapyMode == MODE_STOPPED &&
      emc::PageMemory::usable(rtcDiag.uiPage, PAGE_BOOT, PAGE_KEYBOARD, PAGE_MAX) && !isRunPage(rtcDiag.uiPage)) {
    pageMem.page = rtcDiag.uiPage;
    char pc[12];
    snprintf(pc, sizeof(pc), "page %u", (unsigned)rtcDiag.uiPage);
    sendNextionCommand(pc);
    DIAG_INC(pageRestores);
    evAdd(emc::EV_PAGE_RESTORED, rtcDiag.uiPage);
    LOGF("[BOOT] page %u shown again (user was on it before the reset)\n", (unsigned)rtcDiag.uiPage);
  }
  // 3.0: a test load profile that was running before an ESD / watchdog reset continues
  if (resumeProfile) {
    CtrlCmd c; memset(&c, 0, sizeof(c)); c.type = CMD_TEST_PROFILE; c.a[0] = resumeProfile;
    sendCtrl(c);
  } else if (rtcDiag.emcMode) {
    rtcDiag.emcMode = 0; rtcDiagSeal();
  }
  LOGLN("[BOOT] ready");
}

void loop() { vTaskDelete(NULL); }
