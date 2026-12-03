// Copyright (c) 2020 Mitch Bradley
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

#include "Settings.h"
#include "ProcessSettings.h"
#include "Parameters.h"  // global_named_params

#define CRASH_TEST

#include "Machine/MachineConfig.h"
#include "Configuration/RuntimeSetting.h"
#include "Configuration/AfterParse.h"
#include "Configuration/Validator.h"
#include "Driver/watchdog.h"  // feed_watchdog()
#include "Machine/Axes.h"
#include "Regexpr.h"
#include "WebUI/Authentication.h"
#include "Report.h"
#include "MotionControl.h"
#include "System.h"
#include "Limit.h"                // homingAxes
#include "SettingsDefinitions.h"  // build_info
#include "Protocol.h"             // LINE_BUFFER_SIZE
#include "Driver/heap.h"          // platform_max_free_block()
#include "UartChannel.h"          // UartChannel
#include "FileStream.h"           // FileStream()
#include "StartupLog.h"           // startupLog
#include "Driver/gpio_dump.h"     // gpio_dump()
#include "Driver/backtrace.h"     // backtrace_get(), etc.
#include "FileCommands.h"         // make_file_commands()
#include "Job.h"                  // Job::active()

#include "FluidPath.h"
#include "HashFS.h"
#include "string_util.h"
#ifdef HEAPDIFF
#    include "HeapDiff.h"
#endif

#include <cstdlib>  // std::abs
#include <cerrno>
#include <cstring>
#include <string_view>
#include <map>
#include <filesystem>

#include <Arduino.h>  // PIN_LED

#if defined(ESP32) || defined(CONFIG_IDF_TARGET_ESP32S3)
#    include "driver/gpio.h"  // gpio_set_pull_mode() for the bit-bang I2C scan
#endif

#if MAX_N_I2C
#    include "Driver/fluidnc_i2c.h"  // i2c_write(), i2c_master_init()
#    include "Machine/I2CBus.h"
#endif

// WG Readable and writable as guest
// WU Readable and writable as user and admin
// WA Readable as user and admin, writable as admin

static Error switchInchMM(const char* value, AuthenticationLevel auth_level, Channel& out);
static Error report_init_message_cmd(const char* value, AuthenticationLevel auth_level, Channel& out);

#ifdef ENABLE_AUTHENTICATION
// If authentication is disabled, auth_level will be LEVEL_ADMIN
static bool auth_failed(Word* w, std::string_view value, AuthenticationLevel auth_level) {
    permissions_t permissions = w->getPermissions();
    switch (auth_level) {
        case AuthenticationLevel::LEVEL_ADMIN:  // Admin can do anything
            return false;                       // Nothing is an Admin auth fail
        case AuthenticationLevel::LEVEL_GUEST:  // Guest can only access open settings
            return permissions != WG;           // Anything other than RG is Guest auth fail
        case AuthenticationLevel::LEVEL_USER:   // User is complicated...
            if (value.empty()) {                // User can read anything
                return false;                   // No read is a User auth fail
            }
            return permissions == WA;  // User cannot write WA
        default:
            return true;
    }
}
#else
static bool auth_failed(Word* w, std::string_view value, AuthenticationLevel auth_level) {
    return false;
}
#endif

// Replace GRBL realtime characters with the corresponding URI-style
// escape sequence.
static std::string uriEncodeGrblCharacters(const char* clear) {
    std::string escaped;
    char        c;
    while ((c = *clear++) != '\0') {
        switch (c) {
            case '%':  // The escape character itself
                escaped += "%25";
                break;
            case '!':  // Cmd::FeedHold
                escaped += "%21";
                break;
            case '?':  // Cmd::StatusReport
                escaped += "%3F";
                break;
            case '~':  // Cmd::CycleStart
                escaped += "%7E";
                break;
            default:
                escaped += c;
                break;
        }
    }
    return escaped;
}

// Replace URI-style escape sequences like %HH with the character
// corresponding to the hex number HH.  This works with any escaped
// characters, not only those that are special to Grbl
static std::string uriDecode(std::string_view s) {
    static std::string decoded;
    decoded.clear();
    char c;
    while (!s.empty()) {
        c = s.front();
        s.remove_prefix(1);
        if (c == '%') {
            if (s.length() < 2) {
                log_error("Bad % encoding - too short");
                goto done;
            }
            uint8_t esc;
            if (!string_util::from_hex(s.substr(0, 2), esc)) {
                log_error("Bad % encoding - not hex");
                goto done;
            }
            s.remove_prefix(2);
            c = (char)esc;
        }
        decoded += c;
    }
done:
    return decoded;
}

static void show_setting(const char* name, const char* value, const char* description, Channel& out) {
    LogStream s(out, "$");
    s << name << "=" << uriEncodeGrblCharacters(value);
    if (description) {
        s << "    ";
        s << description;
    }
}

void settings_restore(uint8_t restore_flag) {
    if (restore_flag & SettingsRestore::Wifi) {
        for (Setting* s : Setting::List) {
            if (s->getType() != WEBSET) {
                s->setDefault();
            }
        }
    }

    if (restore_flag & SettingsRestore::Defaults) {
        bool restore_startup = restore_flag & SettingsRestore::StartupLines;
        for (Setting* s : Setting::List) {
            if (!s->getDescription()) {
                const char* name = s->getName();
                if (restore_startup) {  // all settings get restored
                    s->setDefault();
                } else if ((strcmp(name, "Line0") != 0) && (strcmp(name, "Line1") != 0)) {  // non startup settings get restored
                    s->setDefault();
                }
            }
        }
        log_info("Settings reset done");
    }
    if (restore_flag & SettingsRestore::Parameters) {
        for (auto idx = CoordIndex::Begin; idx < CoordIndex::End; ++idx) {
            coords[idx]->setDefault();
        }
        coords[gc_state.modal.coord_select]->get(gc_state.coord_system);
        report_wco_counter = 0;  // force next report to include WCO
    }
    log_info("Position offsets reset done");
}

extern void make_settings();
extern void make_user_commands();

void settings_init() {
    // Initialize NVS - detects and recovers from corruption
    nvs.init();

    make_settings();
    make_file_commands();
}

static Error show_help(const char* value, AuthenticationLevel auth_level, Channel& out) {
    log_string(out, "HLP:$$ $+ $# $S $L $G $I $N $x=val $Nx=line $J=line $SLP $C $X $H $F $E=err ~ ! ? ctrl-x");
    return Error::Ok;
}

static Error report_gcode(const char* value, AuthenticationLevel auth_level, Channel& out) {
    report_gcode_modes(out);
    return Error::Ok;
}

static void show_settings(Channel& out, type_t type) {
    switchInchMM(NULL, AuthenticationLevel::LEVEL_ADMIN, out);  // Print Report/Inches

    for (Setting* s : Setting::List) {
        if (s->getType() == type && s->getGrblName()) {
            show_setting(s->getGrblName(), s->getCompatibleValue(), NULL, out);
        }
    }
}

static Error report_normal_settings(const char* value, AuthenticationLevel auth_level, Channel& out) {
    show_settings(out, GRBL);  // GRBL non-axis settings
    return Error::Ok;
}
static Error list_grbl_names(const char* value, AuthenticationLevel auth_level, Channel& out) {
    log_stream(out, "$13 => $Report/Inches");

    for (Setting* setting : Setting::List) {
        const char* gn = setting->getGrblName();
        if (gn) {
            log_stream(out, "$" << gn << " => $" << setting->getName());
        }
    }
    return Error::Ok;
}
static Error list_settings(const char* value, AuthenticationLevel auth_level, Channel& out) {
    for (Setting* s : Setting::List) {
        const char* displayValue = auth_failed(s, value, auth_level) ? "<Authentication required>" : s->getStringValue();
        if (s->getType() != PIN) {
            show_setting(s->getName(), displayValue, NULL, out);
        }
    }
    return Error::Ok;
}
static Error list_changed_settings(const char* value, AuthenticationLevel auth_level, Channel& out) {
    for (Setting* s : Setting::List) {
        const char* value = s->getStringValue();
        if (!auth_failed(s, value, auth_level) && strcmp(value, s->getDefaultString())) {
            if (s->getType() != PIN) {
                show_setting(s->getName(), value, NULL, out);
            }
        }
    }
    log_string(out, "(Passwords not shown)");
    return Error::Ok;
}
static Error list_commands(const char* value, AuthenticationLevel auth_level, Channel& out) {
    for (Command* cp : Command::List) {
        const char* name    = cp->getName();
        const char* oldName = cp->getGrblName();
        LogStream   s(out, "$");
        s << name;
        if (oldName) {
            s << " or $" << oldName;
        }
        const char* description = cp->getDescription();
        if (description) {
            s << " =" << description;
        }
    }
    return Error::Ok;
}
static Error toggle_check_mode(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (state_is(State::ConfigAlarm)) {
        return Error::ConfigurationInvalid;
    }

    // Perform reset when toggling off. Check g-code mode should only work when
    // idle and ready, regardless of alarm locks. This is mainly to keep things
    // simple and consistent.
    if (state_is(State::CheckMode)) {
        report_feedback_message(Message::Disabled);
        sys.set_abort(true);
        protocol_send_event(&rtResetEvent);
    } else {
        if (!state_is(State::Idle)) {
            return Error::IdleError;  // Requires no alarm mode.
        }
        set_state(State::CheckMode);
        report_feedback_message(Message::Enabled);
    }
    return Error::Ok;
}

static Error gcode_block_mode(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (state_is(State::ConfigAlarm)) {
        return Error::ConfigurationInvalid;
    }
    auto& singleBlockPin = config->_control->_singleBlockPin;
    bool  enable;
    if (*value == '\0') {
        enable = !singleBlockPin.get();  // No value given: toggle
    } else if (string_util::equal_ignore_case(value, "On")) {
        enable = true;
    } else if (string_util::equal_ignore_case(value, "Off")) {
        enable = false;
    } else {
        return Error::InvalidValue;
    }
    if (enable == singleBlockPin.get()) {
        return Error::Ok;  // Already in the requested state
    }
    // Drive the toggle through the same pin-event path that a real single_block_pin
    // and the WebUI/pendant button use. That runs InputPin::trigger() (and the Pn:
    // string recompute) on the protocol task regardless of which task this command
    // ran on, so gcode_block_mode() itself needs no protocol context: it is
    // registered as a ReportCommand and works from any channel in any state,
    // including mid-job. Enabling while a job runs just makes it pause at the next
    // line; $GB=Off (or a cycle start per line) gets out of it.
    protocol_send_event(enable ? &pinActiveEvent : &pinInactiveEvent, &singleBlockPin);
    log_info_to(out, (enable ? "Single Block Mode Enabled" : "Single Block Mode Disabled"));
    return Error::Ok;
}

static Error disable_alarm_lock(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (state_is(State::ConfigAlarm)) {
        return Error::ConfigurationInvalid;
    }
    if (!state_is(State::Alarm)) {
        // Nothing is locked, so $X is a no-op.  In particular it must not run
        // the after_unlock macro while a job is running - that would nest a
        // macro job into the middle of the program.
        return Error::Ok;
    }
    if (config->_control->safety_door_ajar()) {
        send_alarm(ExecAlarm::StartupPin);
        return Error::CheckDoor;
    }
    Homing::set_all_axes_homed();
    // Release every motor, including the second motor of a ganged axis.  This
    // deliberately bypasses Kinematics::releaseMotors(): that is a homing
    // primitive whose overrides apply kinematics-specific rules (CoreXY frees
    // only motor 0 of its Cartesian axes), and $X means release everything.
    Stepping::unlimit_all();
    report_feedback_message(Message::AlarmUnlock);
    set_state(State::Idle);

    config->_macros->_after_unlock.run(&out);
    return Error::Ok;
}
static Error report_ngc(const char* value, AuthenticationLevel auth_level, Channel& out) {
    report_ngc_parameters(out);
    return Error::Ok;
}
static Error msg_to_uart0(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (value && *value) {
        Channel* dest = allChannels.find("uart_channel0");
        if (dest) {
            log_msg_to(*dest, value);
        }
    }
    return Error::Ok;
}
static Error msg_to_uart1(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (value && config->_uart_channels[1] && config->_uart_channels[1]->uart() && config->_uart_channels[1]->uart()->configured()) {
        log_msg_to(*(config->_uart_channels[1]), value);
    } else if (value) {
        log_error_to(out, "uart_channel1 is not configured");
    }
    return Error::Ok;
}
static Error msg_to_channel(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (value && *value) {
        std::string_view rest(value);
        std::string_view first;
        if (string_util::split_prefix(rest, first, ',')) {
            auto channel = allChannels.find(first);
            if (channel) {
                log_msg_to(*channel, rest);
                return Error::Ok;
            } else {
                log_error("Invalid channel name " << first);
            }
        }
    } else {
        log_error("Missing channel name");
    }

    return Error::InvalidValue;
}
static Error cmd_log_msg(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (value && *value) {
        if (*value == '*') {
            log_msg(value + 1);
        } else {
            log_msg_to(out, value);
        }
    }
    return Error::Ok;
}
static Error cmd_log_error(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (value && *value) {
        if (*value == '*') {
            log_error(value + 1);
        } else {
            log_error_to(out, value);
        }
    }
    return Error::Ok;
}
static Error cmd_log_warn(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (value && *value) {
        if (*value == '*') {
            log_warn(value + 1);
        } else {
            log_warn_to(out, value);
        }
    }
    return Error::Ok;
}
static Error cmd_log_info(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (value && *value) {
        if (*value == '*') {
            log_info(value + 1);
        } else {
            log_info_to(out, value);
        }
    }
    return Error::Ok;
}
static Error cmd_log_debug(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (value && *value) {
        if (*value == '*') {
            log_debug(value + 1);
        } else {
            log_debug_to(out, value);
        }
    }
    return Error::Ok;
}
static Error cmd_log_verbose(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (value && *value) {
        if (*value == '*') {
            log_verbose(value + 1);
        } else {
            log_verbose_to(out, value);
        }
    }
    return Error::Ok;
}
#if MAX_N_CAN
static bool can_motion_ready() {
    if (!config || !config->_can || !Machine::CanBus::driver_configured()) {
        return true;
    }
    return config->_can->motion_ready();
}
#else
static bool can_motion_ready() {
    return true;
}
#endif

// CAN maintenance M-codes (for example the documented restart/recovery code)
// must remain usable after $CANStop latches the bus.  They are not motion.
static bool is_can_maintenance_line(const char* line) {
    if (!line) {
        return false;
    }
    while (isspace(*line)) {
        ++line;
    }
    if (*line != 'M' && *line != 'm') {
        return false;
    }
    ++line;
    if (!isdigit(*line)) {
        return false;
    }
    int code = 0;
    while (isdigit(*line)) {
        code = code * 10 + (*line++ - '0');
        if (code > 1000) {
            return false;
        }
    }
    return code >= 150 && code <= 161;
}

static Error home(AxisMask axisMask, Channel& out) {
    // see if blocking control switches are active
    if (config->_control->pins_block_unlock()) {
        return Error::CheckStartupPins;
    }
    if (axisMask != Machine::Homing::AllCycles) {  // if not AllCycles we need to make sure the cycle is not prohibited
        // if there is a cycle it is the axis from $H<axis>
        auto n_axis = Axes::_numberAxis;
        for (axis_t axis = X_AXIS; axis < n_axis; axis++) {
            if (bitnum_is_true(axisMask, axis)) {
                auto axisConfig     = Axes::_axis[axis];
                auto homing         = axisConfig->_homing;
                auto homing_allowed = homing && homing->_allow_single_axis;
                if (!homing_allowed)
                    return Error::SingleAxisHoming;
            }
        }
    }

    if (state_is(State::ConfigAlarm)) {
        return Error::ConfigurationInvalid;
    }
    if (!Machine::Axes::homingMask) {
        return Error::SettingDisabled;
    }

    if (config->_control->safety_door_ajar()) {
        return Error::CheckDoor;  // Block if safety door is ajar.
    }

    if (!can_motion_ready()) {
        log_error("CAN: motion is not ready (driver init/auto-config/stop latch); homing refused");
        return Error::SystemGcLock;
    }

    // Marlin starts G28 with planner.synchronize(); do the same so a homing
    // cycle can never overlap queued moves from the same command stream.
    protocol_buffer_synchronize();
    if (sys.abort()) {
        return Error::SystemGcLock;
    }

    Machine::Homing::run_cycles(axisMask);

    do {
        protocol_execute_realtime();
        if (sys.abort()) {
            return Error::SystemGcLock;
        }
    } while (state_is(State::Homing));

    // Homing can end in Alarm because axes outside this request (for example
    // A/B, which have no homing cycle) are still unhomed.  Build the set of
    // axes that all-cycle homing will actually run; cycle 0 axes are excluded.
    AxisMask requested = axisMask;
    if (axisMask == Machine::Homing::AllCycles) {
        requested = 0;
        for (axis_t axis = X_AXIS; axis < Axes::_numberAxis; ++axis) {
            auto homing = Axes::_axis[axis] ? Axes::_axis[axis]->_homing : nullptr;
            if (homing && homing->_cycle >= 1) {
                set_bitnum(requested, axis);
            }
        }
    }
    if (Machine::Homing::unhomed_axes() & requested) {
        return Error::SystemGcLock;
    }
    if (!requested && state_is(State::Alarm)) {
        return Error::SystemGcLock;
    }
    return Error::Ok;
}
Error home_axes(AxisMask axisMask, Channel& out) {
    return home(axisMask, out);
}

static Error home_all(const char* value, AuthenticationLevel auth_level, Channel& out) {
    AxisMask requestedAxes = Machine::Homing::AllCycles;
    auto     retval        = Error::Ok;

    // value can be a list of cycle numbers like "21", which will run homing cycle 2 then cycle 1,
    // or a list of axis names like "XZ", which will home the X and Z axes simultaneously
    if (value && *value) {
        uint8_t    ndigits  = 0;
        const auto lenValue = strlen(value);
        for (int i = 0; i < lenValue; i++) {
            char cycleName = value[i];
            if (isdigit(cycleName)) {
                if (!Machine::Homing::axis_mask_from_cycle(cycleName - '0')) {
                    log_error("No axes for homing cycle " << cycleName);
                    return Error::InvalidValue;
                }
                ++ndigits;
            }
        }
        if (ndigits) {
            if (ndigits != lenValue) {
                log_error("Invalid homing cycle list");
                return Error::InvalidValue;
            } else {
                for (int i = 0; i < lenValue; i++) {
                    char cycleName = value[i];
                    requestedAxes  = Machine::Homing::axis_mask_from_cycle(cycleName - '0');
                    retval         = home(requestedAxes, out);
                    if (retval != Error::Ok) {
                        return retval;
                    }
                }
                return retval;
            }
        }
        if (!Axes::namesToMask(value, requestedAxes)) {
            return Error::InvalidValue;
        }
    }

    return home(requestedAxes, out);
}

static Error home_x(const char* value, AuthenticationLevel auth_level, Channel& out) {
    return home(bitnum_to_mask(X_AXIS), out);
}
static Error home_y(const char* value, AuthenticationLevel auth_level, Channel& out) {
    return home(bitnum_to_mask(Y_AXIS), out);
}
static Error home_z(const char* value, AuthenticationLevel auth_level, Channel& out) {
    return home(bitnum_to_mask(Z_AXIS), out);
}
static Error home_a(const char* value, AuthenticationLevel auth_level, Channel& out) {
    return home(bitnum_to_mask(A_AXIS), out);
}
static Error home_b(const char* value, AuthenticationLevel auth_level, Channel& out) {
    return home(bitnum_to_mask(B_AXIS), out);
}
static Error home_c(const char* value, AuthenticationLevel auth_level, Channel& out) {
    return home(bitnum_to_mask(C_AXIS), out);
}
static Error home_u(const char* value, AuthenticationLevel auth_level, Channel& out) {
    return home(bitnum_to_mask(U_AXIS), out);
}
static Error home_v(const char* value, AuthenticationLevel auth_level, Channel& out) {
    return home(bitnum_to_mask(V_AXIS), out);
}
static Error home_w(const char* value, AuthenticationLevel auth_level, Channel& out) {
    return home(bitnum_to_mask(W_AXIS), out);
}
static std::string limit_set(uint32_t mask) {
    std::string s;
    for (axis_t axis = X_AXIS; axis < MAX_N_AXIS; axis++) {
        s += bitnum_is_true(mask, Machine::Axes::motor_bit(axis, 0)) ? ::tolower(Machine::Axes::axisName(axis)[0]) : ' ';
    }
    for (axis_t axis = X_AXIS; axis < MAX_N_AXIS; axis++) {
        s += bitnum_is_true(mask, Machine::Axes::motor_bit(axis, 1)) ? toupper(Machine::Axes::axisName(axis)[0]) : ' ';
    }
    return s;
}
static Error show_limits(const char* value, AuthenticationLevel auth_level, Channel& out) {
    log_string(out, "Send ! to exit");
    log_stream(out, "Homing Axes : " << limit_set(Machine::Axes::homingMask));
    log_stream(out, "Limit Axes : " << limit_set(Machine::Axes::limitMask));
    log_string(out, "  PosLimitPins NegLimitPins Probe Toolsetter");

    const TickType_t interval = 500;
    TickType_t       limit    = xTaskGetTickCount();
    runLimitLoop              = true;
    do {
        TickType_t thisTime = xTaskGetTickCount();
        if (((long)(thisTime - limit)) > 0) {
            log_stream(out,
                       ": " << limit_set(Machine::Axes::posLimitMask) << " " << limit_set(Machine::Axes::negLimitMask)
                            << (config->_probe->probePin().get() ? " P" : "") << (config->_probe->toolsetterPin().get() ? " T" : ""));
            limit = thisTime + interval;
        }
        delay_ms(1);
        protocol_handle_events();
    } while (runLimitLoop);
    log_string(out, "");
    return Error::Ok;
}
static Error go_to_sleep(const char* value, AuthenticationLevel auth_level, Channel& out) {
    protocol_send_event(&sleepEvent);
    return Error::Ok;
}
static Error get_report_build_info(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (value && *value) {
        return Error::InvalidStatement;
    }
    report_build_info(build_info->get(), out);
    return Error::Ok;
}

const std::map<const char*, uint8_t, cmp_str> restoreCommands = {
    { "$", SettingsRestore::Defaults },   { "settings", SettingsRestore::Defaults },
    { "#", SettingsRestore::Parameters }, { "gcode", SettingsRestore::Parameters },
    { "*", SettingsRestore::All },        { "all", SettingsRestore::All },
    { "@", SettingsRestore::Wifi },       { "wifi", SettingsRestore::Wifi },
};
static Error restore_settings(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (value && *value) {
        auto it = restoreCommands.find(value);
        if (it == restoreCommands.end()) {
            return Error::InvalidStatement;
        }
        settings_restore(it->second);
        return Error::Ok;
    }
    return Error::InvalidStatement;
}

static Error showState(const char* value, AuthenticationLevel auth_level, Channel& out) {
    const char* name;
    const State state = sys.state();
    auto        it    = StateName.find(state);
    name              = it == StateName.end() ? "<invalid>" : it->second;

    log_stream(out, "State " << int(state) << " (" << name << ")");
    return Error::Ok;
}

static Error doJog(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (state_is(State::ConfigAlarm)) {
        return Error::ConfigurationInvalid;
    }
    if (!can_motion_ready()) {
        log_error("CAN: motion is not ready (driver init/auto-config/stop latch); jog refused");
        return Error::SystemGcLock;
    }

    // For jogging, you must give gc_execute_line() a line that
    // begins with $J=.  There are several ways we can get here,
    // including  $J, $J=xxx, [J]xxx.  For any form other than
    // $J without =, we reconstruct a $J= line for gc_execute_line().
    if (value && *value) {
        char jogLine[LINE_BUFFER_SIZE];
        strcpy(jogLine, "$J=");
        strcat(jogLine, value);
        return gc_execute_line(jogLine, out);
    } else {
        return Error::InvalidStatement;
    }
}

static Error listAlarms(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (state_is(State::ConfigAlarm)) {
        log_string(out, "Configuration alarm is active. Check the boot messages for 'ERR'.");
    } else if (state_is(State::Alarm)) {
        log_stream(out, "Active alarm: " << int(lastAlarm) << " (" << alarmString(lastAlarm) << ")");
    }
    if (value && *value) {
        uint32_t alarmNumber;
        if (!string_util::from_decimal(value, alarmNumber)) {
            log_stream(out, "Malformed alarm number: " << value);
            return Error::InvalidValue;
        }
        const char* alarmName = alarmString(static_cast<ExecAlarm>(alarmNumber));
        if (alarmName) {
            log_stream(out, alarmNumber << ": " << alarmName);
            return Error::Ok;
        } else {
            log_stream(out, "Unknown alarm number: " << alarmNumber);
            return Error::InvalidValue;
        }
    }

    for (auto it = AlarmNames.begin(); it != AlarmNames.end(); it++) {
        log_stream(out, static_cast<int>(it->first) << ": " << it->second);
    }
    return Error::Ok;
}

const char* errorString(Error errorNumber) {
    auto it = ErrorNames.find(errorNumber);
    return it == ErrorNames.end() ? NULL : it->second;
}

static Error listErrors(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (value && *value) {
        uint32_t errorNumber;
        if (!string_util::from_decimal(value, errorNumber)) {
            log_stream(out, "Malformed error number: " << value);
            return Error::InvalidValue;
        }
        const char* errorName = errorString(static_cast<Error>(errorNumber));
        if (errorName) {
            log_stream(out, errorNumber << ": " << errorName);
            return Error::Ok;
        } else {
            log_stream(out, "Unknown error number: " << errorNumber);
            return Error::InvalidValue;
        }
    }

    for (auto it = ErrorNames.begin(); it != ErrorNames.end(); it++) {
        log_stream(out, static_cast<int>(it->first) << ": " << it->second);
    }
    return Error::Ok;
}

static Error motor_control(const char* value, bool disable) {
    if (state_is(State::ConfigAlarm)) {
        return Error::ConfigurationInvalid;
    }

    while (value && isspace(*value)) {
        ++value;
    }
    if (!value || *value == '\0') {
        log_info((disable ? "Dis" : "En") << "abling all motors");
        Axes::set_disable(disable, true);
        return Error::Ok;
    }

    auto axes = config->_axes;

    if (axes->_sharedStepperDisable.defined()) {
        log_error("Cannot " << (disable ? "dis" : "en") << "able individual axes with a shared disable pin");
        return Error::InvalidStatement;
    }

    axis_t axis = Machine::Axes::axisNum(value);
    if (axis == INVALID_AXIS) {
        return Error::InvalidValue;
    }
    log_info((disable ? "Dis" : "En") << "abling " << value << " motors");

    if (axis == INVALID_AXIS || axis >= axes->_numberAxis || axes->_axis[axis] == nullptr) {
        return Error::InvalidValue;
    }
    axes->set_disable(axis, disable, true);
    return Error::Ok;
}
static Error motor_disable(const char* value, AuthenticationLevel auth_level, Channel& out) {
    return motor_control(value, true);
}

static Error motor_enable(const char* value, AuthenticationLevel auth_level, Channel& out) {
    return motor_control(value, false);
}

static Error motors_init(const char* value, AuthenticationLevel auth_level, Channel& out) {
    Axes::config_motors();
    return Error::Ok;
}

static Error macros_run(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (value && *value) {
        size_t macro_num = (*value) - '0';

        auto ok = config->_macros->_macro[macro_num].run(&out);
        return ok ? Error::Ok : Error::NumberRange;
    }
    log_error("$Macros/Run requires a macro number argument");
    return Error::InvalidStatement;
}

static Error dump_config(const char* value, AuthenticationLevel auth_level, Channel& out) {
    Channel* ss;
    if (value && *value) {
        // Use a file on the local file system unless there is an explicit prefix like /sd/
        std::error_code ec;

        try {
            //            ss = new FileStream(std::string(value), "", "w");
            ss = new FileStream(value, "w", LocalFS);
        } catch (const ErrorException& e) { return e.error(); }
    } else {
        ss = &out;
    }
    try {
        Configuration::Generator generator(*ss);
        config->group(generator);
    } catch (std::exception& ex) { log_info("Config dump error: " << ex.what()); }
    if (value && *value) {
        drain_messages();
        delete ss;
    }
    return Error::Ok;
}

static Error report_init_message_cmd(const char* value, AuthenticationLevel auth_level, Channel& out) {
    report_init_message(out);

    return Error::Ok;
}

static Error switchInchMM(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (value && *value) {
        config->_reportInches = ((value[0] == '1') ? true : false);
    } else {
        log_stream(out, "$13=" << (config->_reportInches ? "1" : "0"));
    }

    return Error::Ok;
}

static Error showChannelInfo(const char* value, AuthenticationLevel auth_level, Channel& out) {
    allChannels.listChannels(out);
    return Error::Ok;
}

static Error showStartupLog(const char* value, AuthenticationLevel auth_level, Channel& out) {
    StartupLog::dump(out);
    return Error::Ok;
}

static Error showBacktrace(const char* value, AuthenticationLevel auth_level, Channel& out) {
    backtrace_t bt;
    if (!backtrace_get(&bt)) {
        log_stream(out, "No saved backtrace from a previous crash");
        return Error::Ok;
    }
    log_stream(out, "Backtrace from previous crash:");
    log_stream(out, "  PC:       0x" << String(bt.pc, HEX).c_str());
    log_stream(out, "  ExcCause: " << bt.exccause);
    if (bt.excvaddr) {
        log_stream(out, "  ExcVAddr: 0x" << String(bt.excvaddr, HEX).c_str());
    }
    // Output in the standard ESP32 Backtrace format for the stack trace decoder
    String btLine = "Backtrace:";
    for (size_t i = 0; i < bt.num_addresses; i++) {
        btLine += " 0x" + String(bt.addresses[i], HEX) + ":0x00000000";
    }
    log_stream(out, btLine.c_str());
    return Error::Ok;
}

#ifdef CRASH_TEST
static Error forceCrash(const char* value, AuthenticationLevel auth_level, Channel& out) {
    log_stream(out, "Forcing crash by writing to address 0");
    delay_ms(100);  // Let the message flush
    *(volatile int*)0 = 0;
    return Error::Ok;  // Never reached
}
#endif

static Error showGPIOs(const char* value, AuthenticationLevel auth_level, Channel& out) {
    gpio_dump(out);
    return Error::Ok;
}

#include "UartTypes.h"

static Error uartPassthrough(const char* value, AuthenticationLevel auth_level, Channel& out) {
    uint32_t    timeout = 2000;
    std::string uart_name("auto");
    objnum_t    uart_num;

    if (value && *value) {
        std::string_view rest(value);
        std::string_view first;
        while (string_util::split_prefix(rest, first, ',')) {
            if (string_util::equal_ignore_case(first, "auto")) {
                uart_name = "auto";
            } else if (!first.empty() && ::tolower(first.back()) == 's') {
                first.remove_suffix(1);
                if (!string_util::from_decimal(first, timeout)) {
                    log_error_to(out, "Invalid timeout number");
                    return Error::InvalidValue;
                }
                timeout *= 1000;
            } else {
                uart_name = first;
            }
        }
    }
    Uart* downstream_uart = nullptr;
    if (uart_name == "auto") {
        // Find a UART device with a non-empty passthrough_baud config item
        for (uart_num = 1; uart_num < MAX_N_UARTS; ++uart_num) {
            downstream_uart = config->_uarts[uart_num];
            if (downstream_uart) {
                if (downstream_uart->_passthrough_baud != 0) {
                    break;
                }
            }
        }
        if (uart_num == MAX_N_UARTS) {
            log_error_to(out, "No uart has passthrough_baud configured");
            return Error::InvalidValue;
        }
    } else {
        // Find a UART device that matches the name
        for (uart_num = 1; uart_num < MAX_N_UARTS; ++uart_num) {
            downstream_uart = config->_uarts[uart_num];
            if (downstream_uart) {
                if (downstream_uart->name() == uart_name) {
                    if (downstream_uart->_passthrough_baud == 0) {
                        log_error_to(out, uart_name << " does not have passthrough_baud configured");
                        return Error::InvalidValue;
                    } else {
                        break;
                    }
                }
            }
        }
        if (uart_num == MAX_N_UARTS) {
            log_error_to(out, uart_name << " does not exist");
            return Error::InvalidValue;
        }
    }

    if (!downstream_uart || !downstream_uart->configured()) {
        log_error_to(out, "Selected UART is not configured");
        return Error::InvalidValue;
    }

    out.pause();  // Stop input polling on the upstream channel

    UartChannel* channel = nullptr;
    for (size_t n = 0; (channel = config->_uart_channels[n]) != nullptr; ++n) {
        if (channel->uart_num() == uart_num) {
            break;
        }
        channel = nullptr;  // Leave channel null if not found
    }

    if (channel) {
        channel->pause();
    }
    downstream_uart->enterPassthrough();

    const int buflen = 256;
    uint8_t   buffer[buflen];

    TickType_t last_ticks = xTaskGetTickCount();

    // A passthrough session lasts as long as traffic keeps flowing - flashing
    // a pendant through it takes minutes - so keep the task watchdog fed.
    while (xTaskGetTickCount() - last_ticks < timeout) {
        feed_watchdog();
        size_t len;
        len = out.timedReadBytes((char*)buffer, buflen, 10);
        if (len > 0) {
            last_ticks = xTaskGetTickCount();
            downstream_uart->write(buffer, len);
        }
        len = downstream_uart->timedReadBytes((char*)buffer, buflen, 10);
        if (len > 0) {
            last_ticks = xTaskGetTickCount();
            out.write(buffer, len);
        }
    }

    downstream_uart->exitPassthrough();
    if (channel) {
        channel->resume();
    }
    out.resume();
    return Error::Ok;
}

std::map<std::string, Pin*> pins;

static Error setGPIOInput(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (pins.find(value) == pins.end()) {
        Pin* thePin = new Pin(Pin::create(value));
        pins[value] = thePin;
    }

    pins[value]->setAttr(Pin::Attr::Input);
    log_info("Pin " << value << " set to input");

    return Error::Ok;
}

static Error setGPIOOutput(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (pins.find(value) == pins.end()) {
        Pin* thePin = new Pin(Pin::create(value));
        pins[value] = thePin;
    }

    pins[value]->setAttr(Pin::Attr::Output);
    log_info("Pin " << value << " set to output");

    return Error::Ok;
}

static Error readGPIO(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (pins.find(value) == pins.end()) {
        Pin* thePin = new Pin(Pin::create(value));
        pins[value] = thePin;
        thePin->setAttr(Pin::Attr::Input);
    }

    const auto v = pins[value]->read() ? "on" : "off";
    log_info("Pin " << value << " reads " << v);

    return Error::Ok;
}

static Error writeGPIOOn(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (pins.find(value) == pins.end()) {
        Pin* thePin = new Pin(Pin::create(value));
        pins[value] = thePin;
        thePin->setAttr(Pin::Attr::Output);
    }

    pins[value]->synchronousWrite(true);
    log_info("Pin " << value << " is on");

    return Error::Ok;
}

static Error writeGPIOOff(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (pins.find(value) == pins.end()) {
        Pin* thePin = new Pin(Pin::create(value));
        pins[value] = thePin;
        thePin->setAttr(Pin::Attr::Output);
    }

    pins[value]->synchronousWrite(0);
    log_info("Pin " << value << " is off");

    return Error::Ok;
}

// A negative interval also reports while idle; see Channel::setReportInterval()
static const char* idle_note(int32_t interval) {
    return interval < 0 ? ", including while idle" : "";
}

static Error setReportInterval(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (value && *value) {
        int32_t intValue;

        if (!string_util::from_decimal(value, intValue)) {
            return Error::BadNumberFormat;
        }

        int32_t actual = out.setReportInterval(intValue);
        if (actual) {
            log_info(out.name() << " auto report interval set to " << std::abs(actual) << " ms" << idle_note(actual));
        } else {
            log_info(out.name() << " auto reporting turned off");
        }

        // Send a full status report immediately so the client has all the data
        out.notifyWco();
        out.notifyOvr();

        return Error::Ok;
    }

    int32_t actual = out.getReportInterval();
    if (actual) {
        log_info_to(out, out.name() << " auto report interval is " << std::abs(actual) << " ms" << idle_note(actual));
    } else {
        log_info_to(out, out.name() << " auto reporting is off");
    }
    return Error::Ok;
}

static Error sendAlarm(const char* value, AuthenticationLevel auth_level, Channel& out) {
    int32_t   intValue = value ? atoi(value) : 0;
    ExecAlarm alarm    = static_cast<ExecAlarm>(intValue);
    log_debug("Sending alarm " << intValue << " " << alarmString(alarm));
    send_alarm(alarm);
    return Error::Ok;
}

static Error showHeap(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (size_t maxBlock = platform_max_free_block()) {
        log_info("Heap free: " << xPortGetFreeHeapSize() << " min: " << heapLowWater << " max block: " << (unsigned)maxBlock
                               << " min max block: " << maxBlockLowWater);
    } else {
        log_info("Heap free: " << xPortGetFreeHeapSize() << " min: " << heapLowWater);
    }
    return Error::Ok;
}

static Error list_parameters(const char* value, AuthenticationLevel auth_level, Channel& out) {
    list_global_params(out);
    list_local_params(out);
    return Error::Ok;
}

#if MAX_N_I2C
#if defined(ESP32) || defined(CONFIG_IDF_TARGET_ESP32S3)
// Software ("bit-bang") I2C probe, independent of the Arduino Wire driver.
// It can tell a real NACK (no device) apart from a driver-level transaction
// error, which is useful when the hardware I2C driver reports only errors.
static void bb_delay() { delayMicroseconds(5); }
static void bb_set(pinnum_t pin, int level) { digitalWrite(pin, level); }

static void bb_start(pinnum_t sda, pinnum_t scl) {
    bb_set(sda, 1);
    bb_set(scl, 1);
    bb_delay();
    bb_set(sda, 0);
    bb_delay();
    bb_set(scl, 0);
    bb_delay();
}

static void bb_stop(pinnum_t sda, pinnum_t scl) {
    bb_set(sda, 0);
    bb_delay();
    bb_set(scl, 1);
    bb_delay();
    bb_set(sda, 1);
    bb_delay();
}

// Returns true when the addressed device acknowledged.
static bool bb_write_byte(pinnum_t sda, pinnum_t scl, uint8_t value) {
    for (int bit = 7; bit >= 0; --bit) {
        bb_set(sda, (value >> bit) & 1);
        bb_delay();
        bb_set(scl, 1);
        bb_delay();
        bb_set(scl, 0);
        bb_delay();
    }
    bb_set(sda, 1);
    bb_delay();
    bb_set(scl, 1);
    bb_delay();
    bool ack = digitalRead(sda) == 0;
    bb_set(scl, 0);
    bb_delay();
    return ack;
}

static int bb_scan_pins(pinnum_t sda, pinnum_t scl, bool backwards) {
    pinMode(sda, OUTPUT_OPEN_DRAIN);
    pinMode(scl, OUTPUT_OPEN_DRAIN);
    gpio_set_pull_mode((gpio_num_t)sda, GPIO_PULLUP_ONLY);
    gpio_set_pull_mode((gpio_num_t)scl, GPIO_PULLUP_ONLY);
    bb_set(sda, 1);
    bb_set(scl, 1);
    delay(2);

    int found = 0;
    int first = backwards ? 0x77 : 0x03;
    int last  = backwards ? 0x02 : 0x78;
    int step  = backwards ? -1 : 1;
    for (int address = first; address != last; address += step) {
        bb_start(sda, scl);
        bool ack = bb_write_byte(sda, scl, uint8_t(address << 1));
        bb_stop(sda, scl);
        if (ack) {
            log_info("  bit-bang device at " << to_hex(uint32_t(address)));
            ++found;
        }
    }
    if (!found) {
        log_info("  (no devices)");
    }
    return found;
}
#endif
// Scan one I2C bus, in ascending or descending address order.  A zero-length
// write is used as a probe: it transfers only the address byte, so the device
// responds with ACK if it is present.  Sending a dummy 0x00 data byte would
// corrupt write-through devices such as the PCA9545A mux control register.
static int scan_i2c_range(objnum_t bus_number, bool backwards) {
    int     found    = 0;
    int     nack     = 0;
    int     other    = 0;
    int     firstErr = 0;
    int     first    = backwards ? 0x77 : 0x03;
    int     last     = backwards ? 0x02 : 0x78;
    int     step     = backwards ? -1 : 1;
    for (int address = first; address != last; address += step) {
        int rc = i2c_write(bus_number, uint8_t(address), nullptr, 0);
        // i2c_write() returns zero on ACK, or a negative error code.
        if (rc == 0) {
            log_info("  I2C device at " << to_hex(uint32_t(address)));
            ++found;
        } else if (rc == -2 || rc == -3) {
            ++nack;  // address/data NACK: bus is alive, no device at this address
        } else {
            if (!firstErr) {
                firstErr = rc;
            }
            ++other;  // bus/driver error, e.g. no pullups or lines stuck
        }
    }
    if (!found) {
        log_info("  (no devices)");
    }
    log_info("  probe results: ack=" << found << " nack=" << nack << " other=" << other);
    if (firstErr) {
        log_info("  first non-NACK error code: " << firstErr);
    }
    return found;
}

static Error i2c_scan(const char* value, AuthenticationLevel auth_level, Channel& out) {
    bool any = false;
    for (objnum_t bus = 0; bus < MAX_N_I2C; ++bus) {
        I2CBus* i2c = config->_i2c[bus];
        if (!i2c || !i2c->_sda.defined() || !i2c->_scl.defined()) {
            continue;
        }
        any = true;

        auto caps   = Pin::Capabilities::Native | Pin::Capabilities::Input | Pin::Capabilities::Output;
        auto sdaNum = i2c->_sda.getNative(caps);
        auto sclNum = i2c->_scl.getNative(caps);

        log_info("I2C" << bus << " scan (normal) SDA:" << i2c->_sda.name() << " SCL:" << i2c->_scl.name()
                       << " freq:" << i2c->_frequency);
        log_info(" idle levels: SDA=" << digitalRead(sdaNum) << " SCL=" << digitalRead(sclNum));
        log_info(" forward:");
        scan_i2c_range(bus, false);
        log_info(" reverse:");
        scan_i2c_range(bus, true);

#    if MAX_N_I2C > 1
        if (bus == 0) {
            // "Reverse" wiring probe: run the same two scans on a second,
            // otherwise-unused I2C controller with SDA and SCL exchanged, so
            // the already-configured bus 0 is not disturbed.
            //
            // Do not do this when bus 1 is configured: on this machine bus 1
            // carries the PCA9545A, and re-initialising its controller here
            // both reports the wrong bus/pin association and can disturb the
            // active downstream bus.
            I2CBus* other = config->_i2c[1];
            if (other && other->_sda.defined() && other->_scl.defined()) {
                log_info("I2C0 swapped probe skipped: I2C1 is configured");
            } else {
                auto sda = sdaNum;
                auto scl = sclNum;

                log_info("I2C0 scan (SDA/SCL swapped) on bus 1 SDA:" << i2c->_scl.name() << " SCL:" << i2c->_sda.name());
                i2c_master_init(1, scl, sda, i2c->_frequency);
                log_info(" forward:");
                scan_i2c_range(1, false);
                log_info(" reverse:");
                scan_i2c_range(1, true);
            }
        }
#    endif
#if defined(ESP32) || defined(CONFIG_IDF_TARGET_ESP32S3)
        if (bus == 0) {
            // Release the hardware I2C0 peripheral before taking its pins as
            // GPIO.  Without this, Wire.begin() later sees the bus as already
            // initialized and never restores the pins.
            i2c_master_deinit(bus);
            log_info("I2C0 software (bit-bang) scan, normal pins");
            log_info(" forward:");
            bb_scan_pins(sdaNum, sclNum, false);
            log_info(" reverse:");
            bb_scan_pins(sdaNum, sclNum, true);
            log_info("I2C0 software (bit-bang) scan, SDA/SCL swapped");
            log_info(" forward:");
            bb_scan_pins(sclNum, sdaNum, false);
            log_info(" reverse:");
            bb_scan_pins(sclNum, sdaNum, true);
            // bb_scan_pins() left the pins in open-drain GPIO mode.  Restore
            // the hardware I2C0 controller so the OLED keeps working.
            i2c_master_init(bus, sdaNum, sclNum, i2c->_frequency);
        }
#endif
    }
    if (!any) {
        log_info("I2C scan: no I2C bus configured");
    }
    return Error::Ok;
}
#endif

#if MAX_N_CAN
static Error can_scan(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (!config->_can) {
        log_info("CAN scan: no can: section configured");
        return Error::Ok;
    }
    if (value && *value) {
        if (string_util::equal_ignore_case(value, "all")) {
            config->_can->driver()->scan_all_bauds();
        } else {
            log_info("CAN scan: unknown option '" << value << "' (only 'all' is supported)");
            return Error::InvalidValue;
        }
        return Error::Ok;
    }
    config->_can->driver()->scan();
    return Error::Ok;
}

static Error can_echo_on(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (!config->_can) {
        log_info("CAN echo: no can: section configured");
        return Error::Ok;
    }
    config->_can->driver()->enable_all_driver_echo();
    return Error::Ok;
}

static Error can_status(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (!config->_can) {
        log_info("CAN status: no can: section configured");
        return Error::Ok;
    }
    config->_can->driver()->report_status();
    return Error::Ok;
}

static Error can_clear(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (!config->_can) {
        log_info("CAN clear: no can: section configured");
        return Error::Ok;
    }
    config->_can->driver()->clear_driver_faults();
    return Error::Ok;
}

static Error can_reset(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (!config->_can) {
        log_info("CAN reset: no can: section configured");
        return Error::Ok;
    }
    config->_can->driver()->restart_drivers();
    return Error::Ok;
}

static Error can_enable(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (!config->_can) {
        log_info("CAN enable: no can: section configured");
        return Error::Ok;
    }
    if (!state_is(State::Idle) && !state_is(State::Alarm)) {
        log_info("CAN enable: only allowed while Idle or Alarm");
        return Error::InvalidValue;
    }
    if (!value || !*value) {
        log_info("CAN enable: usage $CANEnable=address");
        return Error::InvalidValue;
    }
    char*      end = nullptr;
    const long address = strtol(value, &end, 10);
    if (end == value || *end != '\0' || address < 1 || address > int(Machine::CanBus::MAX_CLIENTS)) {
        log_info("CAN enable: invalid address (1.." << int(Machine::CanBus::MAX_CLIENTS) << ")");
        return Error::InvalidValue;
    }
    if (!config->_can->driver()->set_driver_enable(uint8_t(address), true)) {
        log_info("CAN enable: failed");
        return Error::InvalidValue;
    }
    return Error::Ok;
}

static Error can_move(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (!config->_can) {
        log_info("CAN move: no can: section configured");
        return Error::Ok;
    }
    if (!state_is(State::Idle) && !state_is(State::Alarm)) {
        log_info("CAN move: only allowed while Idle or Alarm");
        return Error::InvalidValue;
    }
    if (!value || !*value) {
        log_info("CAN move: usage $CANMove=address,delta_counts");
        return Error::InvalidValue;
    }
    char*      end = nullptr;
    const long address = strtol(value, &end, 10);
    if (end == value || *end != ',') {
        log_info("CAN move: usage $CANMove=address,delta_counts");
        return Error::InvalidValue;
    }
    const char* second = end + 1;
    errno              = 0;
    const long delta   = strtol(second, &end, 10);
    constexpr long MAX_DIAGNOSTIC_DELTA = 1000000000L;
    if (end == second || *end != '\0' || errno == ERANGE || address < 1 || address > int(Machine::CanBus::MAX_CLIENTS) ||
        delta == 0 || std::abs(delta) > MAX_DIAGNOSTIC_DELTA) {
        log_info("CAN move: invalid address/delta (address 1.." << int(Machine::CanBus::MAX_CLIENTS)
                 << ", |delta| <= " << MAX_DIAGNOSTIC_DELTA << ")");
        return Error::InvalidValue;
    }
    if (!config->_can->driver()->send_single_position(uint8_t(address), int32_t(delta), 100, 50)) {
        log_info("CAN move: failed");
        return Error::InvalidValue;
    }
    return Error::Ok;
}

static Error can_group(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (!config->_can) {
        log_info("CAN group: no can: section configured");
        return Error::Ok;
    }
    if (!state_is(State::Idle) && !state_is(State::Alarm)) {
        log_info("CAN group: only allowed while Idle or Alarm");
        return Error::InvalidValue;
    }
    if (!value || !*value) {
        log_info("CAN group: usage $CANGroup=slave_address,group_address");
        return Error::InvalidValue;
    }
    char*       end   = nullptr;
    const long  slave = strtol(value, &end, 10);
    if (end == value || *end != ',') {
        log_info("CAN group: usage $CANGroup=slave_address,group_address");
        return Error::InvalidValue;
    }
    const char* second = end + 1;
    const long  group  = strtol(second, &end, 10);
    if (end == second || *end != '\0' || slave < 1 || slave > int(Machine::CanBus::MAX_CLIENTS) || group < 1 || group > 255 ||
        slave == group) {
        log_info("CAN group: invalid slave/group address (slave 1.." << int(Machine::CanBus::MAX_CLIENTS) << ")");
        return Error::InvalidValue;
    }
    if (!config->_can->driver()->set_group_address(uint8_t(slave), uint8_t(group))) {
        log_info("CAN group: failed");
        return Error::InvalidValue;
    }
    log_info("CAN group: address " << slave << " now group " << group);
    return Error::Ok;
}

static Error can_zero(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (!config->_can) {
        log_info("CAN zero: no can: section configured");
        return Error::Ok;
    }
    if (!state_is(State::Idle) && !state_is(State::Alarm)) {
        log_info("CAN zero: only allowed while Idle or Alarm");
        return Error::InvalidValue;
    }
    uint8_t addresses[Machine::CanBus::MAX_CLIENTS];
    int     count = int(config->_can->driver()->client_addresses(addresses, Machine::CanBus::MAX_CLIENTS));
    if (!count) {
        // Discovery fallback for a machine with no configured PD42S1 clients.
        count = 4;
        for (int i = 0; i < count; ++i) {
            addresses[i] = uint8_t(i + 1);
        }
    }
    if (value && *value) {
        count = 0;
        const char* p = value;
        while (*p && count < int(sizeof(addresses) / sizeof(addresses[0]))) {
            char*       end = nullptr;
            const long  a   = strtol(p, &end, 10);
            if (end == p || a < 1 || a > int(Machine::CanBus::MAX_CLIENTS)) {
                log_info("CAN zero: invalid address list");
                return Error::InvalidValue;
            }
            addresses[count++] = uint8_t(a);
            p = end;
            while (*p == ',' || *p == ' ') {
                ++p;
            }
        }
        if (*p) {
            log_info("CAN zero: too many addresses (max " << int(Machine::CanBus::MAX_CLIENTS) << ")");
            return Error::InvalidValue;
        }
    }
    int     succeeded = 0;
    uint8_t zeroed[Machine::CanBus::MAX_CLIENTS];
    for (int i = 0; i < count; ++i) {
        if (config->_can->driver()->zero_driver_position(addresses[i])) {
            zeroed[succeeded++] = addresses[i];
        }
        delay_ms(20);
    }
    log_info("CAN zero: acknowledged " << succeeded << "/" << count << " address(es)");
    if (succeeded != count) {
        return Error::InvalidValue;
    }
    if (succeeded > 0) {
        if (config->_can->driver()->wait_for_driver_sync(zeroed, succeeded, 2000)) {
            log_info("CAN zero: drivers resynchronised");
        } else {
            log_info("CAN zero: timeout waiting for driver resync");
            return Error::InvalidValue;
        }
    }
    return Error::Ok;
}

static Error can_faults(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (!config->_can) {
        log_info("CAN faults: no can: section configured");
        return Error::Ok;
    }
    config->_can->driver()->report_driver_faults();
    return Error::Ok;
}

static Error can_pos(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (!config->_can) {
        log_info("CAN positions: no can: section configured");
        return Error::Ok;
    }
    config->_can->driver()->report_driver_positions();
    return Error::Ok;
}

static Error can_stop(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (!config->_can) {
        log_info("CAN stop: no can: section configured");
        return Error::Ok;
    }
    // If this was issued during motion, raise the safety alarm first.  Even
    // if the per-driver disable readback later fails, the planner/laser/job
    // must not keep running; the alarm is independent of that verification.
    if (!state_is(State::Idle) && !state_is(State::Alarm)) {
        send_alarm(ExecAlarm::HardStop);
    }
    if (!config->_can->driver()->stop_all_drivers()) {
        log_info("CAN stop: not all drivers verified disabled; bus remains latched");
        return Error::InvalidValue;
    }
    return Error::Ok;
}

static Error can_read(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (!config->_can) {
        log_info("CAN read: no can: section configured");
        return Error::Ok;
    }
    if (!value || !*value) {
        log_info("CAN read: usage $CANRead=<address>,<function>  e.g. $CANRead=1,0x2C");
        return Error::Ok;
    }
    char*         end  = nullptr;
    unsigned long addr = strtoul(value, &end, 0);
    if (end == value) {
        log_info("CAN read: bad address in '" << value << "'");
        return Error::InvalidValue;
    }
    while (*end == ',' || *end == ':' || *end == ' ') {
        ++end;
    }
    if (*end == '\0') {
        log_info("CAN read: usage $CANRead=<address>,<function>  e.g. $CANRead=1,0x2C");
        return Error::InvalidValue;
    }
    char*         funcEnd = nullptr;
    unsigned long func    = strtoul(end, &funcEnd, 0);
    if (funcEnd == end || *funcEnd != '\0' || addr < 1 || addr > 255 || func > 255) {
        log_info("CAN read: address must be 1..255 and function 0..255");
        return Error::InvalidValue;
    }
    config->_can->driver()->read_raw(uint8_t(addr), uint8_t(func));
    return Error::Ok;
}

static Error can_auto_config(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (!config->_can) {
        log_info("CAN auto-config: no can: section configured");
        return Error::Ok;
    }
    config->_can->driver()->run_auto_config();
    return Error::Ok;
}

static Error can_driver_info(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (!config->_can) {
        log_info("CAN driver info: no can: section configured");
        return Error::Ok;
    }
    config->_can->driver()->report_driver_configs();
    return Error::Ok;
}

static Error can_log(const char* value, AuthenticationLevel auth_level, Channel& out) {
    bool enabled;
    if (value && *value) {
        if (string_util::equal_ignore_case(value, "on")) {
            enabled = true;
        } else if (string_util::equal_ignore_case(value, "off")) {
            enabled = false;
        } else {
            log_info("CAN log: usage $CANLog or $CANLog=on/off (currently "
                     << (CanBus::logging_enabled() ? "on" : "off") << ")");
            return Error::Ok;
        }
    } else {
        enabled = CanBus::toggle_logging();
    }
    CanBus::set_logging_enabled(enabled);
    log_info("CAN logging " << (enabled ? "enabled" : "disabled"));
    return Error::Ok;
}

#    if defined(ESP32)
// Brute-force search for a CAN transceiver: for every candidate pin, pull it
// low and watch every other candidate pin.  A transceiver's R output follows
// its D input (through the CAN bus), so the pair (D, R) shows up as
// "idle high / driven low / back high" on the second pin.
// Only low drive is used (input-pullup = high, output-low = dominant), so
// nothing is ever driven high against a switch closure or another output.
static Error can_sweep(const char* value, AuthenticationLevel auth_level, Channel& out) {
    if (!config->_can) {
        log_info("CAN sweep: no can: section configured");
        return Error::Ok;
    }

    static const pinnum_t candidates[] = { 1, 2, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 48 };
    constexpr size_t      N            = sizeof(candidates) / sizeof(candidates[0]);

    log_info("CAN sweep: probing " << N << " candidate pins for a transceiver D/R loopback");
    config->_can->driver()->suspend();

    for (size_t i = 0; i < N; ++i) {
        pinMode(candidates[i], INPUT_PULLUP);
    }
    delay(5);

    int found = 0;
    for (size_t ti = 0; ti < N; ++ti) {
        pinnum_t tx = candidates[ti];

        pinMode(tx, INPUT_PULLUP);
        delayMicroseconds(300);
        int idle[N];
        for (size_t i = 0; i < N; ++i) {
            idle[i] = (i == ti) ? 1 : digitalRead(candidates[i]);
        }

        pinMode(tx, OUTPUT);
        digitalWrite(tx, 0);
        delayMicroseconds(300);
        int dominant[N];
        for (size_t i = 0; i < N; ++i) {
            dominant[i] = (i == ti) ? 0 : digitalRead(candidates[i]);
        }

        pinMode(tx, INPUT_PULLUP);
        delayMicroseconds(300);
        int released[N];
        for (size_t i = 0; i < N; ++i) {
            released[i] = (i == ti) ? 1 : digitalRead(candidates[i]);
        }

        for (size_t ri = 0; ri < N; ++ri) {
            if (ri == ti) {
                continue;
            }
            if (idle[ri] == 1 && dominant[ri] == 0 && released[ri] == 1) {
                log_info("  possible transceiver: D/TX=gpio." << candidates[ti] << " R/RX=gpio." << candidates[ri]);
                ++found;
            }
        }
        delayMicroseconds(300);
    }

    for (size_t i = 0; i < N; ++i) {
        pinMode(candidates[i], INPUT_PULLUP);
    }
    if (!found) {
        log_info("CAN sweep: no transceiver detected on the candidate pins");
    }
    config->_can->driver()->resume();
    return Error::Ok;
}
#    endif
#endif

// Commands use the same syntax as Settings, but instead of setting or
// displaying a persistent value, a command causes some action to occur.
// That action could be anything, from displaying a run-time parameter
// to performing some system state change.  Each command is responsible
// for decoding its own value string, if it needs one.
void make_user_commands() {
    new ReportCommand("GD", "GPIO/Dump", showGPIOs, anyState);
    new UserCommand("GI", "GPIO/Input", setGPIOInput, anyState);
    new UserCommand("GO", "GPIO/Output", setGPIOOutput, anyState);
    new UserCommand("G+", "GPIO/On", writeGPIOOn, anyState);
    new UserCommand("G-", "GPIO/Off", writeGPIOOff, anyState);
    new ReportCommand("GR", "GPIO/Read", readGPIO, anyState);

    new ReportCommand("CI", "Channel/Info", showChannelInfo, anyState);
    new ReportCommand("CD", "Config/Dump", dump_config, anyState);
#if MAX_N_I2C
    new ReportCommand("I2CScan", "System/I2CScan", i2c_scan, notIdleOrAlarm);
#endif
#if MAX_N_CAN
    new ReportCommand("CANScan", "System/CANScan", can_scan, notIdleOrAlarm);
    new ReportCommand("CANEchoOn", "System/CANEchoOn", can_echo_on, notIdleOrAlarm);
    new ReportCommand("CANStatus", "System/CANStatus", can_status, anyState);
    new ReportCommand("CANClear", "System/CANClear", can_clear, notIdleOrAlarm);
    new ReportCommand("CANReset", "System/CANReset", can_reset, notIdleOrAlarm);
    new ReportCommand("CANZero", "System/CANZero", can_zero, anyState);
    new ReportCommand("CANGroup", "System/CANGroup", can_group, anyState);
    new ReportCommand("CANMove", "System/CANMove", can_move, anyState);
    new ReportCommand("CANEnable", "System/CANEnable", can_enable, anyState);
    new ReportCommand("CANFaults", "System/CANFaults", can_faults, notIdleOrAlarm);
    new ReportCommand("CANPos", "System/CANPos", can_pos, notIdleOrAlarm);
    new ReportCommand("CANStop", "System/CANStop", can_stop, anyState);
    new ReportCommand("CANRead", "System/CANRead", can_read, notIdleOrAlarm);
    new ReportCommand("CANAutoConfig", "System/CANAutoConfig", can_auto_config, notIdleOrAlarm);
    new ReportCommand("CANDriverInfo", "System/CANDriverInfo", can_driver_info, notIdleOrAlarm);
    new ReportCommand("CANLog", "System/CANLog", can_log, anyState);
#    if defined(ESP32)
    // CANSweep is a bring-up-only probe that drives arbitrary GPIOs.  On this
    // board that includes the OLED I2C pins and the Z limit input; running it
    // disturbed I2C and caused a Z stall.  Keep the implementation for bench
    // diagnostics, but do not expose it as a live controller command.
    // new ReportCommand("CANSweep", "System/CANSweep", can_sweep, notIdleOrAlarm);
#    endif
#endif
    new ReportCommand("", "Help", show_help, anyState);
    new ReportCommand("T", "State", showState, anyState);

    new ReportCommand("$", "GrblSettings/List", report_normal_settings, anyState);
    new ReportCommand("L", "GrblNames/List", list_grbl_names, anyState);
    new ReportCommand("Limits", "Limits/Show", show_limits, cycleOrHold);
    new ReportCommand("S", "Settings/List", list_settings, anyState);
    new ReportCommand("SC", "Settings/ListChanged", list_changed_settings, anyState);
    new ReportCommand("CMD", "Commands/List", list_commands, anyState);
    new ReportCommand("A", "Alarms/List", listAlarms, anyState);
    new ReportCommand("E", "Errors/List", listErrors, anyState);
    new UserCommand("C", "GCode/Check", toggle_check_mode, anyState);
    new ReportCommand("GB", "GCode/BlockMode", gcode_block_mode, anyState);
    new UserCommand("X", "Alarm/Disable", disable_alarm_lock, anyState);
    new UserCommand("NVX", "Settings/Erase", Setting::eraseNVS, notIdleOrAlarm, WA);
    new ReportCommand("V", "Settings/Stats", Setting::report_nvs_stats, notIdleOrAlarm);
    new ReportCommand("#", "GCode/Offsets", report_ngc, anyState);
    new UserCommand("MD", "Motor/Disable", motor_disable, notIdleOrAlarm);
    new UserCommand("ME", "Motor/Enable", motor_enable, notIdleOrAlarm);
    new UserCommand("MI", "Motors/Init", motors_init, notIdleOrAlarm);

    new UserCommand("RM", "Macros/Run", macros_run, nullptr);
    new ReportCommand("PL", "Parameters/List", list_parameters, nullptr);

    new UserCommand("H", "Home", home_all, allowConfigStates);
    new UserCommand("HX", "Home/X", home_x, allowConfigStates);
    new UserCommand("HY", "Home/Y", home_y, allowConfigStates);
    new UserCommand("HZ", "Home/Z", home_z, allowConfigStates);
    new UserCommand("HA", "Home/A", home_a, allowConfigStates);
    new UserCommand("HB", "Home/B", home_b, allowConfigStates);
    new UserCommand("HC", "Home/C", home_c, allowConfigStates);
    new UserCommand("HU", "Home/U", home_u, allowConfigStates);
    new UserCommand("HV", "Home/V", home_v, allowConfigStates);
    new UserCommand("HW", "Home/W", home_w, allowConfigStates);

    new ReportCommand("MU0", "Msg/Uart0", msg_to_uart0, anyState);
    new ReportCommand("MU1", "Msg/Uart1", msg_to_uart1, anyState);
    new ReportCommand("MC", "Msg/Channel", msg_to_channel, anyState);
    new ReportCommand("LM", "Log/Msg", cmd_log_msg, anyState);
    new ReportCommand("LE", "Log/Error", cmd_log_error, anyState);
    new ReportCommand("LW", "Log/Warn", cmd_log_warn, anyState);
    new ReportCommand("LI", "Log/Info", cmd_log_info, anyState);
    new ReportCommand("LD", "Log/Debug", cmd_log_debug, anyState);
    new ReportCommand("LV", "Log/Verbose", cmd_log_verbose, anyState);

    new UserCommand("SLP", "System/Sleep", go_to_sleep, notIdleOrAlarm);
    new ReportCommand("I", "Build/Info", get_report_build_info, anyState);
    new UserCommand("RST", "Settings/Restore", restore_settings, notIdleOrAlarm, WA);

    new ReportCommand("SA", "Alarm/Send", sendAlarm, anyState);
    new ReportCommand("Heap", "Heap/Show", showHeap, anyState);
#ifdef HEAPDIFF
    new ReportCommand("HS", "Heap/Snapshot", heap_snapshot, anyState);
    new ReportCommand("HD", "Heap/Diff", heap_diff, anyState);
    new ReportCommand("HRef", "Heap/Refs", heap_refs, anyState);
#endif
    new ReportCommand("SS", "Startup/Show", showStartupLog, anyState);
    new ReportCommand("BS", "Backtrace/Show", showBacktrace, anyState);
#ifdef CRASH_TEST
    new UserCommand("CRASH", "Crash/Test", forceCrash, anyState);
#endif
    new UserCommand("UP", "Uart/Passthrough", uartPassthrough, notIdleOrAlarm);

    new ReportCommand("RI", "Report/Interval", setReportInterval, anyState);

    new ReportCommand("13", "Report/Inches", switchInchMM, notIdleOrAlarm);

    new ReportCommand("GS", "GRBL/Show", report_init_message_cmd, anyState);

    new AsyncUserCommand("J", "Jog", doJog, notIdleOrJog);
    new ReportCommand("G", "GCode/Modes", report_gcode, anyState);
};

// This is the handler for all forms of settings commands,
// $..= and [..], with and without a value.
Error do_command_or_setting(std::string_view key, std::string_view value, AuthenticationLevel auth_level, Channel& out) {
    // If value is empty, it means that there was no value string, i.e.
    // $key without =, or [key] with nothing following.
    // If value is not NULL, but the string is empty, that is the form
    // $key= with nothing following the = .

    // Try to execute a command.  Commands handle values internally;
    // you cannot determine whether to set or display solely based on
    // the presence of a value.
    for (Command* cp : Command::List) {
        bool usedGrblName = cp->getGrblName() && string_util::equal_ignore_case(cp->getGrblName(), key);
        if (usedGrblName || string_util::equal_ignore_case(cp->getName(), key)) {
            if (auth_failed(cp, value, auth_level)) {
                return Error::AuthenticationFailed;
            }
            // Run the state guard before draining the planner, so a command
            // that is going to be rejected does not needlessly wait for
            // motion to finish.  cp->action() re-checks the guard and returns
            // the rejection code.
            if (!cp->disallowed() && cp->drains_buffer()) {
                protocol_buffer_synchronize();
            }
            if (value.empty()) {
                return cp->action("", auth_level, out);
            }
            std::string s(value);
            return cp->action(s.c_str(), auth_level, out);
        }
    }

    // First search the yaml settings by name. If found, set a new
    // value if one is given, otherwise display the current value
    try {
        Configuration::RuntimeSetting rts(key, value, out);
        config->group(rts);

        if (rts.isHandled_) {
            if (!value.empty()) {
                // Validate only if something changed, not for display
                try {
                    Configuration::Validator validator;
                    config->validate();
                    config->group(validator);
                } catch (std::exception& ex) {
                    log_error("Validation error: " << ex.what());
                    return Error::ConfigurationInvalid;
                }

                Configuration::AfterParse afterParseHandler;
                config->afterParse();
                config->group(afterParseHandler);
            }
            return Error::Ok;
        }
    } catch (std::exception& ex) {
        log_error("Configuration change failed: " << ex.what());
        return Error::ConfigurationInvalid;
    }

    // Next search the settings list by text name. If found, set a new
    // value if one is given, otherwise display the current value
    for (Setting* s : Setting::List) {
        if (string_util::equal_ignore_case(s->getName(), key)) {
#if 0
            if (auth_failed(s, value, auth_level)) {
                return Error::AuthenticationFailed;
            }
#endif
            if (value.empty()) {
                show_setting(s->getName(), s->getStringValue(), NULL, out);
                return Error::Ok;
            }
            return s->setStringValue(uriDecode(value));
        }
    }

    // Then search the setting list by compatible name.  If found, set a new
    // value if one is given, otherwise display the current value in compatible mode
    for (Setting* s : Setting::List) {
        if (s->getGrblName() && string_util::equal_ignore_case(s->getGrblName(), key)) {
#if 0
            if (auth_failed(s, value, auth_level)) {
                return Error::AuthenticationFailed;
            }
#endif
            if (value.empty()) {
                show_setting(s->getGrblName(), s->getCompatibleValue(), NULL, out);
                return Error::Ok;
            }
            return s->setStringValue(uriDecode(value));
        }
    }

    // If we did not find an exact match and there is no value,
    // indicating a display operation, we allow partial matches
    // and display every possibility.  This only applies to the
    // text form of the name, not to the nnn and ESPnnn forms.
    if (value.empty()) {
        bool found = false;
        for (Setting* s : Setting::List) {
            auto test = s->getName();
            // The C++ standard regular expression library supports many more
            // regular expression forms than the simple one in Regex.cpp, but
            // consumes a lot of FLASH.  The extra capability is rarely useful
            // especially now that there are only a few NVS settings.
            if (regexMatch(key, test, false)) {
                const char* displayValue = s->getStringValue();
#if 0
                if (auth_failed(s, value, auth_level)) {
                    displayValue = "<Authentication required>";
                }
#endif
                show_setting(test, displayValue, NULL, out);
                found = true;
            }
        }
        if (found) {
            return Error::Ok;
        }
    }
    return Error::InvalidStatement;
}

Error settings_execute_line(const char* line, Channel& out, AuthenticationLevel auth_level) {
    std::string_view key(line + 1);
    std::string_view value;

    string_util::split(key, value, *line == '[' ? ']' : '=');
    key = string_util::trim(key);

    // At this point there are three possibilities for value
    // NULL - $xxx without =
    // NULL - [ESPxxx] with nothing after ]
    // empty string - $xxx= with nothing after
    // non-empty string - [ESPxxx]yyy or $xxx=yyy
    return do_command_or_setting(key, value, auth_level, out);
}

// Does this line have to run on the protocol task?  gcode always does; a '$'
// or '[' command is looked up in Command::List and answers with
// needs_protocol_context() (WebCommand defaults true, WebReportCommand
// false); an unregistered "$name" is a yaml/NVS setting - a write must be
// ordered, a read may run anywhere; an unknown "[name]" is treated
// conservatively.  Called with leading whitespace already skipped, line[0] != 0.
static bool line_needs_protocol_context(const char* line) {
    std::string_view name;
    bool             has_value;
    if (line[0] == '[') {
        // [ESPxxx] or [Full/Name] - the name runs to the ']'.
        const char* rb = strchr(line, ']');
        if (!rb) {
            return true;  // malformed
        }
        name      = std::string_view(line + 1, rb - (line + 1));
        has_value = rb[1] != '\0';
    } else if (line[0] == '$') {
        size_t end = 1;
        while (line[end] && line[end] != '=' && line[end] != ' ' && line[end] != '\t') {
            ++end;
        }
        name      = std::string_view(line + 1, end - 1);
        has_value = line[end] == '=';
    } else {
        return true;  // gcode
    }

    for (Command* cp : Command::List) {
        if ((cp->getGrblName() && string_util::equal_ignore_case(cp->getGrblName(), name)) ||
            string_util::equal_ignore_case(cp->getName(), name)) {
            return cp->needs_protocol_context();
        }
    }
    // Unregistered: a '$' name is a yaml/NVS setting - a write must be
    // ordered; an unknown [ESPxxx] is treated conservatively.
    return line[0] == '[' ? true : has_value;
}

// Run a '$' / '[' command right here (the polling task or the protocol task).
// Never reaches gcode or the planner.
static Error run_command_inline(const char* line, Channel& channel, AuthenticationLevel auth_level) {
    if (gc_state.skip_blocks) {
        return Error::Ok;
    }
    // A command that throws must answer with an error, not take the task
    // down.  $CD=/sd/x with no card throws ErrorException from FileStream,
    // and $GI=<reserved pin> throws AssertionFailed from Pin::create; either
    // one escaping to loop() ends command processing, and a second one
    // stalls the controller for good.
    try {
        return settings_execute_line(line, channel, auth_level);
    } catch (const ErrorException& e) { return e.error(); } catch (const std::exception& ex) {
        log_error_to(channel, "Command failed: " << ex.what());
        return Error::InvalidStatement;
    }
}

// Marlin G28 is the recovery/home command, so the Lumen compatibility layer
// must be allowed through the Alarm/Critical G-code gate.  Normal FluidNC G28
// (go to the stored G28 position) keeps the old gate behavior.
static bool lumen_g28_line(const char* line) {
    const char* p = line;
    while (*p && isspace(uint8_t(*p))) {
        ++p;
    }
    if (*p != 'G' && *p != 'g') {
        return false;
    }
    ++p;
    while (*p && isspace(uint8_t(*p))) {
        ++p;
    }
    return p[0] == '2' && p[1] == '8' &&
           (p[2] == '\0' || p[2] == ' ' || p[2] == '\t' || p[2] == ';' || p[2] == '*');
}

Error execute_line(const char* line, Channel& channel, AuthenticationLevel auth_level, bool on_protocol_task) {
    // Empty or comment line. For syncing purposes.
    if (line[0] == 0) {
        return Error::Ok;
    }
    // Skip leading whitespace
    while (isspace(*line)) {
        ++line;
    }
    if (line[0] == 0) {
        return Error::Ok;
    }

    bool needs_context = line_needs_protocol_context(line);

    if (!on_protocol_task) {
        // Called from the polling task.  One locked read: jc is nullptr when
        // no job is running, so this classification cannot race a nest/unnest.
        Channel* jc = Job::channel();
        if (jc && &channel != jc) {
            // Interloper while a job runs: reject anything that needs the
            // protocol task; run the side-effect-free rest here so it is not
            // stuck behind a consumer that is blocked in the planner.
            if (needs_context) {
                return Error::AnotherInterfaceBusy;
            }
            return run_command_inline(line, channel, auth_level);
        }
        // The job's own line, or any line when no job is running: hand it to
        // protocol_main_loop so ordering and reply routing are unchanged.
        return cmd_queue_defer(line, channel) ? Error::Deferred : Error::AnotherInterfaceBusy;
    }

    // on_protocol_task: run it for real.
    if (line[0] == '$' || line[0] == '[') {
        return run_command_inline(line, channel, auth_level);
    }
    // Everything else is gcode. Block if in an alarm state or jog mode.
    // Lumen G28 is Marlin's recovery homing command and may run from Alarm,
    // but not from Critical/ConfigAlarm (hard limits, e-stop, bad config).
    const bool lumenG28 = config && config->_lumenCompat && config->_lumenCompat->configured() && lumen_g28_line(line);
    if (state_is(State::ConfigAlarm) || state_is(State::Critical) || state_is(State::Jog) ||
        (state_is(State::Alarm) && !lumenG28)) {
        return Error::SystemGcLock;
    }
    if (!can_motion_ready() && !is_can_maintenance_line(line)) {
        log_error_to(channel, "CAN: motion is not ready (driver init/auto-config/stop latch); G-code refused");
        return Error::SystemGcLock;
    }
    Error result = gc_execute_line(line, channel);
    if (result != Error::Ok && result != Error::Reset && result != Error::Deferred) {
        log_error_to(channel, "Bad GCode: " << line);
        if (Job::active()) {
            send_alarm(ExecAlarm::GCodeError);
        }
    }
    return result;
}

