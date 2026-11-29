#include "OLED.h"
#include "string_util.h"
#include <WiFi.h>

#include "Machine/MachineConfig.h"
#include "Can/CanBus.h"

void OLED::show(Layout& layout, const char* msg) {
    if (_width < layout._width_required) {
        return;
    }
    _oled->setTextAlignment(layout._align);
    _oled->setFont(layout._font);
    _oled->drawString(layout._x, layout._y, msg);
}

OLED::Layout OLED::bannerLayout128  = { 0, 0, 0, ArialMT_Plain_24, TEXT_ALIGN_CENTER };
OLED::Layout OLED::bannerLayout64   = { 0, 0, 0, ArialMT_Plain_16, TEXT_ALIGN_CENTER };
OLED::Layout OLED::stateLayout      = { 0, 0, 0, ArialMT_Plain_16, TEXT_ALIGN_LEFT };
OLED::Layout OLED::tickerLayout     = { 63, 0, 128, ArialMT_Plain_10, TEXT_ALIGN_CENTER };
OLED::Layout OLED::filenameLayout   = { 63, 13, 128, ArialMT_Plain_10, TEXT_ALIGN_CENTER };
OLED::Layout OLED::percentLayout128 = { 128, 0, 128, ArialMT_Plain_16, TEXT_ALIGN_RIGHT };
OLED::Layout OLED::percentLayout64  = { 64, 0, 64, ArialMT_Plain_16, TEXT_ALIGN_RIGHT };
OLED::Layout OLED::limitLabelLayout = { 80, 14, 128, ArialMT_Plain_10, TEXT_ALIGN_LEFT };
OLED::Layout OLED::posLabelLayout   = { 60, 14, 128, ArialMT_Plain_10, TEXT_ALIGN_RIGHT };
OLED::Layout OLED::radioAddrLayout  = { 50, 0, 128, ArialMT_Plain_10, TEXT_ALIGN_LEFT };
OLED::Layout OLED::canLayout        = { 0, 54, 128, ArialMT_Plain_10, TEXT_ALIGN_LEFT };

void OLED::afterParse() {
    if (!config->_i2c[_i2c_num]) {
        log_error("i2c" << _i2c_num << " section must be defined for OLED");
        _error = true;
        return;
    }
    switch (_width) {
        case 128:
            switch (_height) {
                case 64:
                    _geometry = GEOMETRY_128_64;
                    break;
                case 32:
                    _geometry = GEOMETRY_128_32;
                    break;
                default:
                    log_error("For OLED width 128, height must be 32 or 64");
                    _error = true;
                    break;
            }
            break;
        case 64:
            switch (_height) {
                case 48:
                    _geometry = GEOMETRY_64_48;
                    break;
                case 32:
                    _geometry = GEOMETRY_64_32;
                    break;
                default:
                    log_error("For OLED width 64, height must be 32 or 48");
                    _error = true;
                    break;
            }
            break;
        default:
            log_error("OLED width must be 64 or 128");
            _error = true;
    }
}

void OLED::init() {
    if (_error) {
        return;
    }
    log_info("OLED I2C address: " << to_hex(_address) << " width: " << _width << " height: " << _height);
    _oled = new SSD1306_I2C(_address, _geometry, config->_i2c[_i2c_num], 400000);
    _oled->init();

    if (_flip) {
        _oled->flipScreenVertically();
    }
    if (_mirror) {
        _oled->mirrorScreen();
    }
    _oled->setTextAlignment(TEXT_ALIGN_LEFT);

    _oled->clear();

    show((_width == 128) ? bannerLayout128 : bannerLayout64, "FluidNC");

    _oled->display();

    allChannels.registration(this);
    setReportInterval(_report_interval_ms);
}

Error OLED::pollLine(char* line) {
    autoReport();
    return Error::NoData;
}

void OLED::show_state() {
    // 128x64 with five axes needs the top line for status; Arial16 state text
    // plus five 10px rows would not fit (A/B would fall off the screen).
    if (_width == 128 && _height == 64 && Axes::_numberAxis > 3) {
        // Keep the state the same Arial10 size as the CAN text.
        _oled->setFont(ArialMT_Plain_10);
        _oled->setTextAlignment(TEXT_ALIGN_LEFT);
        _oled->drawString(0, 1, _state.c_str());
        return;
    }
    show(stateLayout, _state);
}

void OLED::show_limits(bool probe, const bool* limits) {
    if (_width != 128) {
        return;
    }
    if (_filename.length() != 0) {
        return;
    }
    if (_state == "Alarm") {
        return;
    }
    if (_height == 64 && Axes::_numberAxis > 3) {
        // The compact DRO loop draws all five limit boxes itself.
        return;
    }
    for (axis_t axis = X_AXIS; axis < 3; axis++) {
        draw_checkbox(80, 27 + (axis * 10), 7, 7, limits[axis]);
    }
}
void OLED::show_file() {
    Percent pct = Percent(_percent);
    if (_filename.length() == 0) {
        return;
    }
    if (_state != "Run" && pct == 100) {
        // This handles the case where the system returns to idle
        // but shows one last SD report
        return;
    }
    if (_width == 128) {
        const bool compact = _height == 64 && Axes::_numberAxis > 3;
        if (compact) {
            _oled->setFont(ArialMT_Plain_10);
            _oled->setTextAlignment(TEXT_ALIGN_RIGHT);
            _oled->drawString(127, 1, (std::to_string(pct) + "%").c_str());
        } else {
            show(percentLayout128, std::to_string(pct) + '%');
        }

        _ticker += "-";
        if (_ticker.length() >= 12) {
            _ticker = "-";
        }
        show(tickerLayout, _ticker);

        // Arial16's second line reaches y~51 and collides with the y=45
        // progress bar.  Arial10 keeps two filename lines clear of it.
        wrapped_draw_string(14, _filename, ArialMT_Plain_10);

        _oled->drawProgressBar(0, 45, 120, 10, pct);
    } else {
        show(percentLayout64, std::to_string(pct) + '%');
    }
}
void OLED::show_dro(const float* axes, bool isMpos, bool* limits) {
    if (_state == "Alarm") {
        return;
    }
    if (_width == 128 && _filename.length()) {
        // wide displays will show a progress bar instead of DROs
        return;
    }

    auto n_axis = Axes::_numberAxis;
    char axisVal[20];
    const bool compact = _width == 128 && _height == 64 && n_axis > 3;

    if (!compact) {
        show(limitLabelLayout, "L");
        show(posLabelLayout, isMpos ? "M Pos" : "W Pos");
    }

    _oled->setFont(ArialMT_Plain_10);
    if (compact) {
        // Standard 128x64 yellow/blue panel: 16px yellow header, 48px blue
        // body.  Left column X/Y/Z with limit boxes; right column A/B (no
        // limit switches).  CAN uses the free right cell.
        constexpr int16_t kRowY[3] = { 18, 34, 50 };
        for (axis_t axis = X_AXIS; axis < n_axis; axis++) {
            const bool left = axis < 3;
            const int  row  = left ? int(axis) : int(axis) - 3;
            if (row > 2) continue;
            const int16_t y    = kRowY[row];
            const int16_t x0   = left ? 0 : 68;
            // Values start immediately after "X:"/"A:" instead of being
            // right-aligned, so the row has no large gap after the colon.
            const int16_t valX = left ? 12 : 80;

            std::string axisLabel(Machine::Axes::axisName(axis));
            axisLabel += ":";
            _oled->setTextAlignment(TEXT_ALIGN_LEFT);
            _oled->drawString(x0, y, axisLabel.c_str());

            snprintf(axisVal, sizeof(axisVal), "%.3f", axes[axis]);
            _oled->setTextAlignment(TEXT_ALIGN_LEFT);
            _oled->drawString(valX, y, axisVal);
            if (left) {
                // Track the actual number width so a minus sign moves the
                // limit box with the value instead of leaving a gap.
                int16_t valueWidth = 0;
                for (const char* p = axisVal; *p; ++p) {
                    valueWidth += int16_t(char_width(*p, ArialMT_Plain_10));
                }
                int16_t boxX = valX + valueWidth + 2;
                if (boxX + 7 > 63) boxX = 63 - 7;  // keep clear of A/B column
                draw_checkbox(boxX, y + 3, 7, 7, limits[axis]);
            }
        }
        _oled->display();
        return;
    }

    uint8_t oled_y_pos;
    for (axis_t axis = X_AXIS; axis < n_axis; axis++) {
        oled_y_pos = ((_height == 64) ? 24 : 17) + (axis * 10);

        std::string axis_msg(Machine::Axes::axisName(axis));
        if (_width == 128) {
            axis_msg += ":";
        } else {
            // For small displays there isn't room for separate limit boxes
            // so we put it after the label
            axis_msg += limits[axis] ? "L" : ":";
        }
        _oled->setTextAlignment(TEXT_ALIGN_LEFT);
        _oled->drawString(0, oled_y_pos, axis_msg.c_str());

        _oled->setTextAlignment(TEXT_ALIGN_RIGHT);
        snprintf(axisVal, 20 - 1, "%.3f", axes[axis]);
        _oled->drawString((_width == 128) ? 60 : 63, oled_y_pos, axisVal);
    }
    _oled->display();
}

void OLED::show_radio_info() {
    if (_filename.length()) {
        return;
    }
    if (_width == 128 && _height == 64 && Axes::_numberAxis > 3 && _state != "Alarm") {
        // The compact top line is shared by state and CAN status; the WiFi IP
        // would overwrite the CAN text.  Keep IP only on the Alarm page.
        return;
    }
    if (_width == 128) {
        if (_state == "Alarm") {
            wrapped_draw_string(18, _radio_info, ArialMT_Plain_10);
            wrapped_draw_string(30, _radio_addr, ArialMT_Plain_10);
        } else if (_state != "Run") {
            show(radioAddrLayout, _radio_addr);
        }
    } else {
        if (_state == "Alarm") {
            wrapped_draw_string(10, _radio_info, ArialMT_Plain_10);
            wrapped_draw_string(28, _radio_addr, ArialMT_Plain_10);
        }
    }
}

void OLED::show_can_status() {
#if MAX_N_CAN
    if (_width != 128 || _height != 64) {
        return;
    }
    if (_state == "Run" || _filename.length() != 0) {
        return;
    }
    if (!config || !config->_can) {
        return;
    }
    char msg[24];
    snprintf(msg, sizeof(msg), "CAN %luk", (unsigned long)(config->_can->baud() / 1000));
    if (!config->_can->ready()) {
        strncat(msg, " !", sizeof(msg) - strlen(msg) - 1);
    }
    if (_height == 64 && Axes::_numberAxis > 3) {
        if (_state == "Alarm") {
            return;
        }
        _oled->setFont(ArialMT_Plain_10);
        _oled->setTextAlignment(TEXT_ALIGN_RIGHT);
        // CAN shares the 16px yellow header with the state text.
        _oled->drawString(127, 1, msg);
    } else {
        show(canLayout, msg);
    }
#endif
}

void OLED::show_wifi_mode() {
    if (_width != 128 || _height != 64 || Axes::_numberAxis <= 3 || Axes::_numberAxis > 5) {
        return;
    }
    if (_filename.length() != 0 || _state == "Alarm") {
        return;
    }

    const char* mode      = nullptr;
    bool        connected = false;
    wifi_mode_t wifiMode  = WiFi.getMode();
    if (wifiMode == WIFI_AP_STA) {
        // The right-bottom cell has room for one 3-letter mode plus the icon.
        // Prefer STA when it is actually connected, otherwise show AP.
        wifiMode = WiFi.status() == WL_CONNECTED ? WIFI_STA : WIFI_AP;
    }
    switch (wifiMode) {
        case WIFI_STA:
            mode      = "STA";
            connected = WiFi.status() == WL_CONNECTED;
            break;
        case WIFI_AP:
            mode      = "AP";
            connected = WiFi.softAPgetStationNum() > 0;
            break;
        default:
            return;
    }

    _oled->setFont(ArialMT_Plain_10);
    _oled->setTextAlignment(TEXT_ALIGN_LEFT);
    _oled->drawString(64, 50, "WIFI:");
    _oled->drawString(92, 50, mode);
    if (connected) {
        _oled->drawLine(119, 54, 121, 56);
        _oled->drawLine(121, 56, 126, 51);
    } else {
        _oled->drawLine(119, 51, 126, 58);
        _oled->drawLine(126, 51, 119, 58);
    }
}

void OLED::parse_numbers(std::string s, float* nums, uint8_t maxnums) {
    size_t pos     = 0;
    size_t nextpos = -1;
    size_t i       = 0;
    do {
        if (i >= maxnums) {
            return;
        }
        nextpos  = s.find_first_of(",", pos);
        auto num = s.substr(pos, nextpos - pos);
        string_util::from_float(num, nums[i++]);
        pos = nextpos + 1;
    } while (nextpos != std::string::npos);
}

void OLED::parse_axes(std::string s, float* axes) {
    size_t pos     = 0;
    size_t nextpos = -1;
    axis_t axis    = X_AXIS;
    do {
        nextpos  = s.find_first_of(",", pos);
        auto num = s.substr(pos, nextpos - pos);
        if (axis < MAX_N_AXIS) {
            string_util::from_float(num, axes[axis++]);
        }
        pos = nextpos + 1;
    } while (nextpos != std::string::npos);
}

void OLED::parse_status_report() {
    if (_report.back() == '>') {
        _report.pop_back();
    }
    // Now the string is a sequence of field|field|field
    size_t pos     = 0;
    auto   nextpos = _report.find_first_of("|", pos);
    _state         = _report.substr(pos + 1, nextpos - pos - 1);

    bool probe              = false;
    bool limits[MAX_N_AXIS] = { false };

    float axes[MAX_N_AXIS] = {};
    bool  isMpos = false;
    _filename    = "";
    uint32_t linenum;

    // ... handle it
    while (nextpos != std::string::npos) {
        pos        = nextpos + 1;
        nextpos    = _report.find_first_of("|", pos);
        auto field = _report.substr(pos, nextpos - pos);
        // MPos:, WPos:, Bf:, Ln:, FS:, Pn:, WCO:, Ov:, A:, SD: (ISRs:, Heap:)
        auto colon = field.find_first_of(":");
        auto tag   = field.substr(0, colon);
        auto value = field.substr(colon + 1);
        if (tag == "MPos") {
            // x,y,z,...
            parse_axes(value, axes);
            isMpos = true;
            continue;
        }
        if (tag == "WPos") {
            // x,y,z...
            parse_axes(value, axes);
            isMpos = false;
            continue;
        }
        if (tag == "Bf") {
            // buf_avail,rx_avail
            continue;
        }
        if (tag == "Ln") {
            // n
            string_util::from_decimal(value, linenum);
            continue;
        }
        if (tag == "FS") {
            // feedrate,spindle_speed
            float fs[2];
            parse_numbers(value, fs, 2);  // feed in [0], spindle in [1]
            continue;
        }
        if (tag == "Pn") {
            // PXxYy etc
            for (char const& c : value) {
                switch (c) {
                    case 'P':
                        probe = true;
                        break;
                    case 'X':
                        limits[X_AXIS] = true;
                        break;
                    case 'Y':
                        limits[Y_AXIS] = true;
                        break;
                    case 'Z':
                        limits[Z_AXIS] = true;
                        break;
                    case 'A':
                        limits[A_AXIS] = true;
                        break;
                    case 'B':
                        limits[B_AXIS] = true;
                        break;
                    case 'C':
                        limits[C_AXIS] = true;
                        break;
                }
                continue;
            }
        }
        if (tag == "WCO") {
            // x,y,z,...
            // We do not use the WCO values because the DROs show whichever
            // position is in the status report
            // float wcos[MAX_N_AXIS];
            // auto  wcos = parse_axes(value, wcos);
            continue;
        }
        if (tag == "Ov") {
            // feed_ovr,rapid_ovr,spindle_ovr
            float frs[3];
            parse_numbers(value, frs, 3);  // feed in [0], rapid in [1], spindle in [2]
            continue;
        }
        if (tag == "A") {
            // SCFM
            /* Unused.
            uint8_t spindle = 0;
            bool    flood   = false;
            bool    mist    = false;
            for (char const& c : value) {
                switch (c) {
                    case 'S':
                        spindle = 1;
                        break;
                    case 'C':
                        spindle = 2;
                        break;
                    case 'F':
                        flood = true;
                        break;
                    case 'M':
                        mist = true;
                        break;
                }
            }
            */
            continue;
        }
        if (tag == "SD") {
            auto commaPos = value.find_first_of(",");
            string_util::from_float(value.substr(0, commaPos), _percent);
            _filename = value.substr(commaPos + 1);
            continue;
        }
    }
    _oled->clear();
    show_state();
    show_file();
    show_limits(probe, limits);
    show_dro(axes, isMpos, limits);
    show_radio_info();
    show_can_status();
    show_wifi_mode();
    _oled->display();
}

void OLED::parse_gcode_report() {
    size_t pos     = 0;
    size_t nextpos = _report.find_first_of(":", pos);
    auto   name    = _report.substr(pos, nextpos - pos);
    if (name != "[GC") {
        return;
    }
    pos = nextpos + 1;
    do {
        nextpos  = _report.find_first_of(" ", pos);
        auto tag = _report.substr(pos, nextpos - pos);
        // G80 G0 G1 G2 G3  G38.2 G38.3 G38.4 G38.5
        // G54 .. G59
        // G17 G18 G19
        // G20 G21
        // G90 G91
        // G94 G93
        // M0 M1 M2 M30
        // M3 M4 M5
        // M7 M8 M9
        // M56
        // Tn
        // Fn
        // Sn
        //        if (tag == "G0") {
        //            continue;
        //        }
        pos = nextpos + 1;
    } while (nextpos != std::string::npos);
}

// [MSG:INFO: Connecting to STA:SSID foo]
void OLED::parse_STA() {
    size_t start = strlen("[MSG:INFO: Connecting to STA SSID:");
    _radio_info  = _report.substr(start, _report.size() - start - 1);

    _oled->clear();
    wrapped_draw_string(0, _radio_info, ArialMT_Plain_10);
    _oled->display();
}

// [MSG:INFO: Connected - IP is 192.168.68.134]
void OLED::parse_IP() {
    size_t start = _report.rfind(" ") + 1;
    _radio_addr  = _report.substr(start, _report.size() - start - 1);

    _oled->clear();
    auto fh = font_height(ArialMT_Plain_10);
    wrapped_draw_string(0, _radio_info, ArialMT_Plain_10);
    wrapped_draw_string(fh * 2, _radio_addr, ArialMT_Plain_10);
    _oled->display();
    dwell_ms(_radio_delay, DwellMode::SysSuspend);
}

// [MSG:INFO: AP SSID foo IP 192.168.68.134 mask foo channel foo]
void OLED::parse_AP() {
    size_t start    = strlen("[MSG:INFO: AP SSID ");
    size_t ssid_end = _report.rfind(" IP ");
    size_t ip_end   = _report.rfind(" mask ");
    size_t ip_start = ssid_end + strlen(" IP ");

    _radio_info = "AP: ";
    _radio_info += _report.substr(start, ssid_end - start);
    _radio_addr = _report.substr(ip_start, ip_end - ip_start);

    _oled->clear();
    auto fh = font_height(ArialMT_Plain_10);
    wrapped_draw_string(0, _radio_info, ArialMT_Plain_10);
    wrapped_draw_string(fh * 2, _radio_addr, ArialMT_Plain_10);
    _oled->display();
    dwell_ms(_radio_delay, DwellMode::SysSuspend);
}

void OLED::parse_BT() {
    size_t      start  = strlen("[MSG:INFO: BT Started with ");
    std::string btname = _report.substr(start, _report.size() - start - 1);
    _radio_info        = "BT: ";
    _radio_info += btname.c_str();

    _oled->clear();
    wrapped_draw_string(0, _radio_info, ArialMT_Plain_10);
    _oled->display();
    dwell_ms(_radio_delay, DwellMode::SysSuspend);
}

void OLED::parse_WebUI() {
    size_t      start  = strlen("[MSG:INFO: WebUI: Request from ");
    std::string ipaddr = _report.substr(start, _report.size() - start - 1);

    _oled->clear();
    auto fh = font_height(ArialMT_Plain_10);
    wrapped_draw_string(0, "WebUI from", ArialMT_Plain_10);
    wrapped_draw_string(fh * 2, ipaddr, ArialMT_Plain_10);
    _oled->display();
}

void OLED::parse_report() {
    if (_report.length() == 0) {
        return;
    }
    if (_report.rfind("<", 0) == 0) {
        parse_status_report();
        return;
    }
    if (_report.rfind("[GC:", 0) == 0) {
        parse_gcode_report();
        return;
    }
    if (_report.rfind("[MSG:INFO: Connecting to STA SSID:", 0) == 0) {
        parse_STA();
        return;
    }
    if (_report.rfind("[MSG:INFO: Connected", 0) == 0) {
        parse_IP();
        return;
    }
    if (_report.rfind("[MSG:INFO: AP SSID ", 0) == 0) {
        parse_AP();
        return;
    }
    if (_report.rfind("[MSG:INFO: BT Started with ", 0) == 0) {
        parse_BT();
        return;
    }
    if (_report.rfind("[MSG:INFO: WebUI: Request from ", 0) == 0) {
        parse_WebUI();
        return;
    }
}

// This is how the OLED driver receives channel data
size_t OLED::write(uint8_t data) {
    char c = data;
    if (c == '\r') {
        return 1;
    }
    if (c == '\n') {
        parse_report();
        _report = "";
        return 1;
    }
    _report += c;
    return 1;
}

uint8_t OLED::font_width(font_t font) {
    return ((uint8_t*)font)[0];
}
uint8_t OLED::font_height(font_t font) {
    return ((uint8_t*)font)[1];
}
struct glyph_t {
    uint8_t msb;
    uint8_t lsb;
    uint8_t size;
    uint8_t width;
};
struct xfont_t {
    uint8_t width;
    uint8_t height;
    uint8_t first;
    uint8_t nchars;
    glyph_t glyphs[];
};
size_t OLED::char_width(char c, font_t font) {
    xfont_t* xf    = (xfont_t*)font;
    int16_t  index = c - xf->first;
    if (index < 0 || index >= xf->nchars) return 0;
    return xf->glyphs[index].width;
}

static std::string oled_ascii_text(const std::string& s) {
    // The built-in fonts are ASCII.  Rendering UTF-8 bytes directly can read
    // past the glyph table and shows garbage for SSIDs/filenames; show one
    // '?' per non-ASCII run instead.
    std::string out;
    out.reserve(s.size());
    for (size_t i = 0; i < s.size();) {
        unsigned char c = (unsigned char)s[i];
        if (c < 0x80) {
            out += (c == '\n' || c == '\r' || c == '\t') ? ' ' : char(c);
            ++i;
        } else {
            if ((c & 0xE0) == 0xC0) i += 2;
            else if ((c & 0xF0) == 0xE0) i += 3;
            else if ((c & 0xF8) == 0xF0) i += 4;
            else ++i;
            if (out.empty() || out.back() != '?') out += '?';
        }
    }
    return out;
}

void OLED::wrapped_draw_string(int16_t y, const std::string& s, font_t font) {
    if (y >= _height) return;
    const std::string text = oled_ascii_text(s);
    _oled->setFont(font);
    _oled->setTextAlignment(TEXT_ALIGN_LEFT);

    size_t slen   = text.length();
    size_t swidth = 0;
    size_t i;
    for (i = 0; i < slen && swidth < _width; i++) {
        swidth += char_width(text[i], font);
        if (swidth > _width) {
            break;
        }
    }
    if (swidth < _width) {
        _oled->drawString(0, y, text.c_str());
    } else {
        _oled->drawString(0, y, text.substr(0, i).c_str());
        const int16_t y2 = y + font_height(font) - 1;
        if (y2 < _height) {
            _oled->drawString(0, y2, text.substr(i, slen).c_str());
        }
    }
}

void OLED::draw_checkbox(int16_t x, int16_t y, int16_t width, int16_t height, bool checked) {
    if (checked) {
        _oled->fillRect(x, y, width, height);  // If log.0
    } else {
        _oled->drawRect(x, y, width, height);  // If log.1
    }
}

ConfigurableModuleFactory::InstanceBuilder<OLED> oled_module __attribute__((init_priority(104))) ("oled");
