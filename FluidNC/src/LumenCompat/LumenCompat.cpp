// Copyright (c) 2026 - FluidNC contributors
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

#include "LumenCompat.h"

#include "Config.h"
#include "GCode.h"  // MaxUserDigitalPin
#include "Protocol.h"
#include "System.h"
#include "Uart.h"
#include "Machine/Axes.h"
#if MAX_N_I2C
#    include "Machine/I2CBus.h"
#endif
#include "Machine/MachineConfig.h"
#include "Machine/UserOutputs.h"
#include "Machine/Axes.h"
#include "Machine/Homing.h"
#include "ProcessSettings.h"
#include "Planner.h"
#include "MotionControl.h"

#include <ctype.h>
#include <cstdio>
#include <cstring>
#include <cmath>
#include <cstdlib>

namespace Machine {
    namespace {
        constexpr int kM150Len = 4;
        constexpr int kM106Len = 4;
        constexpr int kM114Len = 4;
        constexpr int kM115Len = 4;
        constexpr int kM204Len = 4;
        constexpr int kM260Len = 4;
        constexpr int kM261Len = 4;
        constexpr int kM400Len = 4;
        constexpr int kM485Len = 4;

        // Photon packet: <to> <from> <packet id> <payload length> <crc> <payload...>
        constexpr size_t kPhotonHeader    = 5;
        constexpr size_t kPhotonMaxPacket = 96;
        constexpr size_t kPhotonMaxPayload = 64;

        bool isCodeBoundary(char c) {
            return c == '\0' || isalpha(uint8_t(c));
        }

        int photonHexDigit(char c) {
            if (c >= '0' && c <= '9') {
                return c - '0';
            }
            if (c >= 'A' && c <= 'F') {
                return c - 'A' + 10;
            }
            if (c >= 'a' && c <= 'f') {
                return c - 'a' + 10;
            }
            return -1;
        }

        // CRC8 used by the Photon protocol.  The CRC byte lives at offset 4,
        // so it is excluded when calculating the checksum.
        uint8_t photonCrc(const uint8_t* data, size_t length) {
            uint16_t crc = 0;
            for (size_t i = 0; i < length; ++i) {
                if (i == 4) {
                    continue;
                }
                crc ^= uint16_t(data[i]) << 8;
                for (int bit = 0; bit < 8; ++bit) {
                    if (crc & 0x8000) {
                        crc ^= uint16_t(0x1070 << 3);
                    }
                    crc <<= 1;
                }
            }
            return uint8_t(crc >> 8);
        }

        const char* photonM485Start(const char* line) {
            const char* p = line;
            if (*p == 'N') {
                ++p;
                while (isdigit(uint8_t(*p))) {
                    ++p;
                }
            }
            return strncmp(p, "M485", kM485Len) == 0 ? p : nullptr;
        }

        // M485's argument is an already-built Photon packet in hexadecimal,
        // including its CRC.  FluidNC collapses whitespace before this layer
        // runs, but accept optional spaces as well.
        bool parseM485Packet(const char* line, uint8_t* packet, size_t& length) {
            const char* p = photonM485Start(line);
            if (!p) {
                return false;
            }
            p += kM485Len;
            while (isspace(uint8_t(*p))) {
                ++p;
            }

            size_t n = 0;
            while (*p && *p != ';' && !isspace(uint8_t(*p))) {
                const int hi = photonHexDigit(p[0]);
                const int lo = p[1] ? photonHexDigit(p[1]) : -1;
                if (hi < 0 || lo < 0) {
                    return false;
                }
                if (n >= kPhotonMaxPacket) {
                    return false;
                }
                packet[n++] = uint8_t((hi << 4) | lo);
                p += 2;
            }

            if (n < kPhotonHeader + 1) {
                return false;
            }
            const size_t payloadLength = packet[3];
            if (payloadLength == 0 || payloadLength > kPhotonMaxPayload) {
                return false;
            }
            if (n != kPhotonHeader + payloadLength) {
                return false;
            }
            if (photonCrc(packet, n) != packet[4]) {
                return false;
            }
            length = n;
            return true;
        }

        // Marlin's Lumen firmware warns for the eight reserved 7-bit I2C addresses
        // (0..7); use the same valid range so a host cannot address a reserved
        // device.
        bool validI2cAddress(int address) {
            return address >= 8 && address <= 127;
        }
    }

    bool LumenCompat::startsWithCode(const char* line, const char* code) {
        size_t len = strlen(code);
        return strncmp(line, code, len) == 0 && isCodeBoundary(line[len]);
    }

    bool LumenCompat::parseParams(const char* line, int offset, int32_t value[26], bool present[26]) {
        for (int i = 0; i < 26; ++i) {
            value[i]   = 0;
            present[i] = false;
        }

        const char* p = line + offset;
        while (*p) {
            if (!isalpha(uint8_t(*p))) {
                return false;
            }
            const int slot = toupper(uint8_t(*p)) - 'A';
            if (slot < 0 || slot >= 26) {
                return false;
            }
            ++p;
            if (!isdigit(uint8_t(*p))) {
                // Marlin allows a bare word to mean 255 (M150 R U B).
                value[slot]   = 255;
                present[slot] = true;
                continue;
            }
            int32_t v = 0;
            while (isdigit(uint8_t(*p))) {
                v = v * 10 + (*p - '0');
                if (v > 1000000) {
                    return false;
                }
                ++p;
            }
            value[slot]   = v;
            present[slot] = true;
        }
        return true;
    }

    // Marlin G4: P is milliseconds, S is seconds and overrides P.
    // FluidNC's native G4 treats P as seconds, so this parser must never let
    // an unparsed line fall through to the native path.  codeLen covers both
    // G4 and G04 spellings.
    static bool parseMarlinDwell(const char* params, int codeLen, int32_t& milliseconds) {
        const char* p = params + codeLen;
        bool hasP = false;
        bool hasS = false;
        double pValue = 0.0;
        double sValue = 0.0;
        while (*p) {
            char code = char(toupper(uint8_t(*p++)));
            if (code != 'P' && code != 'S') {
                return false;
            }
            if (*p == '+') {
                ++p;
            } else if (*p == '-') {
                return false;
            }
            char* end = nullptr;
            double value = strtod(p, &end);
            if (end == p || !std::isfinite(value) || value < 0.0) {
                return false;
            }
            p = end;
            if (code == 'P') {
                pValue = value;
                hasP   = true;
            } else {
                sValue = value;
                hasS   = true;
            }
        }
        // Marlin's S form overrides P when both are present.
        double durationMs = hasS ? sValue * 1000.0 : (hasP ? pValue : 0.0);
        if (!std::isfinite(durationMs) || durationMs < 0.0 || durationMs >= double(INT32_MAX)) {
            return false;
        }
        milliseconds = int32_t(durationMs + 0.5);
        return true;
    }

    // Find a Marlin dwell regardless of an optional line number.  Returns the
    // G-code pointer and the length of G4/G04, or nullptr for G4.1/other codes.
    static const char* findMarlinDwell(const char* line, int& codeLen) {
        const char* p = line;
        if (*p == 'N') {
            ++p;
            while (isdigit(uint8_t(*p))) {
                ++p;
            }
        }
        if (p[0] != 'G' || p[1] == '\0') {
            return nullptr;
        }
        if (p[1] == '4' && (p[2] == '\0' || isalpha(uint8_t(p[2])))) {
            codeLen = 2;
            return p;
        }
        if (p[1] == '0' && p[2] == '4' && (p[3] == '\0' || isalpha(uint8_t(p[3])))) {
            codeLen = 3;
            return p;
        }
        return nullptr;
    }


    void LumenCompat::init() {
        if (_initialized || !_configured) {
            return;
        }
        _initialized = true;

        // Optional Photon feeder bus.  Keep this path completely inactive for
        // existing configurations: _rs485Uart defaults to -1 and no pin or
        // UART is touched unless the user explicitly enables it.
        if (_rs485Uart >= 0) {
            bool ready = config && _rs485Uart >= 1 && _rs485Uart < int(MAX_N_UARTS) && config->_uarts[_rs485Uart];
            if (!ready) {
                log_error("LumenCompat: rs485_uart " << _rs485Uart << " is unavailable");
            } else {
                _rs485 = config->_uarts[_rs485Uart];
                if (!_rs485->configured()) {
                    log_error("LumenCompat: rs485_uart " << _rs485Uart << " is not configured");
                    ready = false;
                } else if (!_rs485->_rts_pin.defined()) {
                    log_error("LumenCompat: rs485_uart " << _rs485Uart << " has no rts_pin for DE");
                    ready = false;
                } else if (_rs485->setHalfDuplex()) {
                    // FluidNC's setHalfDuplex() returns true on error.
                    log_error("LumenCompat: rs485_uart " << _rs485Uart << " setHalfDuplex failed");
                    ready = false;
                }
            }

            // Initialize /RE independently of the UART result so it cannot
            // float and hold the bus in an indeterminate direction.  MAX3078E
            // /RE is active low, so low enables the receiver.
            if (_rs485RePin.defined()) {
                if (_rs485RePin.getAttr().has(Pin::Attr::ActiveLow)) {
                    log_error("LumenCompat: rs485_re_pin must not use :low; polarity is handled in code");
                    ready = false;
                } else if (!_rs485RePin.capabilities().has(Pin::Capabilities::Output)) {
                    log_error("LumenCompat: rs485_re_pin " << _rs485RePin.name() << " is not an output");
                    ready = false;
                } else {
                    _rs485RePin.setAttr(Pin::Attr::Output);
                    _rs485RePin.write(false);
                }
            } else {
                log_info("LumenCompat: no rs485_re_pin; /RE must be tied low or driven externally");
            }

            if (ready) {
                _rs485Ready = true;
                log_info("LumenCompat: Photon feeder bus on uart" << _rs485Uart << " at " << _rs485->_baud << " baud");
            } else {
                _rs485      = nullptr;
                _rs485Ready = false;
            }
        }

        if (_topPin.defined()) {
            if (_top.begin(_topPin, _count)) {
                log_info("LumenCompat: top WS2812 strip on " << _topPin.name() << ", " << int(_count) << " pixels");
            }
        }
        if (_bottomPin.defined()) {
            if (_bottom.begin(_bottomPin, _count)) {
                log_info("LumenCompat: bottom WS2812 strip on " << _bottomPin.name() << ", " << int(_count) << " pixels");
            }
        }

        if (_startupTest) {
            // Match the stock LumenPnP Marlin startup test
            // (NEOPIXEL_STARTUP_TEST then NEOPIXEL2_STARTUP_TEST): each ready
            // strip runs red, green, blue for 500 ms each and then turns off.
            // The stock firmware initializes the two strips sequentially, so
            // two configured strips take 3 s total.
            auto runStrip = [](WS2812Strip& strip) {
                if (!strip.ready()) {
                    return;
                }
                strip.setColor(255, 0, 0);
                strip.show();
                delay(500);
                strip.setColor(0, 255, 0);
                strip.show();
                delay(500);
                strip.setColor(0, 0, 255);
                strip.show();
                delay(500);
                strip.setColor(0, 0, 0);
                strip.show();
            };
            runStrip(_top);
            runStrip(_bottom);
        }
    }

    void LumenCompat::preprocessLine(char* line, size_t size) {
        if (!_configured || !line) {
            return;
        }
        const bool stripA = Axes::_numberAxis <= A_AXIS;
        const bool stripB = Axes::_numberAxis <= B_AXIS;
        if (!stripA && !stripB) {
            return;
        }
        if (line[0] != 'G') {
            return;
        }
        char* p = line + 1;
        int   code = 0;
        while (isdigit(uint8_t(*p))) {
            code = code * 10 + (*p - '0');
            ++p;
        }
        if (code != 0 && code != 1 && code != 92) {
            return;
        }

        char   out[128];
        size_t n = 0;
        p        = line;
        bool removed = false;
        while (*p && n + 1 < sizeof(out)) {
            if (((*p == 'A' && stripA) || (*p == 'B' && stripB))) {
                char* q = p + 1;
                if (*q == '+' || *q == '-') {
                    ++q;
                }
                if (isdigit(uint8_t(*q)) || *q == '.') {
                    // Skip the whole axis word.
                    p = q;
                    while (*p && (isdigit(uint8_t(*p)) || *p == '.')) {
                        ++p;
                    }
                    removed = true;
                    continue;
                }
            }
            out[n++] = *p++;
        }
        out[n] = '\0';
        if (removed && n < size) {
            strncpy(line, out, size);
            line[size - 1] = '\0';
            if (!_abWarned) {
                _abWarned = true;
                log_info("LumenCompat: ignored A/B words (no A/B axes configured)");
            }
        }
    }

    Error LumenCompat::executeLine(const char* line, Channel& channel, bool& handled) {
        handled = false;
        if (!_configured || !line) {
            return Error::Ok;
        }

        // Photon feeder compatibility is opt-in.  When disabled this line is
        // deliberately left unhandled so FluidNC retains its normal M485
        // behavior.
        if (_rs485Uart >= 0 && photonM485Start(line)) {
            handled = true;
            return rs485Command(line, channel);
        }

        int         g4CodeLen = 0;
        const char* g4Line    = findMarlinDwell(line, g4CodeLen);
        if (g4Line) {
            int32_t milliseconds = 0;
            handled = true;
            if (!parseMarlinDwell(g4Line, g4CodeLen, milliseconds)) {
                return Error::InvalidValue;
            }
            mc_dwell(milliseconds);
            return Error::Ok;
        }
        if (startsWithCode(line, "G28") && line[3] != '.') {
        // Marlin/OpenPnP G28 homes; FluidNC G28 moves to the stored G28
        // position.  The Lumen compatibility layer restores the Marlin
        // semantic, including G28 X/Y/Z masks, and blocks until homing ends.
        handled = true;
        return g28Command(line, channel);
    }
    if (startsWithCode(line, "M150")) {
            handled = true;
            return ledCommand(line, kM150Len, channel);
        }
        if (startsWithCode(line, "M106") || startsWithCode(line, "M107")) {
            handled = true;
            return pumpCommand(line, kM106Len, line[2] == '0' && line[3] == '6');
        }
        if (startsWithCode(line, "M114")) {
            handled = true;
            return positionCommand(channel);
        }
        if (startsWithCode(line, "M115")) {
            handled = true;
            return infoCommand(channel);
        }
        if (startsWithCode(line, "M204")) {
            handled = true;
            // The planner acceleration is configured in the machine config.
            // LumenPnP sends M204 T3500 at connect time and then expects ok.
            return Error::Ok;
        }
        if (startsWithCode(line, "M400")) {
            handled = true;
            protocol_buffer_synchronize();
            return Error::Ok;
        }
        if (startsWithCode(line, "M260")) {
            handled = true;
            return i2cSendCommand(line, kM260Len);
        }
        if (startsWithCode(line, "M261")) {
            handled = true;
            return i2cRequestCommand(line, kM261Len, channel);
        }
        return Error::Ok;
    }

    bool LumenCompat::rs485Ready() {
        return _rs485Ready && _rs485 && _rs485->configured();
    }

    // Read one complete Photon response.  A response is addressed to the host
    // (to address 0), has a one-byte payload length at offset 3 and a CRC at
    // offset 4.  Discard non-Photon bytes until a valid packet or timeout is
    // found; this also tolerates a late/echoed byte on the shared bus.
    bool LumenCompat::rs485ReadPacket(uint8_t* packet, size_t& length) {
        if (!_rs485) {
            return false;
        }
        const uint32_t start   = millis();
        const uint32_t timeout = _rs485TimeoutMs;

        auto readByte = [&](uint8_t& value) -> bool {
            while (uint32_t(millis() - start) < timeout) {
                const int c = _rs485->read();
                if (c >= 0) {
                    value = uint8_t(c);
                    return true;
                }
                delay(1);
            }
            return false;
        };

        while (uint32_t(millis() - start) < timeout) {
            uint8_t header[kPhotonHeader];
            if (!readByte(header[0])) {
                break;
            }
            if (header[0] != 0) {
                continue;  // responses are addressed to the host
            }

            bool gotHeader = true;
            for (size_t i = 1; i < kPhotonHeader; ++i) {
                if (!readByte(header[i])) {
                    gotHeader = false;
                    break;
                }
            }
            if (!gotHeader) {
                continue;
            }

            const size_t payloadLength = header[3];
            if (payloadLength == 0 || payloadLength > kPhotonMaxPayload) {
                continue;
            }
            const size_t total = kPhotonHeader + payloadLength;
            if (total > kPhotonMaxPacket) {
                continue;
            }

            memcpy(packet, header, kPhotonHeader);
            bool gotPayload = true;
            for (size_t i = kPhotonHeader; i < total; ++i) {
                if (!readByte(packet[i])) {
                    gotPayload = false;
                    break;
                }
            }
            if (!gotPayload) {
                continue;
            }
            if (photonCrc(packet, total) == packet[4]) {
                length = total;
                return true;
            }
        }
        return false;
    }

    Error LumenCompat::rs485Command(const char* line, Channel& channel) {
        uint8_t request[kPhotonMaxPacket];
        size_t  requestLength = 0;
        if (!parseM485Packet(line, request, requestLength)) {
            // OpenPnP only parses the rs485-reply line.  Keep a malformed
            // command from turning into a G-code alarm/ack deadlock.
            log_info("M485: malformed Photon packet");
            channel.println("rs485-reply: TIMEOUT");
            return Error::Ok;
        }
        if (!rs485Ready()) {
            channel.println("rs485-reply: TIMEOUT");
            return Error::Ok;
        }

        // MAX3078E /RE is active low.  Hold it high while driving DI so the
        // local receiver cannot feed our own frame back into the UART.
        if (_rs485RePin.defined()) {
            _rs485RePin.write(true);
        }
        _rs485->flushRx();

        const size_t written = _rs485->write(request, requestLength);
        bool         txOk    = written == requestLength;
        if (txOk) {
            uint32_t txTimeoutMs = 20;
            if (_rs485->_baud) {
                txTimeoutMs = uint32_t((requestLength * 10ULL * 1000ULL) / _rs485->_baud) + 10;
                if (txTimeoutMs < 20) {
                    txTimeoutMs = 20;
                } else if (txTimeoutMs > 200) {
                    txTimeoutMs = 200;
                }
            }
            txOk = _rs485->flushTxTimed(pdMS_TO_TICKS(txTimeoutMs));
        }
        // Do not add a fixed delay here: a fast feeder response must not have
        // its first byte swallowed by the receive-enable transition.
        if (_rs485RePin.defined()) {
            _rs485RePin.write(false);
        }

        if (!txOk) {
            channel.println("rs485-reply: TIMEOUT");
            return Error::Ok;
        }

        uint8_t response[kPhotonMaxPacket];
        size_t  responseLength = 0;
        if (!rs485ReadPacket(response, responseLength)) {
            channel.println("rs485-reply: TIMEOUT");
            return Error::Ok;
        }

        static const char hex[] = "0123456789ABCDEF";
        channel.print("rs485-reply: ");
        for (size_t i = 0; i < responseLength; ++i) {
            channel.print(hex[response[i] >> 4]);
            channel.print(hex[response[i] & 0x0F]);
        }
        channel.println();
        return Error::Ok;
    }

    Error LumenCompat::ledCommand(const char* line, int codeLen, Channel& channel) {
        int32_t value[26];
        bool    present[26];
        if (!parseParams(line, codeLen, value, present)) {
            log_info("M150: malformed parameters");
            return Error::InvalidValue;
        }
        for (int i = 0; i < 26; ++i) {
            const char c = char('A' + i);
            if (present[i] && !strchr("PRUBWSIK", c)) {
                log_info("M150: unsupported parameter " << c);
                return Error::InvalidValue;
            }
        }

        for (char c : { 'P', 'R', 'U', 'B', 'W' }) {
            if (present[c - 'A'] && (value[c - 'A'] < 0 || value[c - 'A'] > 255)) {
                log_info("M150: " << c << " must be 0..255");
                return Error::InvalidValue;
            }
        }

        const bool hasBrightness = present['P' - 'A'];
        const bool hasStrip      = present['S' - 'A'];
        const bool hasIndex      = present['I' - 'A'];
        const bool keep          = present['K' - 'A'];

        int strip = -1;
        if (hasStrip) {
            if (value['S' - 'A'] < 0 || value['S' - 'A'] > 1) {
                log_info("M150: S must be 0 (bottom) or 1 (top)");
                return Error::InvalidValue;
            }
            strip = value['S' - 'A'];
        }

        int index = -1;
        if (hasIndex) {
            if (value['I' - 'A'] < 0 || value['I' - 'A'] >= int(_count)) {
                log_info("M150: I out of range 0.." << int(_count) - 1);
                return Error::InvalidValue;
            }
            index = value['I' - 'A'];
        }

        const uint8_t brightness = hasBrightness ? uint8_t(value['P' - 'A'] & 0xFF) : 0;
        const bool    hasColor   = present['R' - 'A'] || present['U' - 'A'] || present['B' - 'A'] || present['W' - 'A'];

        bool ledOk = true;
        auto apply = [&](WS2812Strip& target) {
            if (!target.ready() || (strip >= 0 && strip != (&target == &_bottom ? 0 : 1))) {
                return;
            }

            const uint8_t r = present['R' - 'A'] ? uint8_t(value['R' - 'A'] & 0xFF) : 0;
            const uint8_t g = present['U' - 'A'] ? uint8_t(value['U' - 'A'] & 0xFF) : 0;
            const uint8_t b = present['B' - 'A'] ? uint8_t(value['B' - 'A'] & 0xFF) : 0;

            // Stock LumenPnP Marlin treats an omitted P as "keep the
            // current brightness" and an omitted color word as zero.  A
            // brightness-only M150 (for example M150 P0 or M150 P255) therefore
            // writes black at that brightness, matching the reference firmware.
            if (!hasColor && !keep) {
                if (index >= 0) {
                    // M150 I<n> with no color words clears only that pixel.
                    target.setPixel(uint8_t(index), 0, 0, 0);
                    if (hasBrightness) {
                        target.setBrightness(brightness);
                    }
                    if (!target.show()) {
                        ledOk = false;
                    }
                } else if (hasBrightness) {
                    target.setColor(0, 0, 0);
                    target.setBrightness(brightness);
                    if (!target.show()) {
                        ledOk = false;
                    }
                } else {
                    // Bare M150 is Marlin's "all LEDs off".
                    target.setColor(0, 0, 0);
                    if (!target.show()) {
                        ledOk = false;
                    }
                }
                return;
            }

            if (index >= 0) {
                if (keep) {
                    auto old = target.pixel(uint8_t(index));
                    if (!hasColor) {
                        // K with no color words keeps the old pixel unchanged.
                        if (hasBrightness) {
                            target.setBrightness(brightness);
                            if (!target.show()) {
                        ledOk = false;
                    }
                        }
                        return;
                    }
                    target.setPixel(uint8_t(index),
                                    present['R' - 'A'] ? r : old.r,
                                    present['U' - 'A'] ? g : old.g,
                                    present['B' - 'A'] ? b : old.b);
                } else {
                    target.setPixel(uint8_t(index), r, g, b);
                }
            } else if (keep) {
                for (uint8_t i = 0; i < target.count(); ++i) {
                    auto old = target.pixel(i);
                    target.setPixel(i,
                                    present['R' - 'A'] ? r : old.r,
                                    present['U' - 'A'] ? g : old.g,
                                    present['B' - 'A'] ? b : old.b);
                }
            } else {
                target.setColor(r, g, b);
            }

            if (hasBrightness) {
                target.setBrightness(brightness);
            }
            if (!target.show()) {
                ledOk = false;
            }
        };

        if (strip == 0) {
            apply(_bottom);
        } else if (strip == 1) {
            apply(_top);
        } else {
            apply(_bottom);
            apply(_top);
        }

        (void)channel;
        return ledOk ? Error::Ok : Error::InvalidValue;
    }

    Error LumenCompat::pumpCommand(const char* line, int codeLen, bool on) {
        int32_t value[26];
        bool    present[26];
        if (!parseParams(line, codeLen, value, present)) {
            return Error::InvalidValue;
        }
        for (int i = 0; i < 26; ++i) {
            const char c = char('A' + i);
            if (present[i] && !strchr("PS", c)) {
                log_info("M106/M107: unsupported parameter " << c);
                return Error::InvalidValue;
            }
        }

        const int index = present['P' - 'A'] ? value['P' - 'A'] : 0;
        // LumenPnP TPS4H160 outputs: P0=Left_V, P1=Left_P,
        // P2=Right_V, P3=Right_P.  They are switched, not PWM.
        constexpr int LUMEN_OUTPUTS = 4;
        if (index < 0 || index >= LUMEN_OUTPUTS) {
            log_info("M106/M107: P must be 0.." << LUMEN_OUTPUTS - 1);
            return Error::InvalidValue;
        }

        const bool enabled = on && (!present['S' - 'A'] || value['S' - 'A'] != 0);
        if (!config || !config->_userOutputs) {
            log_info("M106/M107: no user_outputs configured");
            return Error::InvalidValue;
        }
        if (!config->_userOutputs->setDigital(size_t(index), enabled)) {
            log_info("M106/M107: output " << index << " is not configured");
            return Error::InvalidValue;
        }
        return Error::Ok;
    }

    Error LumenCompat::positionCommand(Channel& channel) {
        if (!config || !config->_axes) {
            return Error::InvalidValue;
        }
        float* mpos = get_mpos();
        float* wco  = get_wco();
        // Marlin M114 reports the current (work) position, not machine
        // position.  G92 changes the WCO in FluidNC, so subtract it here.
        // The stock LumenPnP regex expects all five of X/Y/Z/A/B; report
        // missing axes as 0.000 until their motors are configured.
        static const char axisLetters[] = "XYZAB";
        for (size_t i = 0; i < 5; ++i) {
            if (i) {
                channel.print(' ');
            }
            channel.print(axisLetters[i]);
            channel.print(':');
            const float value = axis_t(i) < Axes::_numberAxis ? mpos[i] - wco[i] : 0.0f;
            channel.print(value, 3);
        }
        channel.println();
        return Error::Ok;
    }

    Error LumenCompat::infoCommand(Channel& channel) {
        channel.println("FIRMWARE_NAME:FluidNC MACHINE_TYPE:LumenPnP COMPATIBLE PROTOCOL_VERSION:1.0");
        return Error::Ok;
    }

    Error LumenCompat::i2cSendCommand(const char* line, int codeLen) {
#if !MAX_N_I2C
        (void)line;
        (void)codeLen;
        log_info("M260: I2C is not available on this platform");
        return Error::InvalidValue;
#else
        int32_t value[26];
        bool    present[26];
        if (!parseParams(line, codeLen, value, present)) {
            return Error::InvalidValue;
        }
        for (int i = 0; i < 26; ++i) {
            const char c = char('A' + i);
            if (present[i] && !strchr("ABSR", c)) {
                return Error::InvalidValue;
            }
        }
        if (present['R' - 'A']) {
            _i2cLength = 0;
        }

        if (present['A' - 'A']) {
            const int address = value['A' - 'A'];
            if (!validI2cAddress(address)) {
                // Never leave the previous address armed after a rejected A
                // word; the next M260 B/S sequence must not write to the old
                // device.
                _i2cAddress = 0;
                _i2cLength  = 0;
                return Error::InvalidValue;
            }
            _i2cAddress = uint8_t(address);
            _i2cLength  = 0;
        }
        if (present['B' - 'A']) {
            if (!present['A' - 'A'] && _i2cAddress == 0) {
                return Error::InvalidValue;
            }
            if (_i2cLength >= sizeof(_i2cBuffer)) {
                return Error::InvalidValue;
            }
            _i2cBuffer[_i2cLength++] = uint8_t(value['B' - 'A'] & 0xFF);
        }
        if (present['S' - 'A']) {
            if (_i2cBus >= MAX_N_I2C || !config->_i2c[_i2cBus]) {
                log_info("M260: I2C bus " << int(_i2cBus) << " is not configured");
                return Error::InvalidValue;
            }
            const size_t length = _i2cLength;
            int          result = config->_i2c[_i2cBus]->write(_i2cAddress, _i2cBuffer, length);
            _i2cLength = 0;
            if (result != int(length)) {
                // Marlin's M260 completes normally even when the I2C device is
                // absent; OpenPnP waits for "ok" and would otherwise time out
                // during connect (e.g. before the vacuum sensor is soldered).
                log_warn("M260: I2C write to " << int(_i2cAddress) << " failed: " << result);
            }
        }
        return Error::Ok;
#endif
    }

    Error LumenCompat::i2cRequestCommand(const char* line, int codeLen, Channel& channel) {
#if !MAX_N_I2C
        (void)line;
        (void)codeLen;
        (void)channel;
        log_info("M261: I2C is not available on this platform");
        return Error::InvalidValue;
#else
        int32_t value[26];
        bool    present[26];
        if (!parseParams(line, codeLen, value, present) || !present['A' - 'A'] || !present['B' - 'A']) {
            return Error::InvalidValue;
        }
        const int address = value['A' - 'A'];
        const int count   = value['B' - 'A'];
        const int style   = present['S' - 'A'] ? value['S' - 'A'] : 0;
        if (!validI2cAddress(address) || count <= 0 || count > int(sizeof(_i2cBuffer))) {
            return Error::InvalidValue;
        }
        if (_i2cBus >= MAX_N_I2C || !config->_i2c[_i2cBus]) {
            log_info("M261: I2C bus " << int(_i2cBus) << " is not configured");
            return Error::InvalidValue;
        }

        uint8_t data[sizeof(_i2cBuffer)];
        int     result = config->_i2c[_i2cBus]->read(uint8_t(address), data, size_t(count));
        if (result != count) {
            // Marlin's M261 also completes with ok when the I2C device is
            // absent and simply emits no data line.  Returning an error here
            // makes OpenPnP's GcodeDriver wait for a missing ok.
            log_warn("M261: I2C read from " << int(address) << " failed: " << result);
            return Error::Ok;
        }

        if (style == 2 && count <= 2) {
            uint16_t v = 0;
            for (int i = 0; i < count; ++i) {
                v = uint16_t((v << 8) | data[i]);
            }
            channel.print("data:");
            channel.println(v);
        } else if (style == 1) {
            channel.print("data:");
            static const char hex[] = "0123456789ABCDEF";
            for (int i = 0; i < count; ++i) {
                if (i) {
                    channel.print(' ');
                }
                channel.print(hex[data[i] >> 4]);
                channel.print(hex[data[i] & 0x0F]);
            }
            channel.println();
        } else {
            channel.print("data:");
            for (int i = 0; i < count; ++i) {
                channel.print(data[i]);
                if (i + 1 < count) {
                    channel.print(' ');
                }
            }
            channel.println();
        }
        return Error::Ok;
#endif
    }

    Error LumenCompat::g28Command(const char* line, Channel& channel) {
        if (state_is(State::CheckMode)) {
            log_info("G28: homing ignored in check mode");
            return Error::SystemGcLock;
        }
        if (state_is(State::Critical) || state_is(State::ConfigAlarm)) {
            return Error::SystemGcLock;
        }
        std::string axes;
        for (const char* p = line + 3; *p && *p != ';'; ++p) {
            if (isspace(uint8_t(*p))) {
                continue;
            }
            if (isalpha(uint8_t(*p))) {
                axes.push_back(char(toupper(uint8_t(*p))));
            }
            // Marlin G28 has no numeric axis values; ignore digits and
            // anything else, matching its flag-like X/Y/Z words.
        }
        AxisMask mask = 0;
        if (!axes.empty() && !Axes::namesToMask(axes.c_str(), mask)) {
            return Error::InvalidValue;
        }
        Error err = home_axes(mask, channel);
        if (err != Error::Ok) {
            return err;
        }

        // Marlin runs do_move_after_z_homing() only when Z was part of this
        // G28 and was actually homed.  cycle 0 axes are not part of $H/all.
        bool zHomed = false;
        if (mask == Machine::Homing::AllCycles) {
            auto homing = Machine::Axes::_axis[Z_AXIS] ? Machine::Axes::_axis[Z_AXIS]->_homing : nullptr;
            zHomed     = homing && homing->_cycle >= 1;
        } else {
            zHomed = bitnum_is_true(mask, Z_AXIS);
        }
        zHomed = zHomed && Machine::Homing::axis_is_homed(Z_AXIS);
        if (zHomed && _zAfterHoming > 0.0f) {
            return zAfterHomingMove(channel);
        }
        return Error::Ok;
    }

    Error LumenCompat::zAfterHomingMove(Channel& channel) {
        if (sys.abort() || state_is(State::Critical)) {
            return Error::SystemGcLock;
        }
        char line[64];
        snprintf(line, sizeof(line), "G21 G90 G53 G0 Z%.3f F3000", double(_zAfterHoming));
        Error err = gc_execute_line(line, channel);
        if (err != Error::Ok) {
            return err;
        }
        protocol_buffer_synchronize();
        if (sys.abort() || state_is(State::Alarm) || state_is(State::Critical)) {
            return Error::SystemGcLock;
        }
        return Error::Ok;
    }

    void LumenCompat::group(Configuration::HandlerBase& handler) {
        if (handler.handlerType() == Configuration::HandlerType::Parser) {
            _configured = true;
        }
        // @config top_pin
        // @default NO_PIN
        // @tuning per-machine
        // WS2812B data pin for the top camera-light strip.
        handler.item("top_pin", _topPin);

        // @config bottom_pin
        // @default NO_PIN
        // @tuning per-machine
        // WS2812B data pin for the bottom camera-light strip.
        handler.item("bottom_pin", _bottomPin);

        // @config count
        // @default 8
        // @tuning per-machine
        // Number of pixels in each strip (1..8).
        handler.item("count", _count, 1, 8);

        // @config startup_test
        // @default false
        // @tuning typical
        // Run the stock top-then-bottom red/green/blue startup test (1.5 s each).
        handler.item("startup_test", _startupTest);

        // @config z_after_homing_mm
        // @default 31.5
        // @tuning per-machine
        // Marlin Z_AFTER_HOMING.  After G28 homes Z, move to this absolute
        // machine Z before reporting ok.  Set 0 to disable.
        handler.item("z_after_homing_mm", _zAfterHoming, 0.0f, 10000.0f);
#if MAX_N_I2C
        // @config i2c_bus
        // @default 0
        // @tuning per-machine
        // I2C bus used by M260/M261 commands.
        handler.item("i2c_bus", _i2cBus, 0, 1);
#endif

        // @config rs485_uart
        // @default -1
        // @default_note disabled
        // @tuning per-machine
        // UART number for the optional Photon feeder bus.  -1 leaves M485
        // entirely to FluidNC's normal parser.  Use a literal upper bound so
        // the config-doc generator can express it; init() validates the value
        // against MAX_N_UARTS at runtime.
        handler.item("rs485_uart", _rs485Uart, -1, 3);

        // @config rs485_re_pin
        // @default NO_PIN
        // @tuning per-machine
        // Optional MAX3078E /RE output.  Active low: low enables the receiver.
        // Do not spell this pin with :low; the driver handles the polarity.
        handler.item("rs485_re_pin", _rs485RePin);

        // @config rs485_timeout_ms
        // @default 100
        // @tuning per-machine
        // Maximum time to wait for a Photon response.
        handler.item("rs485_timeout_ms", _rs485TimeoutMs, 10, 2000);
    }
}
