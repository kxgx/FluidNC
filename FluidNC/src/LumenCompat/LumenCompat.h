// Copyright (c) 2026 - FluidNC contributors
// Use of this source code is governed by a GPLv3 license that can be found in the LICENSE file.

#pragma once

#include "Config.h"
#include "Configuration/Configurable.h"
#include "Error.h"
#include "Pin.h"
#include "WS2812/WS2812.h"

#include <cstddef>
#include <cstdint>

class Channel;
class Uart;

namespace Machine {
    // Compatibility layer for the G-code subset used by the LumenPnP OpenPnP
    // configuration.  It is deliberately kept outside the normal FluidNC GCode
    // parser so that Marlin-only words such as U (green) and the M150/M106/M260
    // command semantics do not collide with FluidNC's own CAN diagnostic M-codes.
    class LumenCompat : public Configuration::Configurable {
    public:
        LumenCompat() = default;

        void init();
        bool configured() const { return _configured; }

        // Remove A/B words from G0/G1/G92 while the machine has no A/B axes.
        // The stock LumenPnP OpenPnP machine.xml always sends A/B words; this
        // keeps a 3-axis bring-up machine usable.  No-op once A/B exist.
        void preprocessLine(char* line, size_t size);

        // Returns true when this line was consumed by the compatibility layer.
        // The normal GCode parser must then not process it.
        Error executeLine(const char* line, Channel& channel, bool& handled);

        void group(Configuration::HandlerBase& handler) override;

        Pin     _topPin;
        Pin     _bottomPin;
        uint8_t _count       = 8;
        bool    _startupTest = false;
        uint8_t  _i2cBus     = 0;
        // Marlin Z_AFTER_HOMING: absolute Z to move to after G28 homes Z.
        // The stock LumenPnP OpenPnP profile assumes Z=31.5 at home.
        float _zAfterHoming = 31.5f;

        // Optional Photon feeder-bus compatibility.  Disabled by default: a
        // value of -1 means M485 is left to FluidNC's normal parser and no
        // UART or direction pin is claimed.
        int32_t  _rs485Uart      = -1;
        Pin      _rs485RePin;
        int32_t  _rs485TimeoutMs = 100;

    private:
        Error rs485Command(const char* line, Channel& channel);
        bool  rs485ReadPacket(uint8_t* packet, size_t& length);
        bool  rs485Ready();

        Uart* _rs485       = nullptr;
        bool  _rs485Ready  = false;

        Error ledCommand(const char* line, int codeLen, Channel& channel);
        Error pumpCommand(const char* line, int codeLen, bool on);
        Error positionCommand(Channel& channel);
        Error infoCommand(Channel& channel);
        Error i2cSendCommand(const char* line, int codeLen);
        Error i2cRequestCommand(const char* line, int codeLen, Channel& channel);
        Error g28Command(const char* line, Channel& channel);
        Error zAfterHomingMove(Channel& channel);

        static bool startsWithCode(const char* line, const char* code);
        static bool parseParams(const char* line, int offset, int32_t value[26], bool present[26]);

        WS2812Strip _top;
        WS2812Strip _bottom;
        bool        _initialized = false;
        bool        _configured  = false;
        bool        _abWarned    = false;

#if MAX_N_I2C
        uint8_t _i2cAddress = 0;
        uint8_t _i2cBuffer[32];
        size_t  _i2cLength = 0;
#endif
    };
}
