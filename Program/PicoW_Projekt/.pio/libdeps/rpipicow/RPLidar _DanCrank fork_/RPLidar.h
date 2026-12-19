/*
 * RoboPeak RPLIDAR Driver for Arduino
 * RoboPeak.com
 * 
 * Copyright (c) 2014, RoboPeak 
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification, 
 * are permitted provided that the following conditions are met:
 *
 * 1. Redistributions of source code must retain the above copyright notice, 
 *    this list of conditions and the following disclaimer.
 *
 * 2. Redistributions in binary form must reproduce the above copyright notice, 
 *    this list of conditions and the following disclaimer in the documentation 
 *    and/or other materials provided with the distribution.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS" AND ANY 
 * EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE IMPLIED WARRANTIES 
 * OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT 
 * SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, 
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT 
 * OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) 
 * HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR 
 * TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, 
 * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 */

#pragma once

#include "Arduino.h"
#include "inc/rptypes.h"
#include "inc/rplidar_cmd.h"

enum SCAN_MODE {
    SCAN,
    EXPRESS,
  };

typedef struct _rplidar_response_sample_rate_t {
    _u16  std_sample_duration_us;
    _u16  express_sample_duration_us;
} __attribute__((packed)) rplidar_response_sample_rate_t;

struct RPLidarMeasurement
{
    float distance;
    float angle;
    uint8_t quality;
    bool  startBit;
};
class RPLidar
{
public:
    enum {
        RPLIDAR_SERIAL_BAUDRATE = 115200,
        RPLIDAR_DEFAULT_TIMEOUT = 500,
    };

    SCAN_MODE scanMode = SCAN;

    RPLidar();
    ~RPLidar();

    void begin(HardwareSerial &serialobj, int baudrate = 0);
    void end();
    bool isOpen();

    u_result getHealth(rplidar_response_device_health_t & healthinfo,
                       _u32 timeout = RPLIDAR_DEFAULT_TIMEOUT);
    u_result getSampleRate(rplidar_response_device_info_t & info,
                           _u32 timeout = RPLIDAR_DEFAULT_TIMEOUT);
    u_result getDeviceInfo(rplidar_response_device_info_t & info,
                           _u32 timeout = RPLIDAR_DEFAULT_TIMEOUT);

    u_result stop();
    u_result startScan(SCAN_MODE scan_mode, _u32 timeout = RPLIDAR_DEFAULT_TIMEOUT * 2);
    u_result waitPoint(_u32 timeout = RPLIDAR_DEFAULT_TIMEOUT);

    const RPLidarMeasurement & getCurrentPoint()
    {
        return _currentMeasurement;
    }

protected:
    u_result _sendCommand(_u8 cmd, const void * payload, size_t payloadsize);
    u_result _waitResponseHeader(rplidar_ans_header_t * header, _u32 timeout);

    // --- EXPRESS ---
    u_result _ensureExpressBuffer(_u32 timeout);
    u_result _readExpressRawPacket(_u8 * packet, _u32 timeout);
    void     _decodeExpressPoints(const _u8 * current, const _u8 * next);

protected:
    HardwareSerial * _bined_serialdev;
    RPLidarMeasurement _currentMeasurement;

    // --- Bufor dla trybu EXPRESS ---
    RPLidarMeasurement _expressBuffer[RPLIDAR_EXPRESS_BUFFER_SIZE];
    uint8_t _expressBufferCount;   // ile punktów w buforze
    uint8_t _expressBufferIndex;   // następny do odczytu

    // Ostatnio odebrany pakiet (oczekuje na następny, żeby policzyć kąty)
    _u8     _pendingPacket[RPLIDAR_EXPRESS_LEGACY_PACKET_SIZE];
    bool    _hasPendingPacket;
};