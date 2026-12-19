/*
 * RoboPeak RPLIDAR Driver for Arduino
 * RoboPeak.com
 *
 * Copyright (c) 2014, RoboPeak
 * All rights reserved.
 *
 * (licencja — bez zmian, patrz oryginał)
 */

#include "RPLidar.h"

RPLidar::RPLidar()
    : _bined_serialdev(NULL)
{
    _currentMeasurement.distance = 0;
    _currentMeasurement.angle = 0;
    _currentMeasurement.quality = 0;
    _currentMeasurement.startBit = 0;

    scanMode = SCAN;

    _expressBufferCount = 0;
    _expressBufferIndex = 0;
    _hasPendingPacket = false;
    memset(_pendingPacket, 0, sizeof(_pendingPacket));
    memset(_expressBuffer, 0, sizeof(_expressBuffer));
}

RPLidar::~RPLidar()
{
    end();
}

void RPLidar::begin(HardwareSerial &serialobj, int baudrate)
{
    if (isOpen()) {
        end();
    }
    _bined_serialdev = &serialobj;
    _bined_serialdev->end();
    if (baudrate == 0) {
        _bined_serialdev->begin(RPLIDAR_SERIAL_BAUDRATE);
    } else {
        _bined_serialdev->begin(baudrate);
    }
}

void RPLidar::end()
{
    if (isOpen()) {
        _bined_serialdev->end();
        _bined_serialdev = NULL;
    }
}

bool RPLidar::isOpen()
{
    return _bined_serialdev ? true : false;
}

u_result RPLidar::getHealth(rplidar_response_device_health_t & healthinfo, _u32 timeout)
{
    _u32 currentTs = millis();
    _u32 remainingtime;

    _u8 *infobuf = (_u8 *)&healthinfo;
    _u8 recvPos = 0;

    rplidar_ans_header_t response_header;
    u_result ans;

    if (!isOpen()) return RESULT_OPERATION_FAIL;

    if (IS_FAIL(ans = _sendCommand(RPLIDAR_CMD_GET_DEVICE_HEALTH, NULL, 0))) {
        return ans;
    }

    if (IS_FAIL(ans = _waitResponseHeader(&response_header, timeout))) {
        return ans;
    }

    if (response_header.type != RPLIDAR_ANS_TYPE_DEVHEALTH) {
        return RESULT_INVALID_DATA;
    }

    if (response_header.size < sizeof(rplidar_response_device_health_t)) {
        return RESULT_INVALID_DATA;
    }

    while ((remainingtime = millis() - currentTs) <= timeout) {
        if (!_bined_serialdev->available()) continue;
        int currentbyte = _bined_serialdev->read();
        if (currentbyte < 0) continue;

        infobuf[recvPos++] = currentbyte;

        if (recvPos == sizeof(rplidar_response_device_health_t)) {
            return RESULT_OK;
        }
    }
    return RESULT_OPERATION_TIMEOUT;
}
//
// u_result RPLidar::getSampleRate(rplidar_response_sample_rate_t & info, _u32 timeout)
// {
//     _u32 currentTs = millis();
//     _u32 remainingtime;
//
//     _u8 *infobuf = (_u8 *)&info;
//     _u8 recvPos = 0;
//
//     rplidar_ans_header_t response_header;
//     u_result ans;
//
//     if (!isOpen()) return RESULT_OPERATION_FAIL;
//
//     if (IS_FAIL(ans = _sendCommand(RPLIDAR_CMD_GET_SAMPLERATE, NULL, 0))) {
//         return ans;
//     }
//
//     if (IS_FAIL(ans = _waitResponseHeader(&response_header, timeout))) {
//         return ans;
//     }
//
//     if (response_header.type != RPLIDAR_ANS_TYPE_SAMPLERATE) {
//         return RESULT_INVALID_DATA;
//     }
//
//     if (response_header.size < sizeof(rplidar_response_sample_rate_t)) {
//         return RESULT_INVALID_DATA;
//     }
//
//     while ((remainingtime = millis() - currentTs) <= timeout) {
//         if (!_bined_serialdev->available()) continue;
//         int currentbyte = _bined_serialdev->read();
//         if (currentbyte < 0) continue;
//
//         infobuf[recvPos++] = currentbyte;
//
//         if (recvPos == sizeof(rplidar_response_sample_rate_t)) {
//             return RESULT_OK;
//         }
//     }
//
//     return RESULT_OPERATION_TIMEOUT;
// }

u_result RPLidar::getDeviceInfo(rplidar_response_device_info_t & info, _u32 timeout)
{
    _u8 recvPos = 0;
    _u32 currentTs = millis();
    _u32 remainingtime;
    _u8 *infobuf = (_u8*)&info;
    rplidar_ans_header_t response_header;
    u_result ans;

    if (!isOpen()) return RESULT_OPERATION_FAIL;

    if (IS_FAIL(ans = _sendCommand(RPLIDAR_CMD_GET_DEVICE_INFO, NULL, 0))) {
        return ans;
    }

    if (IS_FAIL(ans = _waitResponseHeader(&response_header, timeout))) {
        return ans;
    }

    if (response_header.type != RPLIDAR_ANS_TYPE_DEVINFO) {
        return RESULT_INVALID_DATA;
    }

    if (response_header.size < sizeof(rplidar_response_device_info_t)) {
        return RESULT_INVALID_DATA;
    }

    while ((remainingtime = millis() - currentTs) <= timeout) {
        if (!_bined_serialdev->available()) continue;
        int currentbyte = _bined_serialdev->read();
        if (currentbyte < 0) continue;

        infobuf[recvPos++] = currentbyte;

        if (recvPos == sizeof(rplidar_response_device_info_t)) {
            return RESULT_OK;
        }
    }

    return RESULT_OPERATION_TIMEOUT;
}

u_result RPLidar::stop()
{
    if (!isOpen()) return RESULT_OPERATION_FAIL;
    u_result ans = _sendCommand(RPLIDAR_CMD_STOP, NULL, 0);
    _expressBufferCount = 0;
    _expressBufferIndex = 0;
    _hasPendingPacket = false;
    return ans;
}

u_result RPLidar::startScan(SCAN_MODE scan_mode, _u32 timeout)
{
    u_result ans;

    if (!isOpen()) return RESULT_OPERATION_FAIL;

    stop();
    delay(2);

    // --- KLUCZOWA POPRAWKA: bez tego waitPoint() ignoruje tryb EXPRESS ---
    scanMode = scan_mode;

    _expressBufferCount = 0;
    _expressBufferIndex = 0;
    _hasPendingPacket = false;

    if (scan_mode == EXPRESS) {
        _u8 payload[5] = { 0x00, 0x00, 0x00, 0x00, 0x00 };
        ans = _sendCommand(RPLIDAR_CMD_EXPRESS_SCAN, payload, 5);
    } else {
        ans = _sendCommand(RPLIDAR_CMD_SCAN, NULL, 0);
    }
    if (IS_FAIL(ans)) return ans;

    rplidar_ans_header_t response_header;
    if (IS_FAIL(ans = _waitResponseHeader(&response_header, timeout))) {
        return ans;
    }

    if (scan_mode == EXPRESS) {
        if (response_header.type != RPLIDAR_ANS_TYPE_MEASUREMENT_EXPRESS) {
            return RESULT_INVALID_DATA;
        }
        if (response_header.size < RPLIDAR_EXPRESS_LEGACY_PACKET_SIZE) {
            return RESULT_INVALID_DATA;
        }
    } else {
        if (response_header.type != RPLIDAR_ANS_TYPE_MEASUREMENT) {
            return RESULT_INVALID_DATA;
        }
        if (response_header.size < sizeof(rplidar_response_measurement_node_t)) {
            return RESULT_INVALID_DATA;
        }
    }

    return RESULT_OK;
}

u_result RPLidar::waitPoint(_u32 timeout)
{
    if (scanMode == EXPRESS) {
        if (_expressBufferIndex >= _expressBufferCount) {
            _expressBufferCount = 0;
            _expressBufferIndex = 0;
            u_result ans = _ensureExpressBuffer(timeout);
            if (IS_FAIL(ans)) return ans;
        }

        _currentMeasurement = _expressBuffer[_expressBufferIndex++];
        return RESULT_OK;
    } else {
        _u32 currentTs = millis();
        _u32 remainingtime;
        rplidar_response_measurement_node_t node;
        _u8 *nodebuf = (_u8*)&node;
        _u8 recvPos = 0;

        while ((remainingtime = millis() - currentTs) <= timeout) {
            if (!_bined_serialdev->available()) {
                continue;
            }
            int currentbyte = _bined_serialdev->read();
            if (currentbyte < 0) continue;

            switch (recvPos) {
                case 0: {
                    _u8 tmp = (currentbyte >> 1);
                    if ((tmp ^ currentbyte) & 0x1) {
                        // pass
                    } else {
                        continue;
                    }
                } break;
                case 1: {
                    if (currentbyte & RPLIDAR_RESP_MEASUREMENT_CHECKBIT) {
                        // pass
                    } else {
                        recvPos = 0;
                        continue;
                    }
                } break;
            }
            nodebuf[recvPos++] = currentbyte;

            if (recvPos == sizeof(rplidar_response_measurement_node_t)) {
                _currentMeasurement.distance = node.distance_q2 / 4.0f;
                _currentMeasurement.angle = (node.angle_q6_checkbit >> RPLIDAR_RESP_MEASUREMENT_ANGLE_SHIFT) / 64.0f;
                _currentMeasurement.quality = (node.sync_quality >> RPLIDAR_RESP_MEASUREMENT_QUALITY_SHIFT);
                _currentMeasurement.startBit = (node.sync_quality & RPLIDAR_RESP_MEASUREMENT_SYNCBIT);
                return RESULT_OK;
            }
        }
        return RESULT_OPERATION_TIMEOUT;
    }
}

u_result RPLidar::_ensureExpressBuffer(_u32 timeout)
{
    _u32 currentTs = millis();
    _u32 remainingtime;

    while (_expressBufferCount == 0) {
        remainingtime = millis() - currentTs;
        if (remainingtime > timeout) return RESULT_OPERATION_TIMEOUT;

        _u8 newPacket[RPLIDAR_EXPRESS_LEGACY_PACKET_SIZE];
        u_result ans = _readExpressRawPacket(newPacket, timeout - remainingtime);
        if (IS_FAIL(ans)) return ans;

        if (_hasPendingPacket) {
            _decodeExpressPoints(_pendingPacket, newPacket);
            _expressBufferCount = RPLIDAR_EXPRESS_BUFFER_SIZE;
            _expressBufferIndex = 0;
        }

        memcpy(_pendingPacket, newPacket, RPLIDAR_EXPRESS_LEGACY_PACKET_SIZE);
        _hasPendingPacket = true;
    }
    return RESULT_OK;
}

u_result RPLidar::_readExpressRawPacket(_u8 * packet, _u32 timeout)
{
    _u32 currentTs = millis();
    _u32 remainingtime;
    _u8 recvPos = 0;

    while ((remainingtime = millis() - currentTs) <= timeout) {
        if (!_bined_serialdev->available()) continue;
        int currentbyte = _bined_serialdev->read();
        if (currentbyte < 0) continue;

        switch (recvPos) {
            case 0:
                if (currentbyte == 0xA5) {
                    packet[recvPos++] = (uint8_t)currentbyte;
                }
                break;
            case 1:
                if (currentbyte == 0x5A) {
                    packet[recvPos++] = (uint8_t)currentbyte;
                } else {
                    recvPos = 0;
                }
                break;
            default:
                packet[recvPos++] = (uint8_t)currentbyte;
                if (recvPos == RPLIDAR_EXPRESS_LEGACY_PACKET_SIZE) {
                    return RESULT_OK;
                }
                break;
        }
    }

    return RESULT_OPERATION_TIMEOUT;
}

void RPLidar::_decodeExpressPoints(const _u8 * current, const _u8 * next)
{
    _u16 start_angle_q6 = (_u16)current[2] | (((_u16)current[3] & 0x7F) << 8);
    _u16 next_angle_q6  = (_u16)next[2] | (((_u16)next[3] & 0x7F) << 8);

    bool newScanFlag = (current[3] & 0x80) != 0;

    float omega_i = (float)start_angle_q6 / 64.0f;
    float omega_next = (float)next_angle_q6 / 64.0f;

    float diff = omega_next - omega_i;
    if (diff < 0.0f) diff += 360.0f;
    float step = diff / 32.0f;

    for (int i = 0; i < RPLIDAR_EXPRESS_LEGACY_CABIN_COUNT; i++) {
        const _u8 *c = &current[4 + i * 5];

        _u16 d1 = ((_u16)(c[0] & 0x3F)) | ((_u16)c[1] << 6);
        _u16 d2 = ((_u16)(c[2] & 0x3F)) | ((_u16)c[3] << 6);

        int8_t dt1 = (int8_t)((((c[0] >> 6) & 0x03) << 4) | ((c[4] >> 4) & 0x0F));
        int8_t dt2 = (int8_t)((((c[2] >> 6) & 0x03) << 4) | (c[4] & 0x0F));
        if (dt1 & 0x20) dt1 |= 0xC0;
        if (dt2 & 0x20) dt2 |= 0xC0;

        int k1 = 2 * i + 1;
        int k2 = 2 * i + 2;

        float theta1 = omega_i + step * (float)k1 - ((float)dt1 / 8.0f);
        float theta2 = omega_i + step * (float)k2 - ((float)dt2 / 8.0f);

        while (theta1 < 0.0f)    theta1 += 360.0f;
        while (theta1 >= 360.0f) theta1 -= 360.0f;
        while (theta2 < 0.0f)    theta2 += 360.0f;
        while (theta2 >= 360.0f) theta2 -= 360.0f;

        _expressBuffer[2 * i].distance     = (float)d1;
        _expressBuffer[2 * i].angle        = theta1;
        _expressBuffer[2 * i].quality      = 0;
        _expressBuffer[2 * i].startBit     = (newScanFlag && i == 0);

        _expressBuffer[2 * i + 1].distance = (float)d2;
        _expressBuffer[2 * i + 1].angle    = theta2;
        _expressBuffer[2 * i + 1].quality  = 0;
        _expressBuffer[2 * i + 1].startBit = false;
    }
}

u_result RPLidar::_sendCommand(_u8 cmd, const void * payload, size_t payloadsize)
{
    rplidar_cmd_packet_t pkt_header;
    rplidar_cmd_packet_t * header = &pkt_header;
    _u8 checksum = 0;

    if (payloadsize && payload) {
        cmd |= RPLIDAR_CMDFLAG_HAS_PAYLOAD;
    }

    header->syncByte = RPLIDAR_CMD_SYNC_BYTE;
    header->cmd_flag = cmd;

    _bined_serialdev->write((uint8_t *)header, 2);

    if (cmd & RPLIDAR_CMDFLAG_HAS_PAYLOAD) {
        checksum ^= RPLIDAR_CMD_SYNC_BYTE;
        checksum ^= cmd;
        checksum ^= (payloadsize & 0xFF);

        for (size_t pos = 0; pos < payloadsize; ++pos) {
            checksum ^= ((_u8 *)payload)[pos];
        }

        _u8 sizebyte = payloadsize;
        _bined_serialdev->write((uint8_t *)&sizebyte, 1);
        _bined_serialdev->write((uint8_t *)payload, sizebyte);
        _bined_serialdev->write((uint8_t *)&checksum, 1);
    }

    return RESULT_OK;
}

u_result RPLidar::_waitResponseHeader(rplidar_ans_header_t * header, _u32 timeout)
{
    _u8 recvPos = 0;
    _u32 currentTs = millis();
    _u32 remainingtime;
    _u8 *headerbuf = (_u8*)header;

    while ((remainingtime = millis() - currentTs) <= timeout) {
        if (!_bined_serialdev->available()) continue;
        int currentbyte = _bined_serialdev->read();
        if (currentbyte < 0) continue;

        switch (recvPos) {
        case 0:
            if (currentbyte != RPLIDAR_ANS_SYNC_BYTE1) {
                continue;
            }
            break;
        case 1:
            if (currentbyte != RPLIDAR_ANS_SYNC_BYTE2) {
                recvPos = 0;
                continue;
            }
            break;
        }
        headerbuf[recvPos++] = currentbyte;

        if (recvPos == sizeof(rplidar_ans_header_t)) {
            return RESULT_OK;
        }
    }

    return RESULT_OPERATION_TIMEOUT;
}