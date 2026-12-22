#include <Arduino.h>
#include <vector>
#include "HWCDC.h"
#include "driver/twai.h"
#include <driver/gpio.h>
#include "drive_mode.h"
#include "ui_manager.h"
#include "CAN_manager.h"
#include "globals.h"
#include "connection_manager.h"
#include "data_container.h"



void CAN_start(int version) // arg is board version, some pins change between the 2
{   gpio_num_t GPIO_TX;
    gpio_num_t GPIO_RX;
    gpio_num_t CAN_enable;
    GPIO_TX = (version == 1) ? GPIO_NUM_8 : GPIO_NUM_13;
    GPIO_RX = (version == 1) ? GPIO_NUM_9 : GPIO_NUM_12;
    CAN_enable = (version == 1) ? GPIO_NUM_7 : GPIO_NUM_1;
    GPIO_OUTPUT_SET(CAN_enable, 0);
    delay(150);
////////
    // Changed from TWAI_MODE_LISTEN_ONLY to TWAI_MODE_NORMAL so the ESP32 can
    // transmit UDS 0x22 requests (0x6F1) and ISO-TP Flow Control frames (0x30)
    // when 0x999 DID logging is active. Nothing is transmitted while 0x999 is off.
    twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(GPIO_TX, GPIO_RX, TWAI_MODE_NORMAL);
////////
    g_config.rx_queue_len = 64;
    twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();

    // Install TWAI driver
    twai_driver_install(&g_config, &t_config, &f_config);
    // Start TWAI driver
    twai_start(); 
}

void CANUpdate(uint32_t frameID,
               const uint8_t *frame,   // raw pointer to payload
               uint8_t         len,    // DLC (0–8)
               bool            extd,   // add the ext-ID flag 
               VehicleData&    data){    

    int x = 0;
    int calc = 0;
    int value = 0;
    uint16_t raw = 0;
    float val = 0;
    float brake2;
    
    

    switch (frameID)
    { 
        case gearID:
            data.gear = (frame[5] & 0x0F) - 4; // gear, 4-bit 50Hz
            x = frame[2] << 8 | (frame[1]);
            data.tachometer = round(x * 0.622); // 16-bit value, 0-65536
            break;

        case temps:
            data.water_temp = frame[4] - 48; // 8-bit value, 0-255 water
            data.oil_temp = frame[5] - 48; // 8-bit value, 0-255 oil
            break;

        case rpmID: // 16bit 
            x = frame[6] << 8 | (frame[5]);
            data.rpm = round(x / 4); // 16-bit value, 0-65536
            x = ((frame[3] << 8) | frame[2]) & 0x0FFF;
            data.torque_E = x / 2 -1023.5; // engine torque in N-m
            x = (((frame[4] << 8) | frame[3]) >> 4) & 0x0FFF;
            data.torque_G = x / 2 -1023.5; // gearbox torque in N-m
            break;
            
        case gearTemp:
            data.gearbox_temp = frame[1] - 40; // 8-bit, 1Hz or on gear change
            break;

        case lightID: 
            data.illumination = frame[0]; //254 means interior lighting is off/daylight. Use full brightness
            break;

        case throttleID: //pedal position, 12 bit 100Hz
            calc = (frame[4] | (frame[5] << 8)); // 12-bit value, 0-4096
            calc &= 0x0FFF;
            data.throttle = calc/40; // convert to 0-100 u8_t value
            if (data.throttle == 1) data.throttle = 0;
            break;

        case modeID: //drive mode, 1Hz/subscription
            if (frame[4] == 0x14 || frame[4] == 0x24) 
            {
                data.modeData = 0x14; // invalid mode
            }
            else 
            {
                data.modeData = frame[4];
            }
            break;

        case shiftMode:
            data.shift_Mode = frame[2];
            break;

        case speedID:
            data.speed = (frame[3] << 8 | frame[2]) / 103.0f;
            if (settings.tireType == 0) data.speed = data.speed * 0.97f;
            break;

        
        case cruiseID:
            data.ToggleUp       = false;
            data.ToggleUpUp     = false;
            data.ToggleDown     = false;
            data.ToggleDownDown = false;
            data.crz_neutral = false;
            switch (frame[3])
            {
                case 0x01: data.ToggleUp        = true; break;
                case 0x02: data.ToggleUpUp      = true; break;
                case 0x05: data.ToggleDown      = true; break;
                case 0x06: data.ToggleDownDown  = true; break;
                default:   data.crz_neutral     = true; break;
            }
            break;

        case cruiseStatus: //0xE0 = off, 0x28 = on, 0x2A = set
            data.crzOn = frame[2] == 0xE0? false : true;
            data.crzSet =frame[2] == 0x2A? true : false;  // currently unused
            break;

        case ethanolID:
            data.ethContent = frame[0]; // %
            data.fuelTemp   = frame[1] - 40; // in °C
            break;

        case accel_yID:
            raw = (frame[3] << 8 | frame[2]) ;
            val = raw / 500.0f - 65.0f;
            data.accel_y = val/9.81f; // in g
            if (fabsf(data.accel_y) < 0.02f) data.accel_y = 0.0f; // deadband filter
            break;

        case accel_xID:
            raw = (frame[3] << 8 | frame[2]); // in m/s²
            val = raw / 500.0f - 65.0f;
            data.accel_x = val/9.81f; // in g
            if (fabsf(data.accel_x) < 0.02f) data.accel_x = 0.0f; // deadband filter

            break;

        case gyroID:
            data.gyro = (frame[3] << 8 | frame[2]) * 0.005 - 163.84; // in degrees/s
            break;

        case brakeID:
            if (!data.brakeOn) { // brake is off, brake value should be 0
                data.brake = 0; 
                break;
            } 
            
            value = (frame[3] << 8 | frame[2]);
            data.brake = (32000-value) / 70;
            prevData.brake  = data.brake;
            data.brake = (data.brake <= 1) ? 0 : data.brake;
            break;

        case brakeOnID:
            data.brakeOn = (frame[6] == 0x30)? false : true;
            break;

        case Atmos_ID:
            data.ambient_mBar = frame[0] * 2 + 598;
            break;

        case fuelInfo_ID:
            data.DTE = (frame[7] << 8 | frame[6]) / 16.0f; 
            data.odom = ((uint32_t)(frame[2] & 0x0F) << 16) | ((uint32_t)frame[1] << 8) |  (uint32_t)frame[0];
            break;
    }
}

void setAlerts(VehicleData& CANdata, Alerts& alerts, Settings& settings ) {
    alerts.oilWarning = (CANdata.oil_temp > settings.oil_warning_temp)? true : false;
    alerts.coolWarning = (CANdata.water_temp > settings.coolant_warning_temp)? true : false;
    alerts.coldEngine = (CANdata.oil_temp < 75)? true : false;
    alerts.shiftLight = (CANdata.rpm > settings.shiftLightRPM)? true : false;
    alerts.lightsOn = (CANdata.illumination == 0xFE)? false : true;
}

////////
// ============================================================================
// DME UDS / ISO-TP Multi-DID Polling Implementation
// ============================================================================
// How ISO-TP (ISO 15765-2) with BMW extended addressing works here:
//   Byte 0 is always the target ECU address (0x12 = DME when sending, 0xF1 = Tester when receiving).
//   Byte 1 upper nibble is the frame type (PCI):
//     0x0x = Single Frame       (payload fits in <= 6 bytes)
//     0x1x = First Frame        (starts a multi-frame message; 12-bit total length)
//     0x2x = Consecutive Frame  (carries the next 6 bytes; lower nibble = seq 1..15, wrapping to 0)
//     0x3x = Flow Control       (tells the sender to continue sending Consecutive Frames)

// Private TX ISO-TP state (used when sending a 3+ DID 0x22 request)
static uint8_t  txPayload[32];
static uint16_t txTotalLen     = 0;
static uint16_t txSentLen      = 0;
static uint8_t  txNextSeq      = 1;
static bool     waitingForTxFc = false;

// Private RX ISO-TP reassembly state (used when receiving a multi-frame 0x62 reply)
static uint8_t  rxBuf[64];
static uint16_t rxExpectedLen  = 0;
static uint16_t rxReceivedLen  = 0;
static uint8_t  rxNextSeq      = 1;

// Event-driven timing & bus-collision safety state
static DmePollState dmeState          = DME_POLL_IDLE;
static uint32_t     reqStartMs        = 0;
static uint32_t     lastCycleDoneMs   = 0;
static uint32_t     lastExternal6F1Ms = 0;
static uint32_t     lastDmeDebugMs    = 0; // Throttles error/timeout debug prints so Serial isn't flooded

// Helper to translate common UDS Negative Response Codes (NRC) into readable text
static const char* getNrcName(uint8_t nrc) {
    switch (nrc) {
        case 0x10: return "GeneralReject";
        case 0x11: return "ServiceNotSupported";
        case 0x12: return "SubFunctionNotSupported";
        case 0x13: return "IncorrectMsgLength (try fewer DIDs)";
        case 0x22: return "ConditionsNotCorrect";
        case 0x31: return "RequestOutOfRange (unsupported DID)";
        case 0x33: return "SecurityAccessDenied";
        case 0x7E: return "SubFuncNotSupportedInSession";
        case 0x7F: return "ServiceNotSupportedInSession";
        default:   return "Unknown";
    }
}

void resetDmePolling() {
    dmeState       = DME_POLL_IDLE;
    waitingForTxFc = false;
    rxExpectedLen  = 0;
    rxReceivedLen  = 0;
    txTotalLen     = 0;
    txSentLen      = 0;
    txNextSeq      = 1;
    rxNextSeq      = 1;
}

void noteExternalDmeTraffic() {
    // Another tool (ISTA, MHD, BM3, etc.) is talking on 0x6F1.
    // Record the timestamp so we stay quiet for 5 seconds and abort any active cycle.
    lastExternal6F1Ms = millis();
    if (dmeState != DME_POLL_IDLE || waitingForTxFc || rxExpectedLen > 0) {
        resetDmePolling();
    }
}

void sendPendingTxConsecutiveFrames(uint8_t blockSize, uint8_t stMin) {
    uint8_t framesSent = 0;
    while (txSentLen < txTotalLen) {
        twai_message_t cf = {};
        cf.identifier       = UDS_REQ_ID;
        cf.data_length_code = 8;
        cf.data[0]          = DME_ADDR;
        cf.data[1]          = 0x20 | (txNextSeq & 0x0F); // Consecutive Frame PCI + sequence counter
        txNextSeq           = (txNextSeq + 1) & 0x0F;

        uint16_t rem    = txTotalLen - txSentLen;
        uint16_t toCopy = (rem > 6) ? 6 : rem; // Max 6 payload bytes per frame (byte 0=addr, byte 1=PCI)
        memcpy(&cf.data[2], &txPayload[txSentLen], toCopy);
        txSentLen += toCopy;

        twai_transmit(&cf, pdMS_TO_TICKS(5));
        framesSent++;

        // Respect separation time (STmin, in ms) requested by the DME
        if (stMin > 0 && stMin <= 0x7F) delay(stMin);
        // Stop early if the DME requested a finite Block Size (0 means send all)
        if (blockSize > 0 && framesSent >= blockSize) break;
    }

    if (txSentLen >= txTotalLen) {
        waitingForTxFc = false;
    }
}

void sendMultiDidRequest() {
    // Build UDS ReadDataByIdentifier (0x22) payload: [0x22, DID0_H, DID0_L, DID1_H, DID1_L, ...]
    txPayload[0] = 0x22;
    txTotalLen   = 1;
    for (uint8_t i = 0; i < NUM_DIDS; i++) {
        txPayload[txTotalLen++] = (BATCH_DIDS[i] >> 8) & 0xFF;
        txPayload[txTotalLen++] = BATCH_DIDS[i] & 0xFF;
    }

    twai_message_t tx = {};
    tx.identifier       = UDS_REQ_ID;
    tx.data_length_code = 8;
    tx.data[0]          = DME_ADDR;

    if (txTotalLen <= 6) {
        // Fits in a Single Frame (up to 2 DIDs: 1 + 2*2 = 5 bytes)
        tx.data[1] = txTotalLen & 0x0F;
        memcpy(&tx.data[2], txPayload, txTotalLen);
        waitingForTxFc = false;
    } else {
        // Multi-frame First Frame (3+ DIDs): send first 5 bytes and wait for DME Flow Control (0x30)
        tx.data[1] = 0x10 | ((txTotalLen >> 8) & 0x0F);
        tx.data[2] = txTotalLen & 0xFF;
        memcpy(&tx.data[3], txPayload, 5);
        txSentLen      = 5;
        txNextSeq      = 1;
        waitingForTxFc = true;
    }

    esp_err_t txErr = twai_transmit(&tx, pdMS_TO_TICKS(5));
    if (txErr != ESP_OK && (millis() - lastDmeDebugMs > 1000)) {
        lastDmeDebugMs = millis();
        Serial.printf("[DME TX ERR] twai_transmit failed: %d (check bus/transceiver)\n", (int)txErr);
    }
    dmeState   = DME_POLL_WAITING_RESP;
    reqStartMs = millis();
}

void sendRxFlowControl() {
    // Tell the DME we are ready for all remaining Consecutive Frames with no delay
    twai_message_t fc = {};
    fc.identifier       = UDS_REQ_ID;
    fc.data_length_code = 8;
    fc.data[0]          = DME_ADDR;
    fc.data[1]          = 0x30; // ContinueToSend
    fc.data[2]          = 0x00; // Block size 0 (send all without stopping)
    fc.data[3]          = 0x00; // STmin 0 ms
    twai_transmit(&fc, pdMS_TO_TICKS(5));
}

void parseMultiDidResponse(const uint8_t* buf, uint16_t len, VehicleData& data) {
    // Positive response to 0x22 starts with 0x62 followed by [DID_H, DID_L, value...] blocks
    if (len < 4 || buf[0] != 0x62) return;

    uint16_t idx = 1;
    while (idx + 2 <= len) {
        uint16_t did = ((uint16_t)buf[idx] << 8) | buf[idx + 1];
        idx += 2;

        switch (did) {
            case 0xF40B: // Boost / MAP (1 byte: absolute kPa)
                if (idx + 1 <= len) {
                    // Convert kPa -> mBar (x10), subtract ambient_mBar from CAN 0x3FB, then convert to psi.
                    // Fall back to standard sea-level pressure (1013.25 mBar) if 0x3FB hasn't arrived yet.
                    float baro_mbar = (data.ambient_mBar > 0.0f) ? data.ambient_mBar : 1013.25f;
                    float map_mbar  = (float)buf[idx] * 10.0f;
                    data.dme_boost_psi = (map_mbar - baro_mbar) * MBAR_TO_PSI;
                }
                idx += 1;
                break;

            case 0xF423: // Fuel Rail Pressure (2 bytes: raw * 10 kPa)
                if (idx + 2 <= len) {
                    float rail_kpa    = (float)(((uint16_t)buf[idx] << 8) | buf[idx + 1]) * 10.0f;
                    data.dme_rail_psi = rail_kpa * KPA_TO_PSI;
                }
                idx += 2;
                break;

            case 0xF434: // Wideband Lambda B1S1 (4 bytes total per SAE J1979: A,B = lambda, C,D = O2 current)
                if (idx + 4 <= len) {
                    uint16_t raw_lambda = ((uint16_t)buf[idx] << 8) | buf[idx + 1];
                    data.dme_lambda     = raw_lambda / 32768.0f;
                    // Bytes buf[idx+2] and buf[idx+3] are O2 sensor current (ignored for now),
                    // but we MUST advance by 4 bytes so the next DID (0xF40F IAT) stays aligned.
                }
                idx += 4;
                break;

            case 0xF40F: // IAT (1 byte: raw - 40 deg C)
                if (idx + 1 <= len) {
                    data.dme_iat_c = (float)buf[idx] - 40.0f;
                }
                idx += 1;
                break;

            // Add your MG1 Oil Pressure DID case here once captured (convert kPa -> psi with KPA_TO_PSI).

            default:
                // Unknown DID length: stop linear walk safely so we don't misalign remaining bytes
                return;
        }
    }
}

bool handleDmeFrame(const twai_message_t& rx, VehicleData& data) {
    // Ignore short frames or frames not addressed to our tester ID (0xF1)
    if (rx.data_length_code < 3 || rx.data[0] != TESTER_ADDR) return false;

    uint8_t pci = rx.data[1] & 0xF0;

    if (pci == 0x30 && waitingForTxFc) {
        // Flow Control from DME in response to our multi-frame TX First Frame
        uint8_t fs = rx.data[1] & 0x0F;
        if (fs == 0) {
            // ClearToSend: stream out the remaining Consecutive Frames
            sendPendingTxConsecutiveFrames(rx.data[2], rx.data[3]);
        } else if (fs == 2) {
            // Overflow / Abort: drop this request and return to idle
            resetDmePolling();
        }
        return false;
    }
    else if (pci == 0x00) {
        // Single Frame reply from DME
        uint8_t len = rx.data[1] & 0x0F;
        if (len >= 3 && rx.data_length_code >= 5 && rx.data[2] == 0x7F) {
            uint8_t nrc = rx.data[4];
            if (nrc == 0x78) {
                // UDS NRC 0x78 (Response Pending): DME is busy, extend our timeout and keep waiting
                reqStartMs = millis();
                return false;
            }
            // Any other 0x7F negative response: log it (throttled) so we can see why the DME rejected the request
            if (millis() - lastDmeDebugMs > 500) {
                lastDmeDebugMs = millis();
                Serial.printf("[DME NRC] SID: 0x%02X  NRC: 0x%02X (%s)\n", rx.data[3], nrc, getNrcName(nrc));
            }
            dmeState        = DME_POLL_IDLE;
            lastCycleDoneMs = millis();
            return false;
        }

        bool gotPositiveDid = false;
        if (len <= 6 && rx.data_length_code >= (uint8_t)(2 + len)) {
            gotPositiveDid = (len >= 4 && rx.data[2] == 0x62);
            parseMultiDidResponse(&rx.data[2], len, data);
        }
        dmeState        = DME_POLL_IDLE;
        lastCycleDoneMs = millis();
        return gotPositiveDid;
    }
    else if (pci == 0x10) {
        // First Frame of a multi-frame DME reply
        rxExpectedLen = ((uint16_t)(rx.data[1] & 0x0F) << 8) | rx.data[2];
        if (rxExpectedLen >= 6 && rxExpectedLen <= sizeof(rxBuf) && rx.data_length_code >= 8) {
            memcpy(rxBuf, &rx.data[3], 5);
            rxReceivedLen = 5;
            rxNextSeq     = 1;
            sendRxFlowControl(); // Ask DME to send the rest of the frames
        } else {
            resetDmePolling();
        }
        return false;
    }
    else if (pci == 0x20 && rxExpectedLen > 0) {
        // Consecutive Frame carrying the next chunk of a multi-frame DME reply
        if ((rx.data[1] & 0x0F) != rxNextSeq) {
            // Out-of-order / dropped frame: abort and let the next cycle retry cleanly
            resetDmePolling();
            return false;
        }
        rxNextSeq = (rxNextSeq + 1) & 0x0F;

        uint16_t rem    = rxExpectedLen - rxReceivedLen;
        uint16_t toCopy = (rem > 6) ? 6 : rem;
        if (rx.data_length_code < (uint8_t)(2 + toCopy)) {
            resetDmePolling();
            return false;
        }

        memcpy(&rxBuf[rxReceivedLen], &rx.data[2], toCopy);
        rxReceivedLen += toCopy;

        if (rxReceivedLen >= rxExpectedLen) {
            bool gotPositiveDid = (rxExpectedLen >= 4 && rxBuf[0] == 0x62);
            parseMultiDidResponse(rxBuf, rxExpectedLen, data);
            rxExpectedLen   = 0;
            rxReceivedLen   = 0;
            dmeState        = DME_POLL_IDLE;
            lastCycleDoneMs = millis();
            return gotPositiveDid;
        }
        return false;
    }

    return false;
}

void updateDmePolling(bool active, const VehicleData& data) {
    // Hard safety gate: NEVER poll or transmit unless 0x999 logging is active
    if (!active) {
        if (dmeState != DME_POLL_IDLE || waitingForTxFc || rxExpectedLen > 0) {
            resetDmePolling();
        }
        return;
    }

    uint32_t now = millis();

    // Timeout fallback in case the DME ignores/drops a frame mid-transaction
    if (dmeState == DME_POLL_WAITING_RESP && (now - reqStartMs > DME_RESP_TIMEOUT_MS)) {
        if (now - lastDmeDebugMs > 2000) {
            lastDmeDebugMs = now;
            Serial.printf("[DME TIMEOUT] No 0x612 reply after %lu ms (waitingForTxFc=%d, rxLen=%u/%u)\n",
                          (unsigned long)DME_RESP_TIMEOUT_MS, waitingForTxFc ? 1 : 0,
                          (unsigned)rxReceivedLen, (unsigned)rxExpectedLen);
        }
        resetDmePolling();
        lastCycleDoneMs = now;
    }

    // Event-driven trigger: send the next batch DME_POLL_INTERVAL_MS (50 ms) after the previous
    // reply finishes, only while the engine is running (RPM > 400 from 0x0A5) and no external
    // tester used 0x6F1 within the last 5 seconds.
    bool engineRunning = (data.rpm > 400);
    if (dmeState == DME_POLL_IDLE &&
        engineRunning &&
        (now - lastExternal6F1Ms > 5000) &&
        (now - lastCycleDoneMs >= DME_POLL_INTERVAL_MS)) {
        sendMultiDidRequest();
    }
}
////////


