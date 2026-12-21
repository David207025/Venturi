/*
 * Arduino Nano BLHeli passthrough for esc-configurator.
 *
 * This sketch implements the same MSP + 4-way interface shape that
 * esc-configurator expects from Betaflight. The 4-way transport and BLHeli
 * bootloader code are adapted from Betaflight's serial_4way implementation.
 */

#include <Arduino.h>
#include <string.h>

// Build mode selector:
//   MODE_NORMAL       — MSP + BLHeli 4-way passthrough for esc-configurator
//   MODE_CONNECT_TEST — loops BLHeli bootloader Connect() on every channel
//                       and prints results on Serial at 115200 baud
//   MODE_PULSE_TEST   — emits a 1500us servo pulse at 50Hz on every ESC pin
//                       so you can verify wiring and hear the ESC startup
//                       chime. No Serial output.
#define MODE_NORMAL        0
#define MODE_CONNECT_TEST  1
#define MODE_PULSE_TEST    2

#define BUILD_MODE MODE_NORMAL

static const uint8_t ESC_PINS[] = {3, 4, 5, 6};
static const uint8_t NUM_ESC = sizeof(ESC_PINS) / sizeof(ESC_PINS[0]);

static const char FC_VARIANT[] = "BTFL";
static const char BOARD_ID[] = "ARDU";
static const char BUILD_DATE[] = "Apr 10 2026";
static const char BUILD_TIME[] = "12:00:00";

// MSP protocol
static const uint8_t MSP_PREAMBLE_DOLLAR = '$';
static const uint8_t MSP_PREAMBLE_M = 'M';
static const uint8_t MSP_DIRECTION_OUT = '<';
static const uint8_t MSP_DIRECTION_IN = '>';
static const uint8_t MSP_DIRECTION_ERROR = '!';

static const uint8_t MSP_API_VERSION = 1;
static const uint8_t MSP_FC_VARIANT = 2;
static const uint8_t MSP_FC_VERSION = 3;
static const uint8_t MSP_BOARD_INFO = 4;
static const uint8_t MSP_BUILD_INFO = 5;
static const uint8_t MSP_FEATURE_CONFIG = 36;
static const uint8_t MSP_BATTERY_STATE = 130;
static const uint8_t MSP_STATUS = 101;
static const uint8_t MSP_MOTOR = 104;
static const uint8_t MSP_SET_MOTOR = 214;
static const uint8_t MSP_SET_PASSTHROUGH = 245;
static const uint8_t MSP_UID = 160;

// 4-way interface
static const char SERIAL_4WAY_INTERFACE_NAME_STR[] = "m4wFCIntf";
static const uint8_t SERIAL_4WAY_PROTOCOL_VER = 108;
static const uint16_t SERIAL_4WAY_VERSION = 20006;
static const uint8_t SERIAL_4WAY_VERSION_HI = SERIAL_4WAY_VERSION / 100;
static const uint8_t SERIAL_4WAY_VERSION_LO = SERIAL_4WAY_VERSION % 100;

static const uint8_t cmd_Remote_Escape = 0x2E;
static const uint8_t cmd_Local_Escape = 0x2F;
static const uint8_t cmd_InterfaceTestAlive = 0x30;
static const uint8_t cmd_ProtocolGetVersion = 0x31;
static const uint8_t cmd_InterfaceGetName = 0x32;
static const uint8_t cmd_InterfaceGetVersion = 0x33;
static const uint8_t cmd_InterfaceExit = 0x34;
static const uint8_t cmd_DeviceReset = 0x35;
static const uint8_t cmd_DeviceInitFlash = 0x37;
static const uint8_t cmd_DeviceEraseAll = 0x38;
static const uint8_t cmd_DevicePageErase = 0x39;
static const uint8_t cmd_DeviceRead = 0x3A;
static const uint8_t cmd_DeviceWrite = 0x3B;
static const uint8_t cmd_DeviceC2CK_LOW = 0x3C;
static const uint8_t cmd_DeviceReadEEprom = 0x3D;
static const uint8_t cmd_DeviceWriteEEprom = 0x3E;
static const uint8_t cmd_InterfaceSetMode = 0x3F;
static const uint8_t cmd_DeviceVerify = 0x40;

static const uint8_t ACK_OK = 0x00;
static const uint8_t ACK_I_INVALID_CMD = 0x02;
static const uint8_t ACK_I_INVALID_CRC = 0x03;
static const uint8_t ACK_I_VERIFY_ERROR = 0x04;
static const uint8_t ACK_I_INVALID_CHANNEL = 0x08;
static const uint8_t ACK_I_INVALID_PARAM = 0x09;
static const uint8_t ACK_D_GENERAL_ERROR = 0x0F;

static const uint8_t imC2 = 0;
static const uint8_t imSIL_BLB = 1;
static const uint8_t imATM_BLB = 2;
static const uint8_t imSK = 3;
static const uint8_t imARM_BLB = 4;

static const uint32_t CMD_TIMEOUT_US = 50000UL;
static const uint32_t ARG_TIMEOUT_US = 25000UL;
static const uint32_t DAT_TIMEOUT_US = 10000UL;
static const uint32_t CRC_TIMEOUT_US = 10000UL;

// BLHeli bootloader transport
static const uint8_t RestartBootloader = 0;
static const uint8_t CMD_PROG_FLASH = 0x01;
static const uint8_t CMD_ERASE_FLASH = 0x02;
static const uint8_t CMD_READ_FLASH_SIL = 0x03;
static const uint8_t CMD_VERIFY_FLASH_ARM = 0x04;
static const uint8_t CMD_READ_EEPROM = 0x04;
static const uint8_t CMD_PROG_EEPROM = 0x05;
static const uint8_t CMD_READ_FLASH_ATM = 0x07;
static const uint8_t CMD_KEEP_ALIVE = 0xFD;
static const uint8_t CMD_SET_ADDRESS = 0xFF;
static const uint8_t CMD_SET_BUFFER = 0xFE;

static const uint8_t brSUCCESS = 0x30;
static const uint8_t brERRORVERIFY = 0xC0;
static const uint8_t brERRORCOMMAND = 0xC1;
static const uint8_t brERRORCRC = 0xC2;
static const uint8_t brNONE = 0xFF;

static const uint8_t START_BIT_TIMEOUT_MS = 2;
static const uint32_t BIT_TIME = 52UL;
static const uint32_t BIT_TIME_HALVE = BIT_TIME >> 1;
static const uint32_t BIT_TIME_3_4 = BIT_TIME_HALVE + (BIT_TIME_HALVE >> 1);
static const uint32_t START_BIT_TIME = BIT_TIME_3_4;

// STK500 transport
static const uint8_t MESSAGE_START = 0x1B;
static const uint8_t TOKEN = 0x0E;
static const uint8_t CMD_SIGN_ON = 0x01;
static const uint8_t CMD_LOAD_ADDRESS = 0x06;
static const uint8_t CMD_CHIP_ERASE_ISP = 0x12;
static const uint8_t CMD_PROGRAM_FLASH_ISP = 0x13;
static const uint8_t CMD_READ_FLASH_ISP = 0x14;
static const uint8_t CMD_PROGRAM_EEPROM_ISP = 0x15;
static const uint8_t CMD_READ_EEPROM_ISP = 0x16;
static const uint8_t CMD_READ_SIGNATURE_ISP = 0x1B;
static const uint8_t CMD_SPI_MULTI = 0x1D;
static const uint8_t STATUS_CMD_OK = 0x00;
static const uint8_t CmdFlashEepromRead = 0xA0;
static const uint8_t signature_r = 0x30;
static const uint32_t BIT_LO_US = 32UL;
static const uint32_t BIT_HI_US = 2UL * BIT_LO_US;
static const uint32_t STK_BIT_TIMEOUT = 250UL;
static const uint32_t STK_WAIT_TICKS = 1000UL / STK_BIT_TIMEOUT;
static const uint32_t STK_WAITCYLCES = STK_WAIT_TICKS * 35UL;
static const uint32_t STK_WAITCYLCES_START = STK_WAIT_TICKS / 2UL;
static const uint32_t STK_WAITCYLCES_EXT = STK_WAIT_TICKS * 5000UL;

typedef union {
  uint8_t bytes[2];
  uint16_t word;
} uint8_16_u;

typedef union {
  uint8_t bytes[4];
  uint16_t words[2];
  uint32_t dword;
} uint8_32_u;

typedef struct {
  volatile uint8_t *out;
  volatile uint8_t *in;
  volatile uint8_t *mode;
  uint8_t mask;
} escHardware_t;

typedef struct {
  uint8_t D_NUM_BYTES;
  uint8_t D_FLASH_ADDR_H;
  uint8_t D_FLASH_ADDR_L;
  uint8_t *D_PTR_I;
} ioMem_t;

enum MspState {
  MSP_STATE_IDLE,
  MSP_STATE_GOT_DOLLAR,
  MSP_STATE_GOT_M,
  MSP_STATE_GOT_DIRECTION,
  MSP_STATE_GOT_LENGTH,
  MSP_STATE_GOT_COMMAND,
  MSP_STATE_GOT_PAYLOAD,
};

static escHardware_t escHardware[NUM_ESC];
static uint8_t escCount = 0;
static uint8_t selected_esc = 0;
static uint8_32_u DeviceInfo;
static uint8_t CurrentInterfaceMode = imC2;

// 50Hz servo PWM (1000-2000us). If no MSP_SET_MOTOR command arrives within
// MOTOR_WATCHDOG_MS, motors reset to 1000us and pins release. Compatible
// with analog ESCs (BLHeli/BLHeli_S); Bluejay is DShot-only.
static const uint16_t MOTOR_MIN_US = 1000;
static const uint16_t MOTOR_MAX_US = 2000;
static const uint32_t MOTOR_FRAME_MS = 20;
static const uint32_t MOTOR_WATCHDOG_MS = 500;
static uint16_t motorTargets[NUM_ESC] = {MOTOR_MIN_US, MOTOR_MIN_US, MOTOR_MIN_US, MOTOR_MIN_US};
static bool motorsActive = false;
static uint32_t lastMotorFrameMs = 0;
static uint32_t lastMotorCommandMs = 0;

static MspState mspState = MSP_STATE_IDLE;
static uint8_t mspBuffer[256];
static uint8_t mspPayloadLength = 0;
static uint8_t mspPayloadIndex = 0;
static uint8_t mspCommand = 0;
static uint8_t mspChecksum = 0;

static uint8_16_u CRC_in;
static uint8_16_u CRCout;
static uint8_16_u CRC_16;
static uint8_16_u LastCRC_16;

static uint8_t StkInBuf[16];
static uint32_t LastBitTime = 0;
static uint32_t HiLoTsh = BIT_HI_US + BIT_LO_US;
static uint8_t SeqNumber = 0;
static uint8_t StkCmd = 0;
static uint8_t ckSumIn = 0;
static uint8_t ckSumOut = 0;

static inline bool isMcuConnected() {
  return DeviceInfo.bytes[0] > 0;
}

static inline bool isEscHi(uint8_t selEsc) {
  return (*escHardware[selEsc].in & escHardware[selEsc].mask) != 0;
}

static inline bool isEscLo(uint8_t selEsc) {
  return !isEscHi(selEsc);
}

static inline void setEscHi(uint8_t selEsc) {
  *escHardware[selEsc].out |= escHardware[selEsc].mask;
}

static inline void setEscLo(uint8_t selEsc) {
  *escHardware[selEsc].out &= ~escHardware[selEsc].mask;
}

static inline void setEscInput(uint8_t selEsc) {
  *escHardware[selEsc].out |= escHardware[selEsc].mask;
  *escHardware[selEsc].mode &= ~escHardware[selEsc].mask;
}

static inline void setEscOutput(uint8_t selEsc) {
  *escHardware[selEsc].mode |= escHardware[selEsc].mask;
}

static inline uint16_t crc16XmodemUpdate(uint16_t crc, uint8_t data) {
  crc ^= static_cast<uint16_t>(data) << 8;
  for (uint8_t i = 0; i < 8; i++) {
    if (crc & 0x8000) {
      crc = (crc << 1) ^ 0x1021;
    } else {
      crc <<= 1;
    }
  }
  return crc;
}

static void setupEscHardware() {
  for (uint8_t i = 0; i < NUM_ESC; i++) {
    const uint8_t pin = ESC_PINS[i];
    escHardware[i].mask = digitalPinToBitMask(pin);
    escHardware[i].out = portOutputRegister(digitalPinToPort(pin));
    escHardware[i].in = portInputRegister(digitalPinToPort(pin));
    escHardware[i].mode = portModeRegister(digitalPinToPort(pin));

    // Drive pins as OUTPUT HIGH to prevent crosstalk. This stops
    // neighboring ESCs from waking up or getting corrupted during flashing,
    // matching BLHeliSuite's 4w-if MULTI firmware behavior.
    *escHardware[i].out |= escHardware[i].mask;   // PORT = 1 (drive high)
    *escHardware[i].mode |= escHardware[i].mask;  // DDR  = 1 (output)
  }

  // Timer2 normal mode, prescaler /64 → 4us/tick at 16MHz.
  // Used as the bit-bang time base for suart_putc_ / suart_getc_,
  // matching BLHeliSuite's 4w-if firmware. Immune to TIMER0 ISR jitter.
  TCCR2A = 0;
  TCCR2B = (1 << CS22);
}

static void sendMspResponse(uint8_t command, const uint8_t *data, uint8_t length) {
  uint8_t checksum = length ^ command;

  Serial.write(MSP_PREAMBLE_DOLLAR);
  Serial.write(MSP_PREAMBLE_M);
  Serial.write(MSP_DIRECTION_IN);
  Serial.write(length);
  Serial.write(command);

  for (uint8_t i = 0; i < length; i++) {
    Serial.write(data[i]);
    checksum ^= data[i];
  }

  Serial.write(checksum);
}

static void sendMspError(uint8_t command) {
  const uint8_t checksum = command;
  Serial.write(MSP_PREAMBLE_DOLLAR);
  Serial.write(MSP_PREAMBLE_M);
  Serial.write(MSP_DIRECTION_ERROR);
  Serial.write(static_cast<uint8_t>(0));
  Serial.write(command);
  Serial.write(checksum);
}

static uint8_t esc4wayInit() {
  escCount = NUM_ESC;
  DeviceInfo.dword = 0;

  // Restore all channels to OUTPUT-HIGH to prevent crosstalk.
  for (uint8_t i = 0; i < escCount; i++) {
    setEscHi(i);
    setEscOutput(i);
  }

  return escCount;
}

static void esc4wayRelease() {
  DeviceInfo.dword = 0;
  CurrentInterfaceMode = imC2;
  digitalWrite(LED_BUILTIN, LOW);

  // Leave pins OUTPUT-HIGH so the ESCs continue to see a clean idle.
  for (uint8_t i = 0; i < NUM_ESC; i++) {
    setEscHi(i);
    setEscOutput(i);
  }
}

// One-byte buffer to stash a 4-way Local_Escape byte (0x2F) intercepted
// during MSP parsing. -1 = empty.
static int16_t hostPushback = -1;

static bool readHostByte(uint8_t *data, uint32_t timeoutUs) {
  if (hostPushback >= 0) {
    *data = static_cast<uint8_t>(hostPushback);
    hostPushback = -1;
    return false;
  }

  const uint32_t start = micros();

  while (!Serial.available()) {
    if (timeoutUs && (static_cast<uint32_t>(micros() - start) > timeoutUs)) {
      return true;
    }
  }

  *data = static_cast<uint8_t>(Serial.read());
  return false;
}

static bool readHostByteCrc(uint8_t *data, uint32_t timeoutUs) {
  const bool timedOut = readHostByte(data, timeoutUs);
  if (!timedOut) {
    CRC_in.word = crc16XmodemUpdate(CRC_in.word, *data);
  }
  return timedOut;
}

static inline void writeHostByte(uint8_t b) {
  Serial.write(b);
}

static inline void writeHostByteCrc(uint8_t b) {
  writeHostByte(b);
  CRCout.word = crc16XmodemUpdate(CRCout.word, b);
}

static void processMspCommand();
static void processFourWayInterface();
static uint8_t Connect(uint8_32_u *pDeviceInfo);
static uint8_t BL_ConnectEx(uint8_32_u *pDeviceInfo);
static uint8_t BL_SendCMDKeepAlive();
static void BL_SendCMDRunRestartBootloader(uint8_32_u *pDeviceInfo);
static uint8_t BL_PageErase(ioMem_t *pMem);
static uint8_t BL_ReadEEprom(ioMem_t *pMem);
static uint8_t BL_WriteEEprom(ioMem_t *pMem);
static uint8_t BL_WriteFlash(ioMem_t *pMem);
static uint8_t BL_ReadFlash(uint8_t interfaceMode, ioMem_t *pMem);
static uint8_t BL_VerifyFlash(ioMem_t *pMem);
static uint8_t Stk_SignOn();
static uint8_t Stk_ConnectEx(uint8_32_u *pDeviceInfo);
static uint8_t Stk_ReadEEprom(ioMem_t *pMem);
static uint8_t Stk_WriteEEprom(ioMem_t *pMem);
static uint8_t Stk_ReadFlash(ioMem_t *pMem);
static uint8_t Stk_WriteFlash(ioMem_t *pMem);
static uint8_t Stk_Chip_Erase();

static void processMspInput() {
    // Process 64 bytes max per call to avoid starving motor services during
    // heavy MSP traffic, ensuring the PWM signal remains steady.
  uint8_t budget = 64;
  while (budget-- && Serial.available()) {
    const uint8_t c = static_cast<uint8_t>(Serial.read());

    switch (mspState) {
      case MSP_STATE_IDLE:
        if (c == MSP_PREAMBLE_DOLLAR) {
          mspState = MSP_STATE_GOT_DOLLAR;
          mspChecksum = 0;
          mspPayloadIndex = 0;
        } else if (c == cmd_Local_Escape) {
            // Unsolicited 4-way command recovery. If the host skips MSP
            // (common after a reset), switch to 4-way mode immediately
            // and process the stashed byte.
            // attempt to recover from a lockout
          esc4wayInit();
          digitalWrite(LED_BUILTIN, HIGH);
          hostPushback = c;
          processFourWayInterface();
          mspState = MSP_STATE_IDLE;
          return;
        }
        break;

      case MSP_STATE_GOT_DOLLAR:
        if (c == MSP_PREAMBLE_M) {
          mspState = MSP_STATE_GOT_M;
        } else {
          mspState = MSP_STATE_IDLE;
        }
        break;

      case MSP_STATE_GOT_M:
        if (c == MSP_DIRECTION_OUT) {
          mspState = MSP_STATE_GOT_DIRECTION;
        } else {
          mspState = MSP_STATE_IDLE;
        }
        break;

      case MSP_STATE_GOT_DIRECTION:
        mspPayloadLength = c;
        mspChecksum ^= c;
        mspPayloadIndex = 0;
        mspState = MSP_STATE_GOT_LENGTH;
        break;

      case MSP_STATE_GOT_LENGTH:
        mspCommand = c;
        mspChecksum ^= c;
        if (mspPayloadLength > 0) {
          mspState = MSP_STATE_GOT_COMMAND;
        } else {
          mspState = MSP_STATE_GOT_PAYLOAD;
        }
        break;

      case MSP_STATE_GOT_COMMAND:
        if (mspPayloadIndex < sizeof(mspBuffer)) {
          mspBuffer[mspPayloadIndex++] = c;
          mspChecksum ^= c;
        }
        if (mspPayloadIndex >= mspPayloadLength) {
          mspState = MSP_STATE_GOT_PAYLOAD;
        }
        break;

      case MSP_STATE_GOT_PAYLOAD:
        if (c == mspChecksum) {
          processMspCommand();
        }
        mspState = MSP_STATE_IDLE;
        break;
    }
  }
}

static void processMspCommand() {
  uint8_t response[256];
  uint8_t responseLength = 0;

  switch (mspCommand) {
    case MSP_API_VERSION:
      response[0] = 0;
      response[1] = 1;
      response[2] = 43;
      responseLength = 3;
      break;

    case MSP_FC_VARIANT:
      memcpy(response, FC_VARIANT, 4);
      responseLength = 4;
      break;

    case MSP_FC_VERSION:
      response[0] = 4;
      response[1] = 3;
      response[2] = 0;
      responseLength = 3;
      break;

    case MSP_BOARD_INFO:
      memcpy(response, BOARD_ID, 4);
      response[4] = 0;
      response[5] = 0;
      responseLength = 6;
      break;

    case MSP_BUILD_INFO:
      memcpy(response, BUILD_DATE, 11);
      memcpy(&response[11], BUILD_TIME, 8);
      responseLength = 19;
      break;

    case MSP_UID:
    const uint8_t uid[] = {0x12, 0x34, 0x56, 0x78, 0x9A, 0xBC, 0xDE, 0xF0, 0x11, 0x22, 0x33, 0x44};
    memcpy(response, uid, sizeof(uid));
      responseLength = 12;
      break;

    case MSP_FEATURE_CONFIG:
      response[0] = 0;
      response[1] = 0;
      response[2] = 0;
      response[3] = 0;
      responseLength = 4;
      break;

    case MSP_BATTERY_STATE:
    const uint8_t battery[] = {4, 0, 0, 160, 0, 0, 0, 0, 0, 0x40, 0x06};
    memcpy(response, battery, sizeof(battery));
      responseLength = 11;
      break;

    case MSP_STATUS:
      memset(response, 0, 22);
      response[13] = 1;
      response[16] = 4;
      response[17] = 0x04;
      responseLength = 22;
      break;

    case MSP_MOTOR:
      for (uint8_t i = 0; i < NUM_ESC; i++) {
        response[i * 2]     = motorTargets[i] & 0xFF;
        response[i * 2 + 1] = motorTargets[i] >> 8;
      }
      responseLength = NUM_ESC * 2;
      break;

    case MSP_SET_MOTOR:
      // Payload: up to 8 uint16_t little-endian throttle values.
      // esc-configurator sends a full 16-byte frame; we take the first
      // NUM_ESC channels and clamp to [1000, 2000].
      for (uint8_t i = 0; i < NUM_ESC; i++) {
        const uint8_t lo = mspBuffer[i * 2];
        const uint8_t hi = mspBuffer[i * 2 + 1];
        uint16_t v = static_cast<uint16_t>(lo) | (static_cast<uint16_t>(hi) << 8);
        if (v < MOTOR_MIN_US) v = MOTOR_MIN_US;
        if (v > MOTOR_MAX_US) v = MOTOR_MAX_US;
        motorTargets[i] = v;
      }
      if (!motorsActive) {
        for (uint8_t i = 0; i < NUM_ESC; i++) {
          setEscLo(i);
          setEscOutput(i);
        }
        motorsActive = true;
      }
      lastMotorCommandMs = millis();
      responseLength = 0;
      break;

    case MSP_SET_PASSTHROUGH:
      // Release motor pins before handing the wire over to the bit-bang.
      if (motorsActive) {
        for (uint8_t i = 0; i < NUM_ESC; i++) {
          setEscInput(i);
        }
        motorsActive = false;
      }
      response[0] = esc4wayInit();
      responseLength = 1;
      digitalWrite(LED_BUILTIN, HIGH);
      sendMspResponse(mspCommand, response, responseLength);
      processFourWayInterface();
      return;

    default:
      sendMspError(mspCommand);
      return;
  }

  sendMspResponse(mspCommand, response, responseLength);
}

// BLHeli bootloader transport

static void byteCrc(const uint8_t *bt) {
  uint8_t xb = *bt;
  for (uint8_t i = 0; i < 8; i++) {
    if (((xb & 0x01) ^ (CRC_16.word & 0x0001)) != 0) {
      CRC_16.word >>= 1;
      CRC_16.word ^= 0xA001;
    } else {
      CRC_16.word >>= 1;
    }
    xb >>= 1;
  }
}

// Bit-bang time base uses TCNT2 (Timer2, /64 prescaler → 4us per tick).
// 13 ticks = 52us = BIT_TIME. Matches BLHeliSuite 4w-if firmware.
static const uint8_t TICK_BIT_TIME = 13;     // 52us
// Sample near the center of each bit (24us offset) for better reliability
// on AVR compared to the 39us offset used in Betaflight.
static const uint8_t TICK_BIT_3_4  = 6;      // 24us (bit-center sample, MULTI style)

static uint8_t suart_getc_(uint8_t *bt) {
  const uint8_t sreg = SREG;
  cli();

  // Poll for start bit (line low) with a 2ms timeout. Using TCNT2
  // avoids jitter from the standard millis() timer interrupt.
  TCNT2 = 0;
  TIFR2 = (1 << TOV2);
  uint8_t overflows = 0;
  while (isEscHi(selected_esc)) {
    if (TIFR2 & (1 << TOV2)) {
      TIFR2 = (1 << TOV2);
      if (++overflows >= 2) {
        SREG = sreg;
        return 0;
      }
    }
  }

  // Start bit edge seen. Sample mid-bit using TCNT2 ticks (4us each).
  TCNT2 = 0;
  uint8_t deadline = TICK_BIT_3_4;
  while (TCNT2 < deadline) {
  }

  uint16_t bitmask = 0;
  for (uint8_t bit = 0; bit < 10; bit++) {
    if (isEscHi(selected_esc)) {
      bitmask |= static_cast<uint16_t>(1U << bit);
    }
    deadline += TICK_BIT_TIME;
    while (TCNT2 < deadline) {
    }
  }

  SREG = sreg;

  if ((bitmask & 0x01) || ((bitmask & (1U << 9)) == 0)) {
    return 0;
  }

  *bt = static_cast<uint8_t>(bitmask >> 1);
  return 1;
}

static void suart_putc_(const uint8_t *tx_b) {
  const uint8_t data = *tx_b;

  const uint8_t sreg = SREG;
  cli();

  // Start bit.
  setEscLo(selected_esc);
  TCNT2 = 0;
  uint8_t deadline = TICK_BIT_TIME;
  while (TCNT2 < deadline) {
  }

  // 8 data bits, LSB first.
  uint8_t d = data;
  for (uint8_t i = 0; i < 8; i++) {
    if (d & 0x01) {
      setEscHi(selected_esc);
    } else {
      setEscLo(selected_esc);
    }
    d >>= 1;
    deadline += TICK_BIT_TIME;
    while (TCNT2 < deadline) {
    }
  }

  // Stop bit — hold line high for one bit time.
  setEscHi(selected_esc);
  deadline += TICK_BIT_TIME;
  while (TCNT2 < deadline) {
  }

  SREG = sreg;
}

// Restore the selected ESC pin to OUTPUT-HIGH to prevent crosstalk.
static inline void escRestoreIdle(uint8_t selEsc) {
  setEscHi(selEsc);
  setEscOutput(selEsc);
}

static uint8_t BL_ReadBuf(uint8_t *pstring, uint8_t len) {
  CRC_16.word = 0;
  LastCRC_16.word = 0;
  uint8_t lastAck = brNONE;

  // Disable interrupts during the entire read to prevent timing jitter
  // and data corruption.
  const uint8_t sreg = SREG;
  cli();

  do {
    if (!suart_getc_(pstring)) {
      SREG = sreg;
      escRestoreIdle(selected_esc);
      return 0;
    }
    byteCrc(pstring);
    pstring++;
    len--;
  } while (len > 0);

  if (isMcuConnected()) {
    if (!suart_getc_(&LastCRC_16.bytes[0]) ||
        !suart_getc_(&LastCRC_16.bytes[1]) ||
        !suart_getc_(&lastAck)) {
      SREG = sreg;
      escRestoreIdle(selected_esc);
      return 0;
    }
    if (CRC_16.word != LastCRC_16.word) {
      lastAck = brERRORCRC;
    }
  } else {
    if (!suart_getc_(&lastAck)) {
      SREG = sreg;
      escRestoreIdle(selected_esc);
      return 0;
    }
  }

  SREG = sreg;
  escRestoreIdle(selected_esc);
  return lastAck == brSUCCESS;
}

static void BL_SendBuf(const uint8_t *pstring, uint8_t len) {
  // Pin is already OUTPUT-HIGH from setupEscHardware / escRestoreIdle, so
  // we don't need setEscOutput here — but it's idempotent and cheap.
  setEscOutput(selected_esc);
  CRC_16.word = 0;

  const uint8_t sreg = SREG;
  cli();

  do {
    suart_putc_(pstring);
    byteCrc(pstring);
    pstring++;
    len--;
  } while (len > 0);

  if (isMcuConnected()) {
    suart_putc_(&CRC_16.bytes[0]);
    suart_putc_(&CRC_16.bytes[1]);
  }

  SREG = sreg;
  // Release the line so the ESC can drive its reply. Other channels stay
  // OUTPUT-HIGH, clamping them against crosstalk.
  setEscInput(selected_esc);
}

static uint8_t BL_ConnectEx(uint8_32_u *pDeviceInfo) {
  static const uint8_t BootMsgLen = 4;
  static const uint8_t DevSignHi = BootMsgLen;
  static const uint8_t DevSignLo = BootMsgLen + 1;
  static const uint8_t BootMsg[BootMsgLen - 1] = {'4', '7', '1'};
  static const uint8_t BootInit[] = {
    0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x0D, 'B', 'L', 'H', 'e', 'l', 'i', 0xF4, 0x7D
  };

  uint8_t BootInfo[BootMsgLen + 5];
  BL_SendBuf(BootInit, sizeof(BootInit));
  if (!BL_ReadBuf(BootInfo, BootMsgLen + 4)) {
    return 0;
  }

  for (uint8_t i = 0; i < (BootMsgLen - 1); i++) {
    if (BootInfo[i] != BootMsg[i]) {
      return 0;
    }
  }

  pDeviceInfo->bytes[2] = BootInfo[BootMsgLen - 1];
  pDeviceInfo->bytes[1] = BootInfo[DevSignHi];
  pDeviceInfo->bytes[0] = BootInfo[DevSignLo];
  return 1;
}

static uint8_t BL_GetACK(uint32_t timeout) {
  uint8_t lastAck = brNONE;
  while (!suart_getc_(&lastAck) && timeout) {
    timeout--;
  }
  return lastAck;
}

static uint8_t BL_SendCMDKeepAlive() {
  const uint8_t sCMD[] = {CMD_KEEP_ALIVE, 0};
  BL_SendBuf(sCMD, sizeof(sCMD));
  return BL_GetACK(1) == brERRORCOMMAND;
}

static void BL_SendCMDRunRestartBootloader(uint8_32_u *pDeviceInfo) {
  const uint8_t sCMD[] = {RestartBootloader, 0};
  pDeviceInfo->bytes[0] = 1;
  BL_SendBuf(sCMD, sizeof(sCMD));
}

static uint8_t BL_SendCMDSetAddress(ioMem_t *pMem) {
  if ((pMem->D_FLASH_ADDR_H == 0xFF) && (pMem->D_FLASH_ADDR_L == 0xFF)) {
    return 1;
  }

  const uint8_t sCMD[] = {CMD_SET_ADDRESS, 0, pMem->D_FLASH_ADDR_H, pMem->D_FLASH_ADDR_L};
  BL_SendBuf(sCMD, sizeof(sCMD));
  return BL_GetACK(2) == brSUCCESS;
}

static uint8_t BL_SendCMDSetBuffer(ioMem_t *pMem) {
  uint8_t sCMD[] = {CMD_SET_BUFFER, 0, 0, pMem->D_NUM_BYTES};
  if (pMem->D_NUM_BYTES == 0) {
    sCMD[2] = 1;
  }

  BL_SendBuf(sCMD, sizeof(sCMD));
  if (BL_GetACK(2) != brNONE) {
    return 0;
  }

  BL_SendBuf(pMem->D_PTR_I, pMem->D_NUM_BYTES);
  return BL_GetACK(40) == brSUCCESS;
}

static uint8_t BL_ReadA(uint8_t cmd, ioMem_t *pMem) {
  if (BL_SendCMDSetAddress(pMem)) {
    const uint8_t sCMD[] = {cmd, pMem->D_NUM_BYTES};
    BL_SendBuf(sCMD, sizeof(sCMD));
    return BL_ReadBuf(pMem->D_PTR_I, pMem->D_NUM_BYTES);
  }

  return 0;
}

static uint8_t BL_WriteA(uint8_t cmd, ioMem_t *pMem, uint32_t timeout) {
  if (BL_SendCMDSetAddress(pMem)) {
    if (!BL_SendCMDSetBuffer(pMem)) {
      return 0;
    }

    const uint8_t sCMD[] = {cmd, 0x01};
    BL_SendBuf(sCMD, sizeof(sCMD));
    return BL_GetACK(timeout) == brSUCCESS;
  }

  return 0;
}

static uint8_t BL_ReadFlash(uint8_t interfaceMode, ioMem_t *pMem) {
  if (interfaceMode == imATM_BLB) {
    return BL_ReadA(CMD_READ_FLASH_ATM, pMem);
  }
  return BL_ReadA(CMD_READ_FLASH_SIL, pMem);
}

static uint8_t BL_ReadEEprom(ioMem_t *pMem) {
  return BL_ReadA(CMD_READ_EEPROM, pMem);
}

static uint8_t BL_PageErase(ioMem_t *pMem) {
  if (BL_SendCMDSetAddress(pMem)) {
    const uint8_t sCMD[] = {CMD_ERASE_FLASH, 0x01};
    BL_SendBuf(sCMD, sizeof(sCMD));
    return BL_GetACK(3000 / START_BIT_TIMEOUT_MS) == brSUCCESS;
  }
  return 0;
}

static uint8_t BL_WriteEEprom(ioMem_t *pMem) {
  return BL_WriteA(CMD_PROG_EEPROM, pMem, 3000 / START_BIT_TIMEOUT_MS);
}

static uint8_t BL_WriteFlash(ioMem_t *pMem) {
  return BL_WriteA(CMD_PROG_FLASH, pMem, 500 / START_BIT_TIMEOUT_MS);
}

static uint8_t BL_VerifyFlash(ioMem_t *pMem) {
  if (BL_SendCMDSetAddress(pMem)) {
    if (!BL_SendCMDSetBuffer(pMem)) {
      return 0;
    }

    const uint8_t sCMD[] = {CMD_VERIFY_FLASH_ARM, 0x01};
    BL_SendBuf(sCMD, sizeof(sCMD));
    return BL_GetACK(40 / START_BIT_TIMEOUT_MS);
  }

  return 0;
}

// STK500 transport

static void StkSendByte(uint8_t dat) {
  ckSumOut ^= dat;
  for (uint8_t i = 0; i < 8; i++) {
    if (dat & 0x01) {
      setEscHi(selected_esc);
      delayMicroseconds(BIT_HI_US);
      setEscLo(selected_esc);
      delayMicroseconds(BIT_HI_US);
    } else {
      setEscHi(selected_esc);
      delayMicroseconds(BIT_LO_US);
      setEscLo(selected_esc);
      delayMicroseconds(BIT_LO_US);
      setEscHi(selected_esc);
      delayMicroseconds(BIT_LO_US);
      setEscLo(selected_esc);
      delayMicroseconds(BIT_LO_US);
    }
    dat >>= 1;
  }
}

static void StkSendPacketHeader() {
  setEscOutput(selected_esc);
  StkSendByte(0xFF);
  StkSendByte(0xFF);
  StkSendByte(0x7F);
  ckSumOut = 0;
  StkSendByte(MESSAGE_START);
  StkSendByte(++SeqNumber);
}

static void StkSendPacketFooter() {
  StkSendByte(ckSumOut);
  setEscHi(selected_esc);
  delayMicroseconds(BIT_LO_US);
  setEscInput(selected_esc);
}

static int8_t stkReadBit() {
  const uint32_t btimer = micros();
  uint32_t timeoutTimer = btimer + STK_BIT_TIMEOUT;

  while (isEscHi(selected_esc)) {
    if (static_cast<int32_t>(micros() - timeoutTimer) > 0) {
      return -1;
    }
  }

  while (isEscLo(selected_esc)) {
    if (static_cast<int32_t>(micros() - timeoutTimer) > 0) {
      return -1;
    }
  }

  LastBitTime = micros() - btimer;
  if (LastBitTime <= HiLoTsh) {
    timeoutTimer += STK_BIT_TIMEOUT;
    while (isEscHi(selected_esc)) {
      if (static_cast<int32_t>(micros() - timeoutTimer) > 0) {
        return -1;
      }
    }
    while (isEscLo(selected_esc)) {
      if (static_cast<int32_t>(micros() - timeoutTimer) > 0) {
        return -1;
      }
    }
    return 0;
  }

  return 1;
}

static uint8_t stkReadByte(uint8_t *bt) {
  *bt = 0;
  for (uint8_t i = 0; i < 8; i++) {
    const int8_t bit = stkReadBit();
    if (bit == -1) {
      return 0;
    }
    if (bit == 1) {
      *bt |= (1U << i);
    }
  }

  ckSumIn ^= *bt;
  return 1;
}

static uint8_t StkReadLeader() {
  HiLoTsh = BIT_HI_US + BIT_LO_US;

  uint32_t waitcycl = STK_WAITCYLCES;
  if ((StkCmd == CMD_PROGRAM_EEPROM_ISP) || (StkCmd == CMD_CHIP_ERASE_ISP)) {
    waitcycl = STK_WAITCYLCES_EXT;
  } else if (StkCmd == CMD_SIGN_ON) {
    waitcycl = STK_WAITCYLCES_START;
  }

  for (; waitcycl > 0; waitcycl--) {
    if (stkReadBit() > -1) {
      break;
    }
  }

  if (waitcycl == 0) {
    return 0;
  }

  for (uint8_t i = 0; i < 10; i++) {
    if (stkReadBit() == -1) {
      return 0;
    }
  }

  HiLoTsh = (LastBitTime >> 1) + (LastBitTime >> 2);

  int8_t bit;
  do {
    bit = stkReadBit();
    if (bit == -1) {
      return 0;
    }
  } while (bit > 0);

  return 1;
}

static uint8_t StkRcvPacket(uint8_t *pstring) {
  uint8_t bt = 0;
  uint8_16_u Len;

  if (!StkReadLeader()) {
    return 0;
  }

  ckSumIn = 0;
  if (!stkReadByte(&bt) || (bt != MESSAGE_START)) {
    return 0;
  }
  if (!stkReadByte(&bt) || (bt != SeqNumber)) {
    return 0;
  }
  if (!stkReadByte(&Len.bytes[1]) || (Len.bytes[1] > 1)) {
    return 0;
  }
  if (!stkReadByte(&Len.bytes[0]) || (Len.bytes[0] < 1)) {
    return 0;
  }
  if (!stkReadByte(&bt) || (bt != TOKEN)) {
    return 0;
  }
  if (!stkReadByte(&bt) || (bt != StkCmd)) {
    return 0;
  }
  if (!stkReadByte(&bt) || (bt != STATUS_CMD_OK)) {
    return 0;
  }

  for (uint16_t i = 0; i < (Len.word - 2); i++) {
    if (!stkReadByte(pstring)) {
      return 0;
    }
    pstring++;
  }

  if (!stkReadByte(&bt)) {
    return 0;
  }
  return ckSumIn == 0;
}

static uint8_t _CMD_SPI_MULTI_EX(volatile uint8_t *resByte, uint8_t cmd, uint8_t adrHi, uint8_t adrLo) {
  StkCmd = CMD_SPI_MULTI;
  StkSendPacketHeader();
  StkSendByte(0);
  StkSendByte(8);
  StkSendByte(TOKEN);
  StkSendByte(CMD_SPI_MULTI);
  StkSendByte(4);
  StkSendByte(4);
  StkSendByte(0);
  StkSendByte(cmd);
  StkSendByte(adrHi);
  StkSendByte(adrLo);
  StkSendByte(0);
  StkSendPacketFooter();

  if (StkRcvPacket(StkInBuf)) {
    if ((StkInBuf[0] == 0x00) &&
        ((StkInBuf[1] == cmd) || (StkInBuf[1] == 0x00)) &&
        (StkInBuf[2] == 0x00)) {
      *resByte = StkInBuf[3];
    }
    return 1;
  }

  return 0;
}

static uint8_t _CMD_LOAD_ADDRESS(ioMem_t *pMem) {
  if ((pMem->D_FLASH_ADDR_H == 0xFF) && (pMem->D_FLASH_ADDR_L == 0xFF)) {
    return 1;
  }

  StkCmd = CMD_LOAD_ADDRESS;
  StkSendPacketHeader();
  StkSendByte(0);
  StkSendByte(5);
  StkSendByte(TOKEN);
  StkSendByte(CMD_LOAD_ADDRESS);
  StkSendByte(0);
  StkSendByte(0);
  StkSendByte(pMem->D_FLASH_ADDR_H);
  StkSendByte(pMem->D_FLASH_ADDR_L);
  StkSendPacketFooter();
  return StkRcvPacket(StkInBuf);
}

static uint8_t _CMD_READ_MEM_ISP(ioMem_t *pMem) {
  const uint8_t lenHi = pMem->D_NUM_BYTES > 0 ? 0 : 1;

  StkSendPacketHeader();
  StkSendByte(0);
  StkSendByte(4);
  StkSendByte(TOKEN);
  StkSendByte(StkCmd);
  StkSendByte(lenHi);
  StkSendByte(pMem->D_NUM_BYTES);
  StkSendByte(CmdFlashEepromRead);
  StkSendPacketFooter();
  return StkRcvPacket(pMem->D_PTR_I);
}

static uint8_t _CMD_PROGRAM_MEM_ISP(ioMem_t *pMem) {
  uint8_16_u Len;
  uint8_t lenLo = pMem->D_NUM_BYTES;
  const uint8_t lenHi = lenLo ? 0 : 1;

  if (lenLo) {
    Len.word = lenLo + 10;
  } else {
    Len.word = 256 + 10;
  }

  StkSendPacketHeader();
  StkSendByte(Len.bytes[1]);
  StkSendByte(Len.bytes[0]);
  StkSendByte(TOKEN);
  StkSendByte(StkCmd);
  StkSendByte(lenHi);
  StkSendByte(lenLo);
  StkSendByte(0);
  StkSendByte(0);
  StkSendByte(0);
  StkSendByte(0);
  StkSendByte(0);
  StkSendByte(0);
  StkSendByte(0);

  do {
    StkSendByte(*pMem->D_PTR_I);
    pMem->D_PTR_I++;
    lenLo--;
  } while (lenLo);

  StkSendPacketFooter();
  return StkRcvPacket(StkInBuf);
}

static uint8_t Stk_SignOn() {
  StkCmd = CMD_SIGN_ON;
  StkSendPacketHeader();
  StkSendByte(0);
  StkSendByte(1);
  StkSendByte(TOKEN);
  StkSendByte(CMD_SIGN_ON);
  StkSendPacketFooter();
  return StkRcvPacket(StkInBuf);
}

static uint8_t Stk_ConnectEx(uint8_32_u *pDeviceInfo) {
  if (Stk_SignOn()) {
    if (_CMD_SPI_MULTI_EX(&pDeviceInfo->bytes[1], signature_r, 0, 1)) {
      if (_CMD_SPI_MULTI_EX(&pDeviceInfo->bytes[0], signature_r, 0, 2)) {
        return 1;
      }
    }
  }
  return 0;
}

static uint8_t Stk_Chip_Erase() {
  StkCmd = CMD_CHIP_ERASE_ISP;
  StkSendPacketHeader();
  StkSendByte(0);
  StkSendByte(7);
  StkSendByte(TOKEN);
  StkSendByte(CMD_CHIP_ERASE_ISP);
  StkSendByte(20);
  StkSendByte(0);
  StkSendByte(0xAC);
  StkSendByte(0x88);
  StkSendByte(0x13);
  StkSendByte(0x76);
  StkSendPacketFooter();
  return StkRcvPacket(StkInBuf);
}

static uint8_t Stk_ReadFlash(ioMem_t *pMem) {
  if (_CMD_LOAD_ADDRESS(pMem)) {
    StkCmd = CMD_READ_FLASH_ISP;
    return _CMD_READ_MEM_ISP(pMem);
  }
  return 0;
}

static uint8_t Stk_ReadEEprom(ioMem_t *pMem) {
  if (_CMD_LOAD_ADDRESS(pMem)) {
    StkCmd = CMD_READ_EEPROM_ISP;
    return _CMD_READ_MEM_ISP(pMem);
  }
  return 0;
}

static uint8_t Stk_WriteFlash(ioMem_t *pMem) {
  if (_CMD_LOAD_ADDRESS(pMem)) {
    StkCmd = CMD_PROGRAM_FLASH_ISP;
    return _CMD_PROGRAM_MEM_ISP(pMem);
  }
  return 0;
}

static uint8_t Stk_WriteEEprom(ioMem_t *pMem) {
  if (_CMD_LOAD_ADDRESS(pMem)) {
    StkCmd = CMD_PROGRAM_EEPROM_ISP;
    return _CMD_PROGRAM_MEM_ISP(pMem);
  }
  return 0;
}

static uint8_t Connect(uint8_32_u *pDeviceInfo) {
  for (uint8_t i = 0; i < 3; i++) {
    if ((CurrentInterfaceMode != imARM_BLB) &&
        Stk_ConnectEx(pDeviceInfo) &&
        ((pDeviceInfo->words[0] == 0x9307) ||
         (pDeviceInfo->words[0] == 0x930A) ||
         (pDeviceInfo->words[0] == 0x930F) ||
         (pDeviceInfo->words[0] == 0x940B))) {
      CurrentInterfaceMode = imSK;
      return 1;
    }

    if (BL_ConnectEx(pDeviceInfo)) {
      if ((pDeviceInfo->words[0] > 0xE800) && (pDeviceInfo->words[0] < 0xF900)) {
        CurrentInterfaceMode = imSIL_BLB;
        return 1;
      }
      if ((pDeviceInfo->words[0] == 0x9307) ||
          (pDeviceInfo->words[0] == 0x930A) ||
          (pDeviceInfo->words[0] == 0x930F) ||
          (pDeviceInfo->words[0] == 0x940B)) {
        CurrentInterfaceMode = imATM_BLB;
        return 1;
      }
      if ((pDeviceInfo->bytes[1] > 0x00) &&
          (pDeviceInfo->bytes[1] < 0x90) &&
          (pDeviceInfo->bytes[0] == 0x06)) {
        CurrentInterfaceMode = imARM_BLB;
        return 1;
      }
    }
  }

  return 0;
}

static void processFourWayInterface() {
  uint8_t paramBuf[256];
  bool isExitScheduled = false;

  while (true) {
    uint8_t ESC = 0;
    uint8_t I_PARAM_LEN = 0;
    uint8_t CMD = 0;
    uint8_t ACK_OUT = ACK_OK;
    uint8_16_u CRC_check;
    uint8_16_u Dummy;
    uint8_t O_PARAM_LEN = 1;
    uint8_t *O_PARAM = &Dummy.bytes[0];
    uint8_t *InBuff = paramBuf;
    ioMem_t ioMem;
    bool timedOut = false;

    // Wait for 4-way start byte (0x2F). Exit if a 10s timeout occurs
    // or an MSP preamble ($) is received, allowing for session recovery.
    do {
      CRC_in.word = 0;
      if (readHostByteCrc(&ESC, 10000000UL)) {
        esc4wayRelease();
        return;
      }
      if (ESC == MSP_PREAMBLE_DOLLAR) {
        esc4wayRelease();
        mspState = MSP_STATE_GOT_DOLLAR;
        mspChecksum = 0;
        mspPayloadIndex = 0;
        return;
      }
    } while (ESC != cmd_Local_Escape);

    CRC_check.word = 0;
    Dummy.word = 0;
    ioMem.D_FLASH_ADDR_H = 0;
    ioMem.D_FLASH_ADDR_L = 0;
    ioMem.D_NUM_BYTES = 0;
    ioMem.D_PTR_I = paramBuf;

    timedOut = readHostByteCrc(&CMD, CMD_TIMEOUT_US) ||
               readHostByteCrc(&ioMem.D_FLASH_ADDR_H, ARG_TIMEOUT_US) ||
               readHostByteCrc(&ioMem.D_FLASH_ADDR_L, ARG_TIMEOUT_US) ||
               readHostByteCrc(&I_PARAM_LEN, ARG_TIMEOUT_US);

    if (!timedOut) {
      uint8_t i = I_PARAM_LEN;
      InBuff = paramBuf;
      do {
        timedOut = readHostByteCrc(InBuff++, DAT_TIMEOUT_US);
      } while ((--i > 0) && !timedOut);

      for (int8_t i = 1; (i >= 0) && !timedOut; i--) {
        timedOut = readHostByte(&CRC_check.bytes[i], CRC_TIMEOUT_US);
      }
    }

    if (!timedOut && (CRC_check.word == CRC_in.word)) {
      ACK_OUT = ACK_OK;
    } else {
      ACK_OUT = ACK_I_INVALID_CRC;
    }

    if (ACK_OUT == ACK_OK) {
      ioMem.D_PTR_I = paramBuf;

      switch (CMD) {
        case cmd_InterfaceTestAlive:
          if (isMcuConnected()) {
            switch (CurrentInterfaceMode) {
              case imATM_BLB:
              case imSIL_BLB:
              case imARM_BLB:
                if (!BL_SendCMDKeepAlive()) {
                  ACK_OUT = ACK_D_GENERAL_ERROR;
                }
                break;

              case imSK:
                if (!Stk_SignOn()) {
                  ACK_OUT = ACK_D_GENERAL_ERROR;
                }
                break;

              default:
                ACK_OUT = ACK_D_GENERAL_ERROR;
                break;
            }
            if (ACK_OUT != ACK_OK) {
              DeviceInfo.words[0] = 0;
            }
          }
          break;

        case cmd_ProtocolGetVersion:
          Dummy.bytes[0] = SERIAL_4WAY_PROTOCOL_VER;
          break;

        case cmd_InterfaceGetName:
          O_PARAM_LEN = strlen(SERIAL_4WAY_INTERFACE_NAME_STR);
          O_PARAM = reinterpret_cast<uint8_t *>(const_cast<char *>(SERIAL_4WAY_INTERFACE_NAME_STR));
          break;

        case cmd_InterfaceGetVersion:
          O_PARAM_LEN = 2;
          Dummy.bytes[0] = SERIAL_4WAY_VERSION_HI;
          Dummy.bytes[1] = SERIAL_4WAY_VERSION_LO;
          break;

        case cmd_InterfaceExit:
          isExitScheduled = true;
          break;

        case cmd_InterfaceSetMode:
          if ((paramBuf[0] >= imSIL_BLB) && (paramBuf[0] <= imARM_BLB)) {
            CurrentInterfaceMode = paramBuf[0];
          } else {
            ACK_OUT = ACK_I_INVALID_PARAM;
          }
          break;

        case cmd_DeviceReset: {
          bool rebootEsc = false;
          if (paramBuf[0] < escCount) {
            selected_esc = paramBuf[0];
            if (ioMem.D_FLASH_ADDR_L == 1) {
              rebootEsc = true;
            }
          } else {
            ACK_OUT = ACK_I_INVALID_CHANNEL;
            break;
          }

          switch (CurrentInterfaceMode) {
            case imSIL_BLB:
            case imATM_BLB:
            case imARM_BLB:
              BL_SendCMDRunRestartBootloader(&DeviceInfo);
              if (rebootEsc) {
                setEscOutput(selected_esc);
                setEscLo(selected_esc);
                delay(300);
                setEscHi(selected_esc);
              }
              // Keep the line OUTPUT-HIGH so the channel stays in the
              // crosstalk-safe idle state along with the other channels.
              setEscHi(selected_esc);
              setEscOutput(selected_esc);
              break;

            case imSK:
              break;

            default:
              ACK_OUT = ACK_I_INVALID_CMD;
              break;
          }

          DeviceInfo.words[0] = 0;
          break;
        }

        case cmd_DeviceInitFlash:
          DeviceInfo.words[0] = 0;
          if (paramBuf[0] < escCount) {
            selected_esc = paramBuf[0];
          } else {
            ACK_OUT = ACK_I_INVALID_CHANNEL;
            break;
          }

          O_PARAM_LEN = 4;
          O_PARAM = reinterpret_cast<uint8_t *>(&DeviceInfo);
          if (Connect(&DeviceInfo)) {
            DeviceInfo.bytes[3] = CurrentInterfaceMode;
          } else {
            DeviceInfo.words[0] = 0;
            ACK_OUT = ACK_D_GENERAL_ERROR;
          }
          break;

        case cmd_DeviceEraseAll:
          if (CurrentInterfaceMode == imSK) {
            if (!Stk_Chip_Erase()) {
              ACK_OUT = ACK_D_GENERAL_ERROR;
            }
          } else {
            ACK_OUT = ACK_I_INVALID_CMD;
          }
          break;

        case cmd_DevicePageErase:
          switch (CurrentInterfaceMode) {
            case imSIL_BLB:
            case imARM_BLB:
              Dummy.bytes[0] = paramBuf[0];
              if (CurrentInterfaceMode == imARM_BLB) {
                ioMem.D_FLASH_ADDR_H = Dummy.bytes[0] << 2;
              } else {
                ioMem.D_FLASH_ADDR_H = Dummy.bytes[0] << 1;
              }
              ioMem.D_FLASH_ADDR_L = 0;
              if (!BL_PageErase(&ioMem)) {
                ACK_OUT = ACK_D_GENERAL_ERROR;
              }
              break;

            default:
              ACK_OUT = ACK_I_INVALID_CMD;
              break;
          }
          break;

        case cmd_DeviceRead:
          ioMem.D_NUM_BYTES = paramBuf[0];
          switch (CurrentInterfaceMode) {
            case imSIL_BLB:
            case imATM_BLB:
            case imARM_BLB:
              if (!BL_ReadFlash(CurrentInterfaceMode, &ioMem)) {
                ACK_OUT = ACK_D_GENERAL_ERROR;
              }
              break;

            case imSK:
              if (!Stk_ReadFlash(&ioMem)) {
                ACK_OUT = ACK_D_GENERAL_ERROR;
              }
              break;

            default:
              ACK_OUT = ACK_I_INVALID_CMD;
              break;
          }
          if (ACK_OUT == ACK_OK) {
            O_PARAM_LEN = ioMem.D_NUM_BYTES;
            O_PARAM = paramBuf;
          }
          break;

        case cmd_DeviceReadEEprom:
          ioMem.D_NUM_BYTES = paramBuf[0];
          switch (CurrentInterfaceMode) {
            case imATM_BLB:
              if (!BL_ReadEEprom(&ioMem)) {
                ACK_OUT = ACK_D_GENERAL_ERROR;
              }
              break;

            case imSK:
              if (!Stk_ReadEEprom(&ioMem)) {
                ACK_OUT = ACK_D_GENERAL_ERROR;
              }
              break;

            default:
              ACK_OUT = ACK_I_INVALID_CMD;
              break;
          }
          if (ACK_OUT == ACK_OK) {
            O_PARAM_LEN = ioMem.D_NUM_BYTES;
            O_PARAM = paramBuf;
          }
          break;

        case cmd_DeviceWrite:
          ioMem.D_NUM_BYTES = I_PARAM_LEN;
          switch (CurrentInterfaceMode) {
            case imSIL_BLB:
            case imATM_BLB:
            case imARM_BLB:
              if (!BL_WriteFlash(&ioMem)) {
                ACK_OUT = ACK_D_GENERAL_ERROR;
              }
              break;

            case imSK:
              if (!Stk_WriteFlash(&ioMem)) {
                ACK_OUT = ACK_D_GENERAL_ERROR;
              }
              break;

            default:
              ACK_OUT = ACK_I_INVALID_CMD;
              break;
          }
          break;

        case cmd_DeviceWriteEEprom:
          ioMem.D_NUM_BYTES = I_PARAM_LEN;
          ACK_OUT = ACK_D_GENERAL_ERROR;
          switch (CurrentInterfaceMode) {
            case imSIL_BLB:
              ACK_OUT = ACK_I_INVALID_CMD;
              break;

            case imATM_BLB:
              if (BL_WriteEEprom(&ioMem)) {
                ACK_OUT = ACK_OK;
              }
              break;

            case imSK:
              if (Stk_WriteEEprom(&ioMem)) {
                ACK_OUT = ACK_OK;
              }
              break;

            default:
              ACK_OUT = ACK_I_INVALID_CMD;
              break;
          }
          break;

        case cmd_DeviceVerify:
          switch (CurrentInterfaceMode) {
            case imARM_BLB: {
              ioMem.D_NUM_BYTES = I_PARAM_LEN;
              const uint8_t verifyResult = BL_VerifyFlash(&ioMem);
              if (verifyResult == brSUCCESS) {
                ACK_OUT = ACK_OK;
              } else if (verifyResult == brERRORVERIFY) {
                ACK_OUT = ACK_I_VERIFY_ERROR;
              } else {
                ACK_OUT = ACK_D_GENERAL_ERROR;
              }
              break;
            }

            default:
              ACK_OUT = ACK_I_INVALID_CMD;
              break;
          }
          break;

        case cmd_DeviceC2CK_LOW:
        default:
          ACK_OUT = ACK_I_INVALID_CMD;
          break;
      }
    }

    CRCout.word = 0;
    writeHostByteCrc(cmd_Remote_Escape);
    writeHostByteCrc(CMD);
    writeHostByteCrc(ioMem.D_FLASH_ADDR_H);
    writeHostByteCrc(ioMem.D_FLASH_ADDR_L);
    writeHostByteCrc(O_PARAM_LEN);

    uint8_t i = O_PARAM_LEN;
    do {
      writeHostByteCrc(*O_PARAM);
      O_PARAM++;
      i--;
    } while (i > 0);

    writeHostByteCrc(ACK_OUT);
    writeHostByte(CRCout.bytes[1]);
    writeHostByte(CRCout.bytes[0]);
    Serial.flush();

    if (isExitScheduled) {
      esc4wayRelease();
      return;
    }
  }
}

#if BUILD_MODE == MODE_CONNECT_TEST
static const char *interfaceModeName(uint8_t mode) {
  switch (mode) {
    case imSIL_BLB: return "SIL_BLB";
    case imATM_BLB: return "ATM_BLB";
    case imSK:      return "STK500";
    case imARM_BLB: return "ARM_BLB";
    default:        return "unknown";
  }
}

static void runConnectTest() {
  static uint16_t pass = 0;
  Serial.print(F("=== connect test pass "));
  Serial.print(++pass);
  Serial.print(F(" (channels: "));
  Serial.print(NUM_ESC);
  Serial.println(F(") ==="));

  esc4wayInit();

  for (uint8_t ch = 0; ch < NUM_ESC; ch++) {
    Serial.print(F("ESC "));
    Serial.print(ch);
    Serial.print(F(" (pin D"));
    Serial.print(ESC_PINS[ch]);
    Serial.print(F("): "));

    selected_esc = ch;
    DeviceInfo.dword = 0;
    CurrentInterfaceMode = imC2;

    if (Connect(&DeviceInfo)) {
      Serial.print(interfaceModeName(CurrentInterfaceMode));
      Serial.print(F(" sig=0x"));
      Serial.print(DeviceInfo.words[0], HEX);
      Serial.print(F(" bootver=0x"));
      Serial.print(DeviceInfo.bytes[2], HEX);
      Serial.println(F(" OK"));
    } else {
      Serial.println(F("no response"));
    }
  }

  esc4wayRelease();
}
#endif

#if BUILD_MODE == MODE_PULSE_TEST
static void runPulseTest() {
  static bool pinsConfigured = false;
  if (!pinsConfigured) {
    for (uint8_t i = 0; i < NUM_ESC; i++) {
      setEscOutput(i);
      setEscLo(i);
    }
    pinsConfigured = true;
  }

  for (uint8_t i = 0; i < NUM_ESC; i++) {
    setEscHi(i);
  }
  delayMicroseconds(1500);
  for (uint8_t i = 0; i < NUM_ESC; i++) {
    setEscLo(i);
  }
  delayMicroseconds(18500);
}
#endif

#if BUILD_MODE == MODE_NORMAL
// Send a 50Hz servo frame (blocks for ~2ms).
static void emitMotorFrame() {
  uint16_t m[NUM_ESC];
  for (uint8_t i = 0; i < NUM_ESC; i++) {
    m[i] = motorTargets[i];
  }

  for (uint8_t i = 0; i < NUM_ESC; i++) {
    setEscHi(i);
  }

  const uint32_t start = micros();
  bool lowered[NUM_ESC] = {};
  uint8_t pending = NUM_ESC;
  while (pending > 0) {
    const uint32_t now = micros() - start;
    for (uint8_t i = 0; i < NUM_ESC; i++) {
      if (!lowered[i] && now >= m[i]) {
        setEscLo(i);
        lowered[i] = true;
        pending--;
      }
    }
  }
}

static void serviceMotors() {
  if (!motorsActive) {
    return;
  }

  const uint32_t now = millis();

  // Watchdog: if esc-configurator disconnects mid-test, drop to min throttle
  // after 500ms of silence and release the pins so the ESC sees a clean idle.
  if ((now - lastMotorCommandMs) >= MOTOR_WATCHDOG_MS) {
    for (uint8_t i = 0; i < NUM_ESC; i++) {
      motorTargets[i] = MOTOR_MIN_US;
      setEscInput(i);
    }
    motorsActive = false;
    return;
  }

  if ((now - lastMotorFrameMs) >= MOTOR_FRAME_MS) {
    lastMotorFrameMs = now;
    emitMotorFrame();
  }
}
#endif

void setup() {
  Serial.begin(115200);
  setupEscHardware();

  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

  for (uint8_t i = 0; i < 3; i++) {
    digitalWrite(LED_BUILTIN, HIGH);
    delay(60);
    digitalWrite(LED_BUILTIN, LOW);
    delay(60);
  }
}

void loop() {
#if BUILD_MODE == MODE_NORMAL
  processMspInput();
  serviceMotors();
#elif BUILD_MODE == MODE_CONNECT_TEST
  runConnectTest();
  delay(2000);
#elif BUILD_MODE == MODE_PULSE_TEST
  runPulseTest();
#else
  #error "Unknown BUILD_MODE"
#endif
}
