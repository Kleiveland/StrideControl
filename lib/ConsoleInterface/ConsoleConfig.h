#pragma once
#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include "ConsoleTypes.h"

namespace stridecontrol {

// Priority must remain strictly BELOW ApplicationOrchestrator (priority 5) on Core 1
static constexpr UBaseType_t kConsoleCommandTaskPriority = 4;

struct ButtonMapping {
  ButtonId button = ButtonId::Unknown;
  uint8_t targetPhase = 0xFF;
  uint8_t activeO2 = 0xFF;
  uint8_t preloadPhase = 0xFF;
  uint8_t preloadO2 = 0xFF;
  bool verified = false;

  ButtonMapping() = default;
  ButtonMapping(ButtonId b, uint8_t tp, uint8_t ao, uint8_t pp, uint8_t po, bool v)
      : button(b), targetPhase(tp), activeO2(ao), preloadPhase(pp), preloadO2(po), verified(v) {}
};

struct ConsolePins {
  gpio_num_t txsOe = GPIO_NUM_2;               // X6 loose control lead (TXS0108E OE)
  gpio_num_t muteAll = GPIO_NUM_45;            // X5 loose control lead (MUTE via TXS 1: A8->B8)
  gpio_num_t estopIn = GPIO_NUM_18;
  gpio_num_t buzzerIn = GPIO_NUM_16;
  gpio_num_t speedPlusRelay = GPIO_NUM_39;     // SN74HC4066N SW1 (X4:2), NC loop: HIGH=closed/idle, LOW=open/press
  gpio_num_t speedMinusRelay = GPIO_NUM_38;    // SN74HC4066N SW2 (X4:1), NC loop: HIGH=closed/idle, LOW=open/press
  gpio_num_t inclinePlusSwitch = GPIO_NUM_1;   // SN74HC4066N SW3 (X4:3), NC loop: HIGH=closed/idle, LOW=open/press
  gpio_num_t inclineMinusSwitch = GPIO_NUM_21; // SN74HC4066N SW4 (X4:4), NC loop: HIGH=closed/idle, LOW=open/press
  int o1[5] = {7, 6, 41, 15, 8};
  int o2[8] = {5, 42, 10, 9, 12, 11, 3, 13};
};

struct ConsoleTiming {
  // Siffer timing basert på V5.6.2 analysen
  uint16_t digitHoldMs = 82;
  uint16_t firstDigitHoldMs = 120;
  uint16_t digitPauseMs = 50;
  uint16_t firstDigitPauseMs = 50;
  uint16_t instantHoldMs = 50;
  uint16_t postInstantPauseMs = 100;
  uint16_t preEnterPauseMs = 50;
  uint16_t enterHoldMs = 82;
  uint16_t enterPauseMs = 50;
  uint16_t clearHoldMs = 82;
  uint16_t postClearPauseMs = 300;
  uint16_t relayHoldMs = 50;
  uint16_t relayPauseMs = 35;
  uint16_t busToRelayDelayMs = 150;
  
  // ACK og Recovery timing
  uint16_t ackTimeoutMs = 450;
  uint16_t retryCooldownMs = 300;
  uint8_t maxLocalRetries = 1;
  uint8_t maxSequenceRestarts = 2;
  
  // Sikkerhet og poll-grenser
  uint32_t muteSwitchDelayUs = 50;
  uint32_t syncTimeoutMs = 30;
  uint32_t idleWaitTimeoutMs = 30;
  uint32_t phaseWatchdogMs = 35;
  uint32_t endSyncTimeoutMs = 35;
  uint32_t idleSwitchUs = 1200;
  uint32_t eventEndGapUs = 40000;
  uint32_t minBuzzerSegmentUs = 1000;
  uint32_t normalEnvelopeMaxUs = 110000;
  uint32_t ackGuardMs = 80;
  uint32_t passiveStableMs = 12;
  uint32_t passiveReleaseMs = 35;
  uint32_t passivePollMs = 2;
};

struct ConsoleConfig {
  ConsolePins pins{};
  ConsoleTiming timing{};
  uint8_t requestQueueDepth = 16;
  uint8_t commandEventQueueDepth = 48;
  uint8_t physicalEventQueueDepth = 24;
  
  ButtonMapping clearMapping{ButtonId::Clear, 0x0F, 0x81, 0xFF, 0xFF, true};
};

}  // namespace stridecontrol