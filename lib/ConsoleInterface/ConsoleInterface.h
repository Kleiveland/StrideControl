#pragma once
#include <Arduino.h>
#include "ConsoleConfig.h"
#include "ConsoleTypes.h"

namespace stridecontrol {

class ConsoleInterface {
 public:
  ConsoleInterface();
  ~ConsoleInterface();

  ConsoleInterface(const ConsoleInterface&) = delete;
  ConsoleInterface& operator=(const ConsoleInterface&) = delete;

  bool begin(const ConsoleConfig& config = ConsoleConfig{}, ConsoleExecutionMode mode = ConsoleExecutionMode::HardwareMatrix);
  bool begin(ConsoleExecutionMode mode);
  void end();

  bool submit(const TreadmillCommand& command, TickType_t waitTicks = 0);
  bool receiveCommandEvent(CommandEvent& event, TickType_t waitTicks = 0);
  bool receivePhysicalButtonEvent(PhysicalButtonEvent& event, TickType_t waitTicks = 0);
  bool injectPhysicalButtonEvent(const PhysicalButtonEvent& event);

  bool isActive() const;
  bool isReady() const;
  void abortActiveCommand();

  ConsoleExecutionMode getExecutionMode() const;
  void registerCommandSink(ICommandIntentSink* sink);
  void triggerEmergencyStop(bool active);
  bool isEmergencyStopActive() const;
  uint32_t getBuzzerStartCount() const;

  ConsoleConfig configSnapshot() const;
  bool setClearMapping(const ButtonMapping& verifiedMapping);
  bool clearMappingVerified() const;

  ConsoleOutcome pressButton(ButtonId button, uint16_t holdMs, AckMetrics& metrics);

  static const char* version();

 private:
  struct Impl;
  Impl* impl_;
};

}  // namespace stridecontrol