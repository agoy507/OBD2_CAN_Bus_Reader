const int MAX_SUPPORTED_PIDS = 128;
const int MAX_DTC_COUNT = 32;
const size_t ISOTP_MAX_PAYLOAD = 128;

twai_message_t resultBuffer;
String storedDTCBuffer[MAX_DTC_COUNT];
String pendingDTCBuffer[MAX_DTC_COUNT];
byte supportedLiveData[MAX_SUPPORTED_PIDS];
byte desiredLiveData[MAX_SUPPORTED_PIDS];
byte supportedFreezeFrame[MAX_SUPPORTED_PIDS];
byte supportedOxygenSensor[MAX_SUPPORTED_PIDS];
byte supportedOtherComponents[MAX_SUPPORTED_PIDS];
byte supportedControlComponents[MAX_SUPPORTED_PIDS];
byte supportedVehicleInfo[MAX_SUPPORTED_PIDS];
bool twaiInitialized = false;

bool tryGetPID(uint8_t mode, uint8_t pid, float& outValue);
String getVehicleInfo(uint8_t pid);

void resetVehicleState() {
  connectedProtocol = "";
  Vehicle_VIN = "";
  Vehicle_ID = "";
  Vehicle_ID_Num = "";
  for (int i = 0; i < MAX_DTC_COUNT; i++) {
    storedDTCBuffer[i] = "";
    pendingDTCBuffer[i] = "";
  }
  memset(supportedLiveData, 0, sizeof(supportedLiveData));
  memset(desiredLiveData, 0, sizeof(desiredLiveData));
  memset(supportedFreezeFrame, 0, sizeof(supportedFreezeFrame));
  memset(supportedOxygenSensor, 0, sizeof(supportedOxygenSensor));
  memset(supportedOtherComponents, 0, sizeof(supportedOtherComponents));
  memset(supportedControlComponents, 0, sizeof(supportedControlComponents));
  memset(supportedVehicleInfo, 0, sizeof(supportedVehicleInfo));
  for (size_t i = 0; i < LIVE_DATA_MAPPINGS_COUNT; i++) {
    liveDataMappings[i].value = 0;
  }
  for (size_t i = 0; i < FREEZE_FRAME_MAPPINGS_COUNT; i++) {
    freezeFrameMappings[i].value = 0;
  }
}

void fetchVehicleInfo() {
  if (isInArray(supportedVehicleInfo, sizeof(supportedVehicleInfo), read_VIN)) {
    Vehicle_VIN = getVehicleInfo(read_VIN);
  }
  if (!connectionStatus) return;
  if (isInArray(supportedVehicleInfo, sizeof(supportedVehicleInfo), read_ID)) {
    Vehicle_ID = getVehicleInfo(read_ID);
  }
  if (!connectionStatus) return;
  if (isInArray(supportedVehicleInfo, sizeof(supportedVehicleInfo), read_ID_Num)) {
    Vehicle_ID_Num = getVehicleInfo(read_ID_Num);
  }
}

void obdTask() {
  if (clearDTC_Flag == true) {
    debugPrintln(F("Clearing DTCs"));
    clearDTCs();
    clearDTC_Flag = false;
    sendDataToServer();
  }
  //Check DTCs in page -1, 0, 2, 3, 5, 6
  if (page == -1 || page == 0 || page == 2 || page == 3 || page == 5 || page == 6) {
    if (millis() - lastDTCTime >= 1000) {
      readDTCs(read_storedDTCs);
      lastDTCTime = millis();
    }
  }
  //Get Desired LiveData in page -1 and 1
  if (page == -1 || page == 1) {
    for (const auto& mapping : liveDataMappings) {
      if (connectionStatus == false || (page != -1 && page != 1)) {
        return;
      }
      if (isInArray(desiredLiveData, sizeof(desiredLiveData), mapping.pid)) {
        getPID(read_LiveData, mapping.pid);
      }
    }
  }
  //Get DISTANCE_TRAVELED_WITH_MIL_ON in page 2 if is in supportedLiveData and DTCs detected
  else if (page == 2) {
    if (storedDTCBuffer[0] != "") {
      if (isInArray(supportedLiveData, sizeof(supportedLiveData), DISTANCE_TRAVELED_WITH_MIL_ON)) {
        getPID(read_LiveData, DISTANCE_TRAVELED_WITH_MIL_ON);
      }
    }
  }
  //Get All FreezeFrame values in page 3 if detected DTCs
  else if (page == 3) {
    if (storedDTCBuffer[0] != "") {
      for (const auto& mapping : freezeFrameMappings) {
        if (connectionStatus == false || page != 3) {
          return;
        }
        if (isInArray(supportedFreezeFrame, sizeof(supportedFreezeFrame), mapping.pid)) {
          getPID(read_FreezeFrame, mapping.pid);
        }
      }
    }
  }
  //Get Speed data in page 4
  else if (page == 4) {
    if (isInArray(supportedLiveData, sizeof(supportedLiveData), VEHICLE_SPEED)) {
      getPID(read_LiveData, VEHICLE_SPEED);
    }
  }
}

bool initOBD2() {
  if (connectionStatus) return true;

  debugPrintln(F("Initializing OBD2..."));
  struct ProtocolOption {
    const char* name;
    uint8_t bit;
    twai_timing_config_t speed;
  };

  ProtocolOption options[] = { { "11b250", 11, TWAI_TIMING_CONFIG_250KBITS() },
                               { "29b250", 29, TWAI_TIMING_CONFIG_250KBITS() },
                               { "11b500", 11, TWAI_TIMING_CONFIG_500KBITS() },
                               { "29b500", 29, TWAI_TIMING_CONFIG_500KBITS() } };

  for (auto& opt : options) {
    if (selectedProtocol == opt.name || selectedProtocol == "Automatic") {
      CAN_BIT = opt.bit;
      CAN_SPEED = opt.speed;
      debugPrint(F("Trying protocol: "));
      debugPrintln(opt.name);
      if (testConnection()) {
        connectionStatus = true;
        connectedProtocol = opt.name;
        debugPrintln(F("✅ OBD2 connection established with protocol: "));
        debugPrintln(opt.name);
        debugPrintln(F(""));
        return true;
      } else {
        debugPrint(F("❌ Failed to connect with protocol: "));
        debugPrintln(opt.name);
        debugPrintln(F(""));
      }
    }
  }

  return false;
}

void flushTwaiRxQueue() {
  if (!twaiInitialized) return;
  twai_message_t dummy;
  for (int i = 0; i < 64; i++) {
    if (twai_receive(&dummy, 0) != ESP_OK) {
      break;
    }
  }
}

bool isValidObdResponseId(const twai_message_t& msg) {
  if (CAN_BIT == 11) {
    return !msg.extd && msg.identifier >= 0x7E8 && msg.identifier <= 0x7EF;
  }
  if (CAN_BIT == 29) {
    return msg.extd && (msg.identifier & 0x1FFFFF00) == 0x18DAF100;
  }
  return false;
}

bool sendFlowControl(uint32_t ecuResponseId) {
  twai_message_t fc;
  memset(&fc, 0, sizeof(fc));
  if (CAN_BIT == 29) {
    fc.identifier = 0x18DA00F1 | ((ecuResponseId & 0xFF) << 8);
    fc.extd = 1;
  } else {
    fc.identifier = ecuResponseId - 8;
    fc.extd = 0;
  }
  fc.rtr = 0;
  fc.data_length_code = 8;
  fc.data[0] = 0x30;  // Flow Control: Continue To Send
  fc.data[1] = 0x00;  // Block Size: unlimited
  fc.data[2] = 0x00;  // STmin: 0 ms
  return twai_transmit(&fc, pdMS_TO_TICKS(1000)) == ESP_OK;
}

bool receiveIsoTpResponse(uint8_t expectedService, uint8_t* outPayload, size_t maxPayloadLen, size_t& outLen) {
  outLen = 0;
  if (!twaiInitialized || outPayload == nullptr || maxPayloadLen == 0) {
    return false;
  }

  const unsigned long timeoutMs = 500;
  unsigned long startTime = millis();

  while (millis() - startTime < timeoutMs) {
    unsigned long elapsed = millis() - startTime;
    unsigned long remaining = (elapsed < timeoutMs) ? (timeoutMs - elapsed) : 0;
    if (remaining == 0) break;

    twai_message_t response;
    if (twai_receive(&response, pdMS_TO_TICKS(remaining)) != ESP_OK) {
      continue;
    }
    if (!isValidObdResponseId(response) || response.data_length_code < 2) {
      continue;
    }

    uint8_t pciType = (response.data[0] >> 4) & 0x0F;

    if (pciType == 0x00) {
      uint8_t sfLen = response.data[0] & 0x0F;
      if (sfLen == 0 || sfLen > 7 || (size_t)(sfLen + 1) > response.data_length_code) {
        continue;
      }
      if (response.data[1] == 0x7F) {
        if (response.data_length_code >= 4 && response.data[3] == 0x78) {
          startTime = millis();
        }
        continue;
      }
      if (expectedService != 0 && response.data[1] != expectedService) {
        continue;
      }

      size_t copyLen = (sfLen <= maxPayloadLen) ? sfLen : maxPayloadLen;
      memcpy(outPayload, &response.data[1], copyLen);
      outLen = copyLen;
      unreceivedDataCount = 0;
      memcpy(&resultBuffer, &response, sizeof(twai_message_t));

      debugPrint(F("Received Data: ID: 0x"));
      debugPrintHex(response.identifier);
      debugPrint(F(", Data: "));
      for (int i = 0; i < response.data_length_code; i++) {
        debugPrintHex(response.data[i]);
        debugPrint(F(" "));
      }
      debugPrintln(F(""));
      return true;
    }

    if (pciType == 0x01) {
      if (response.data_length_code < 8) {
        continue;
      }
      uint16_t totalLen = ((uint16_t)(response.data[0] & 0x0F) << 8) | response.data[1];
      if (totalLen < 8 || totalLen > maxPayloadLen) {
        continue;
      }
      if (expectedService != 0 && response.data[2] != expectedService) {
        continue;
      }

      memcpy(outPayload, &response.data[2], 6);
      size_t received = 6;
      uint32_t ecuId = response.identifier;
      uint8_t expectedSeq = 1;

      if (!sendFlowControl(ecuId)) {
        debugPrintln(F("❌ Error sending Flow Control!"));
        break;
      }

      unsigned long cfStart = millis();
      while (received < totalLen && (millis() - cfStart < timeoutMs)) {
        unsigned long cfElapsed = millis() - cfStart;
        unsigned long cfRemaining = (cfElapsed < timeoutMs) ? (timeoutMs - cfElapsed) : 0;
        if (cfRemaining == 0) break;

        twai_message_t cf;
        if (twai_receive(&cf, pdMS_TO_TICKS(cfRemaining)) != ESP_OK) {
          continue;
        }
        if (cf.identifier != ecuId || cf.extd != response.extd || cf.data_length_code < 2) {
          continue;
        }
        if (((cf.data[0] >> 4) & 0x0F) != 0x02 || (cf.data[0] & 0x0F) != expectedSeq) {
          continue;
        }

        size_t avail = (size_t)cf.data_length_code - 1;
        size_t need = totalLen - received;
        size_t toCopy = (avail < need) ? avail : need;
        memcpy(&outPayload[received], &cf.data[1], toCopy);
        received += toCopy;
        expectedSeq = (expectedSeq + 1) & 0x0F;
        cfStart = millis();
      }

      if (received == totalLen) {
        outLen = received;
        unreceivedDataCount = 0;
        memcpy(&resultBuffer, &response, sizeof(twai_message_t));
        return true;
      }
      break;
    }
  }

  debugPrintln(F("OBD2 Timeout!"));
  unreceivedDataCount++;
  if (unreceivedDataCount > 2) {
    unreceivedDataCount = 0;
    if (connectionStatus) {
      stopTWAI();
      connectionStatus = false;
      digitalWrite(Led, HIGH);
      disconnectMelody();
      resetVehicleState();
    }
  }
  return false;
}

bool testConnection() {
  if (initTWAI()) {
    flushTwaiRxQueue();
    if (writeData(0x01, 0x00)) {
      uint8_t payload[ISOTP_MAX_PAYLOAD];
      size_t payloadLen = 0;
      if (receiveIsoTpResponse(0x41, payload, sizeof(payload), payloadLen) && payloadLen >= 6 && payload[1] == 0x00) {
        return true;
      }
    }
    stopTWAI();
  }
  return false;
}

bool initTWAI() {
  if (twaiInitialized) {
    stopTWAI();
  }

  debugPrintln(F("Setting up TWAI interface..."));

  twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT((gpio_num_t)CAN_txPin, (gpio_num_t)CAN_rxPin, TWAI_MODE_NORMAL);
  twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();
  twai_timing_config_t t_config = CAN_SPEED;
  g_config.rx_queue_len = 60;  // Received messages queue size
  g_config.tx_queue_len = 10;  // Transmit messages queue size

  if (twai_driver_install(&g_config, &t_config, &f_config) != ESP_OK) {
    debugPrintln(F("❌ Driver installation failed."));
    return false;
  }

  if (twai_start() != ESP_OK) {
    debugPrintln(F("❌ TWAI start failed."));
    twai_driver_uninstall();
    return false;
  }

  twaiInitialized = true;
  debugPrintln(F("✅ TWAI successfully initialized."));
  return true;
}

void stopTWAI() {
  if (!twaiInitialized) return;
  debugPrintln(F("Stopping TWAI..."));
  twai_stop();
  twai_driver_uninstall();
  twaiInitialized = false;
}

bool writeRawData(canMessage msg) {
  debugPrintln(F("Sending Raw Data: "));
  twai_message_t message;
  memset(&message, 0, sizeof(message));

  uint8_t copyLen = (msg.length <= 8) ? msg.length : 8;
  message.identifier = msg.id;
  message.rtr = msg.rtr;
  message.extd = msg.ide;
  message.data_length_code = copyLen;
  memcpy(message.data, msg.data, copyLen);

  debugPrint(F("ID: 0x"));
  debugPrintHex(message.identifier);
  debugPrint(F(" RTR: "));
  debugPrintHex(message.rtr);
  debugPrint(F(" IDE: "));
  debugPrintHex(message.extd);
  debugPrint(F(" Data: "));
  for (int i = 0; i < message.data_length_code; i++) {
    debugPrintHex(message.data[i]);
    debugPrint(F(" "));
  }
  debugPrintln(F(""));

  if (twai_transmit(&message, pdMS_TO_TICKS(1000)) == ESP_OK) {
    return true;
  } else {
    debugPrintln(F("❌ Error sending CAN message!"));
    return false;
  }
}

bool writeData(uint8_t mode, uint8_t pid) {
  twai_message_t message;
  uint8_t quearyLength = 0x02;  // Default query length

  if (mode == read_storedDTCs || mode == read_pendingDTCs || mode == clear_DTCs) {
    quearyLength = 0x01;
  } else if (mode == read_FreezeFrame || mode == test_OxygenSensors) {
    quearyLength = 0x03;
  } else {
    quearyLength = 0x02;
  }

  if (CAN_BIT == 29) {
    message.identifier = 0x18DB33F1;
    message.extd = 1;
  } else if (CAN_BIT == 11) {
    message.identifier = 0x7DF;
    message.extd = 0;
  } else {
    debugPrintln(F("Unsupported CAN_BIT value!"));
    return false;
  }

  message.rtr = 0;                 // Data frame
  message.data_length_code = 8;    // 8_byte data frame
  message.data[0] = quearyLength;  // Query length
  message.data[1] = mode;          // Mode
  message.data[2] = pid;           // PID
  message.data[3] = 0x00;          // Parameter
  message.data[4] = 0x00;
  message.data[5] = 0x00;
  message.data[6] = 0x00;
  message.data[7] = 0x00;

  debugPrint(F("Sending Data: ID: 0x"));
  debugPrintHex(message.identifier);
  // debugPrint(F(" RTR: "));
  // debugPrintHex(message.rtr);
  // debugPrint(F(" IDE: "));
  // debugPrintHex(message.extd);
  // debugPrint(F(" Length: "));
  // debugPrint(message.data_length_code);
  debugPrint(F(" Data: "));
  for (int i = 0; i < message.data_length_code; i++) {
    debugPrintHex(message.data[i]);
    debugPrint(F(" "));
  }
  debugPrintln(F(""));

  if (twai_transmit(&message, pdMS_TO_TICKS(1000)) == ESP_OK) {
    // debugPrintln(F("✅ CAN message sent successfully."));
    return true;
  } else {
    debugPrintln(F("❌ Error sending CAN message!"));
    return false;
  }
}

uint8_t readData() {
  uint8_t payload[ISOTP_MAX_PAYLOAD];
  size_t payloadLen = 0;
  if (receiveIsoTpResponse(0, payload, sizeof(payload), payloadLen)) {
    return resultBuffer.data_length_code;
  }
  return 0;
}

bool decodePidValue(uint8_t pid, uint8_t A, uint8_t B, uint8_t C, uint8_t D, float& outValue) {
  (void)C;
  (void)D;
  switch (pid) {
    case 0x01:                                      // Monitor Status Since DTC Cleared (bit encoded)
    case 0x02:                                      // Monitor Status Since DTC Cleared (bit encoded)
    case 0x03:                                      // Fuel System Status (bit encoded)
      outValue = A;
      return true;
    case 0x04:                                      // Engine Load (%)
      outValue = A * 100.0f / 255.0f;
      return true;
    case 0x05:                                      // Coolant Temperature (°C)
      outValue = A - 40.0f;
      return true;
    case 0x06:                                      // Short Term Fuel Trim Bank 1 (%)
    case 0x07:                                      // Long Term Fuel Trim Bank 1 (%)
    case 0x08:                                      // Short Term Fuel Trim Bank 2 (%)
    case 0x09:                                      // Long Term Fuel Trim Bank 2 (%)
      outValue = A * 100.0f / 128.0f - 100.0f;
      return true;
    case 0x0A:                                      // Fuel Pressure (kPa)
      outValue = A * 3.0f;
      return true;
    case 0x0B:                                      // Intake Manifold Absolute Pressure (kPa)
      outValue = A;
      return true;
    case 0x0C:                                      // RPM
      outValue = ((A * 256.0f) + B) / 4.0f;
      return true;
    case 0x0D:                                      // Speed (km/h)
      outValue = A;
      return true;
    case 0x0E:                                      // Timing Advance (°)
      outValue = A / 2.0f - 64.0f;
      return true;
    case 0x0F:                                      // Intake Air Temperature (°C)
      outValue = A - 40.0f;
      return true;
    case 0x10:                                      // MAF Flow Rate (grams/sec)
      outValue = ((A * 256.0f) + B) / 100.0f;
      return true;
    case 0x11:                                      // Throttle Position (%)
      outValue = A * 100.0f / 255.0f;
      return true;
    case 0x12:                                      // Commanded Secondary Air Status (bit encoded)
    case 0x13:                                      // Oxygen Sensors Present 2 Banks (bit encoded)
      outValue = A;
      return true;
    case 0x14:                                      // Oxygen Sensor 1A Voltage (V, %)
    case 0x15:                                      // Oxygen Sensor 2A Voltage (V, %)
    case 0x16:                                      // Oxygen Sensor 3A Voltage (V, %)
    case 0x17:                                      // Oxygen Sensor 4A Voltage (V, %)
    case 0x18:                                      // Oxygen Sensor 5A Voltage (V, %)
    case 0x19:                                      // Oxygen Sensor 6A Voltage (V, %)
    case 0x1A:                                      // Oxygen Sensor 7A Voltage (V, %)
    case 0x1B:                                      // Oxygen Sensor 8A Voltage (V, %)
      outValue = A / 200.0f;
      return true;
    case 0x1C:                                      // OBD Standards This Vehicle Conforms To (bit encoded)
    case 0x1D:                                      // Oxygen Sensors Present 4 Banks (bit encoded)
    case 0x1E:                                      // Auxiliary Input Status (bit encoded)
      outValue = A;
      return true;
    case 0x1F:                                      // Run Time Since Engine Start (seconds)
    case 0x21:                                      // Distance Traveled With MIL On (km)
      outValue = (A * 256.0f) + B;
      return true;
    case 0x22:                                      // Fuel Rail Pressure (kPa)
      outValue = ((A * 256.0f) + B) * 0.079f;
      return true;
    case 0x23:                                      // Fuel Rail Gauge Pressure (kPa)
      outValue = ((A * 256.0f) + B) * 10.0f;
      return true;
    case 0x24:                                      // Oxygen Sensor 1B (ratio, voltage)
    case 0x25:                                      // Oxygen Sensor 2B (ratio, voltage)
    case 0x26:                                      // Oxygen Sensor 3B (ratio, voltage)
    case 0x27:                                      // Oxygen Sensor 4B (ratio, voltage)
    case 0x28:                                      // Oxygen Sensor 5B (ratio, voltage)
    case 0x29:                                      // Oxygen Sensor 6B (ratio, voltage)
    case 0x2A:                                      // Oxygen Sensor 7B (ratio, voltage)
    case 0x2B:                                      // Oxygen Sensor 8B (ratio, voltage)
      outValue = ((A * 256.0f) + B) / 32768.0f;
      return true;
    case 0x2C:                                      // Commanded EGR (%)
      outValue = A * 100.0f / 255.0f;
      return true;
    case 0x2D:                                      // EGR Error (%)
      outValue = A * 100.0f / 128.0f - 100.0f;
      return true;
    case 0x2E:                                      // Commanded Evaporative Purge (%)
    case 0x2F:                                      // Fuel Tank Level Input (%)
      outValue = A * 100.0f / 255.0f;
      return true;
    case 0x30:                                      // Warm-ups Since Codes Cleared (count)
      outValue = A;
      return true;
    case 0x31:                                      // Distance Traveled Since Codes Cleared (km)
      outValue = (A * 256.0f) + B;
      return true;
    case 0x32:                                      // Evap System Vapor Pressure (Pa, signed 16-bit)
      outValue = (float)(int16_t)(((uint16_t)A << 8) | B) / 4.0f;
      return true;
    case 0x33:                                      // Absolute Barometric Pressure (kPa)
      outValue = A;
      return true;
    case 0x34:                                      // Oxygen Sensor 1C (current)
    case 0x35:                                      // Oxygen Sensor 2C
    case 0x36:                                      // Oxygen Sensor 3C
    case 0x37:                                      // Oxygen Sensor 4C
    case 0x38:                                      // Oxygen Sensor 5C
    case 0x39:                                      // Oxygen Sensor 6C
    case 0x3A:                                      // Oxygen Sensor 7C
    case 0x3B:                                      // Oxygen Sensor 8C
      outValue = ((A * 256.0f) + B) / 32768.0f;
      return true;
    case 0x3C:                                      // Catalyst Temperature Bank 1 Sensor 1 (°C)
    case 0x3D:                                      // Catalyst Temperature Bank 2 Sensor 1 (°C)
    case 0x3E:                                      // Catalyst Temperature Bank 1 Sensor 2 (°C)
    case 0x3F:                                      // Catalyst Temperature Bank 2 Sensor 2 (°C)
      outValue = ((A * 256.0f) + B) / 10.0f - 40.0f;
      return true;
    case 0x41:                                      // Monitor status this drive cycle (bit encoded)
      outValue = A;
      return true;
    case 0x42:                                      // Control module voltage (V)
      outValue = ((A * 256.0f) + B) / 1000.0f;
      return true;
    case 0x43:                                      // Absolute load value (%)
      outValue = ((A * 256.0f) + B) * 100.0f / 255.0f;
      return true;
    case 0x44:                                      // Fuel/Air commanded equivalence ratio (lambda)
      outValue = ((A * 256.0f) + B) / 32768.0f;
      return true;
    case 0x45:                                      // Relative throttle position (%)
      outValue = A * 100.0f / 255.0f;
      return true;
    case 0x46:                                      // Ambient air temp (°C)
      outValue = A - 40.0f;
      return true;
    case 0x47:                                      // Absolute throttle position B (%)
    case 0x48:                                      // Absolute throttle position C (%)
    case 0x49:                                      // Accelerator pedal position D (%)
    case 0x4A:                                      // Accelerator pedal position E (%)
    case 0x4B:                                      // Accelerator pedal position F (%)
    case 0x4C:                                      // Commanded throttle actuator (%)
      outValue = A * 100.0f / 255.0f;
      return true;
    case 0x4D:                                      // Time run with MIL on (min)
    case 0x4E:                                      // Time since trouble codes cleared (min)
      outValue = (A * 256.0f) + B;
      return true;
    case 0x4F:                                      // Max values for sensors (ratio, V, mA, kPa)
    case 0x50:                                      // Maximum value for air flow rate from mass air flow sensor (g/s)
    case 0x51:                                      // Fuel Type (bit encoded)
      outValue = A;
      return true;
    case 0x52:                                      // Ethanol fuel (%)
      outValue = A * 100.0f / 255.0f;
      return true;
    case 0x53:                                      // Absolute evap system pressure (kPa)
      outValue = ((A * 256.0f) + B) / 200.0f;
      return true;
    case 0x54:                                      // Evap system vapor pressure (Pa)
      outValue = ((A * 256.0f) + B) - 32767.0f;
      return true;
    case 0x55:                                      // Short term secondary oxygen sensor trim, A: bank 1, B: bank 3 (%)
    case 0x56:                                      // Long term primary oxygen sensor trim, A: bank 1, B: bank 3 (%)
    case 0x57:                                      // Short term secondary oxygen sensor trim, A: bank 2, B: bank 4 (%)
    case 0x58:                                      // Long term secondary oxygen sensor trim, A: bank 2, B: bank 4 (%)
      outValue = A * 100.0f / 128.0f - 100.0f;
      return true;
    case 0x59:                                      // Fuel rail absolute pressure (kPa)
      outValue = ((A * 256.0f) + B) * 10.0f;
      return true;
    case 0x5A:                                      // Relative accelerator pedal position (%)
    case 0x5B:                                      // Hybrid battery pack remaining life (%)
      outValue = A * 100.0f / 255.0f;
      return true;
    case 0x5C:                                      // Engine oil temperature (°C)
      outValue = A - 40.0f;
      return true;
    case 0x5D:                                      // Fuel injection timing (°)
      outValue = ((A * 256.0f) + B) / 128.0f - 210.0f;
      return true;
    case 0x5E:                                      // Engine fuel rate (L/h)
      outValue = ((A * 256.0f) + B) / 20.0f;
      return true;
    case 0x5F:                                      // Emission requirements to which vehicle is designed (bit encoded)
      outValue = A;
      return true;
    case 0x61:                                      // Driver's demand engine - percent torque (%)
    case 0x62:                                      // Actual engine - percent torque (%)
      outValue = A - 125.0f;
      return true;
    case 0x63:                                      // Engine reference torque (Nm)
      outValue = (A * 256.0f) + B;
      return true;
    default:
      return false;
  }
}

bool tryGetPID(uint8_t mode, uint8_t pid, float& outValue) {
  flushTwaiRxQueue();
  if (!writeData(mode, pid)) {
    return false;
  }

  uint8_t payload[ISOTP_MAX_PAYLOAD];
  size_t payloadLen = 0;
  if (!receiveIsoTpResponse(0x40 + mode, payload, sizeof(payload), payloadLen)) {
    return false;
  }

  size_t dataOffset = (mode == read_FreezeFrame) ? 3 : 2;
  if (payloadLen <= dataOffset || payload[1] != pid) {
    return false;
  }

  size_t dataBytesLen = payloadLen - dataOffset;
  uint8_t A = (dataBytesLen >= 1) ? payload[dataOffset] : 0;
  uint8_t B = (dataBytesLen >= 2) ? payload[dataOffset + 1] : 0;
  uint8_t C = (dataBytesLen >= 3) ? payload[dataOffset + 2] : 0;
  uint8_t D = (dataBytesLen >= 4) ? payload[dataOffset + 3] : 0;

  return decodePidValue(pid, A, B, C, D, outValue);
}

void getPID(uint8_t mode, uint8_t pid) {
  float value = 0;
  if (tryGetPID(mode, pid, value)) {
    updatePIDMapping(mode, pid, value);
    sendDataToServer();
  }
}

float getPIDValue(uint8_t mode, uint8_t pid) {
  float value = 0;
  if (!tryGetPID(mode, pid, value)) {
    return -1;
  }
  return value;
}

uint8_t readDTCs(uint8_t mode) {
  int dtcCount = 0;
  String* targetArray = nullptr;

  if (mode == read_storedDTCs) {
    targetArray = storedDTCBuffer;
  } else if (mode == read_pendingDTCs) {
    targetArray = pendingDTCBuffer;
  } else {
    return 0;  // Invalid mode
  }

  for (int i = 0; i < MAX_DTC_COUNT; i++) {
    targetArray[i] = "";
  }

  flushTwaiRxQueue();
  if (!writeData(mode, 0x00)) {
    return 0;
  }

  uint8_t payload[ISOTP_MAX_PAYLOAD];
  size_t payloadLen = 0;
  if (!receiveIsoTpResponse(0x40 + mode, payload, sizeof(payload), payloadLen)) {
    return 0;
  }

  if (payloadLen >= 2 && payload[0] == (0x40 + mode)) {
    uint8_t reportedCount = payload[1];
    size_t maxPairs = (payloadLen - 2) / 2;
    size_t pairsToRead = (reportedCount < maxPairs) ? reportedCount : maxPairs;
    for (size_t i = 0; i < pairsToRead && dtcCount < MAX_DTC_COUNT; i++) {
      uint8_t b1 = payload[2 + i * 2];
      uint8_t b2 = payload[2 + i * 2 + 1];

      if (b1 == 0 && b2 == 0) break;

      targetArray[dtcCount++] = decodeDTC(b1, b2);
    }
  }

  sendDataToServer();
  return dtcCount;
}

bool clearDTCs() {
  flushTwaiRxQueue();
  if (!writeData(clear_DTCs, 0x00)) {
    return false;
  }

  uint8_t payload[ISOTP_MAX_PAYLOAD];
  size_t payloadLen = 0;
  if (receiveIsoTpResponse(0x44, payload, sizeof(payload), payloadLen) && payloadLen >= 1 && payload[0] == 0x44) {
    for (int i = 0; i < MAX_DTC_COUNT; i++) {
      storedDTCBuffer[i] = "";
      pendingDTCBuffer[i] = "";
    }
    return true;
  }
  return false;
}

String getVehicleInfo(uint8_t pid) {
  flushTwaiRxQueue();
  if (!writeData(read_VehicleInfo, pid)) {
    return "";
  }

  uint8_t payload[ISOTP_MAX_PAYLOAD];
  size_t payloadLen = 0;
  if (!receiveIsoTpResponse(0x49, payload, sizeof(payload), payloadLen)) {
    return "";
  }

  if (payloadLen < 4 || payload[0] != 0x49 || payload[1] != pid) {
    return "";
  }

  uint8_t* infoData = &payload[3];
  size_t infoLen = payloadLen - 3;

  if (pid == read_VIN || pid == read_ID) {
    return convertHexToAscii(infoData, infoLen);
  } else if (pid == read_ID_Num) {
    return convertBytesToHexString(infoData, infoLen);
  }
  return "";
}

uint8_t readSupportedData(uint8_t mode) {
  int supportedCount = 0;
  size_t startIndex = 0;
  byte* targetArray = nullptr;

  if (mode == read_LiveData) {  // Mode 01
    startIndex = 2;
    targetArray = supportedLiveData;
  } else if (mode == read_FreezeFrame) {  // Mode 02
    startIndex = 3;
    targetArray = supportedFreezeFrame;
  } else if (mode == test_OxygenSensors) {  // Mode 05
    startIndex = 3;
    targetArray = supportedOxygenSensor;
  } else if (mode == test_OtherComponents) {  // Mode 06
    startIndex = 2;
    targetArray = supportedOtherComponents;
  } else if (mode == control_OnBoardComponents) {  // Mode 08
    startIndex = 2;
    targetArray = supportedControlComponents;
  } else if (mode == read_VehicleInfo) {  // Mode 09
    startIndex = 2;
    targetArray = supportedVehicleInfo;
  } else {
    return 0;  // Invalid mode
  }

  memset(targetArray, 0, MAX_SUPPORTED_PIDS);

  uint8_t pidCmds[] = { SUPPORTED_PIDS_1_20, SUPPORTED_PIDS_21_40, SUPPORTED_PIDS_41_60, SUPPORTED_PIDS_61_80, SUPPORTED_PIDS_81_100 };

  for (int n = 0; n < 5; n++) {
    // Group 0 is always processed, others must be checked
    if (n != 0 && !isInArray(targetArray, MAX_SUPPORTED_PIDS, pidCmds[n])) break;

    flushTwaiRxQueue();
    if (!writeData(mode, pidCmds[n])) break;

    uint8_t payload[ISOTP_MAX_PAYLOAD];
    size_t payloadLen = 0;
    if (receiveIsoTpResponse(0x40 + mode, payload, sizeof(payload), payloadLen) &&
        payloadLen >= startIndex + 4 &&
        payload[0] == (0x40 + mode) &&
        payload[1] == pidCmds[n]) {
      int pidIndex = pidCmds[n];
      for (int i = 0; i < 4; i++) {
        uint8_t value = payload[startIndex + i];
        for (int bit = 7; bit >= 0; bit--) {
          if (((value >> bit) & 1) && supportedCount < MAX_SUPPORTED_PIDS) {
            targetArray[supportedCount++] = pidIndex + 1;
          }
          pidIndex++;
        }
      }
    } else {
      break;
    }
  }

  if (mode == read_LiveData) {
    memcpy(desiredLiveData, supportedLiveData, sizeof(desiredLiveData));
  }

  return supportedCount;
}
