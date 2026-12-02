const char *AP_ssid = "OBD2 Master";
const char *AP_password = "12345678";

// IPAddress AP_ip(192, 168, 0, 1);
// IPAddress AP_subnet(255, 255, 255, 0);
// IPAddress AP_gateway(192, 168, 0, 1);

IPAddress STA_ip;
IPAddress STA_gateway;
IPAddress STA_subnet;

void initWiFi() {
  if (!STA_ssid.isEmpty()) {
    if (!IP_address.isEmpty() &&
        STA_ip.fromString(IP_address) &&
        STA_gateway.fromString(Gateway) &&
        STA_subnet.fromString(SubnetMask)) {
      WiFi.config(STA_ip, STA_gateway, STA_subnet);
    }
    debugPrintln(F("WiFi Mode: STA"));
    WiFi.mode(WIFI_STA);
    WiFi.begin(STA_ssid.c_str(), STA_password.c_str());
    unsigned long previousMillis = millis();
    debugPrint(F("Trying to connect to "));
    debugPrintln(STA_ssid.c_str());
    while (WiFi.status() != WL_CONNECTED && millis() - previousMillis <= 3000) {
      debugPrint(F(". "));
      delay(500);
    }
    debugPrintln(F(""));
  }

  if (!STA_ssid.isEmpty() && WiFi.status() == WL_CONNECTED) {
    debugPrint(F("Connect to "));
    debugPrintln(STA_ssid.c_str());
    BlinkLed(100, 5);
  } else {
    // if (WiFi.softAPConfig(AP_ip, AP_gateway, AP_subnet));
    debugPrint(F("Not connected to "));
    debugPrintln(STA_ssid.c_str());
    debugPrintln(F("WiFi Mode: AP"));
    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_ssid, AP_password);
    BlinkLed(300, 1);
  }
}

void initWebServer() {
  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request) {
    AsyncWebServerResponse *response = request->beginResponse(SPIFFS, "/index.html.gz", "text/html");
    response->addHeader("Content-Encoding", "gzip");
    request->send(response);
  });

  server.on("/index.html", HTTP_GET, [](AsyncWebServerRequest *request) {
    AsyncWebServerResponse *response = request->beginResponse(SPIFFS, "/index.html.gz", "text/html");
    response->addHeader("Content-Encoding", "gzip");
    request->send(response);
  });
  server.serveStatic("/css", SPIFFS, "/css").setCacheControl("max-age=86400");
  server.serveStatic("/js", SPIFFS, "/js").setCacheControl("no-cache");
  server.serveStatic("/fonts", SPIFFS, "/fonts").setCacheControl("max-age=86400");

  server.on("/api/getData", HTTP_GET, [](AsyncWebServerRequest *request) {
    page = -1;
    Melody2();
    request->send(200, "application/json", JsonData());
  });
  server.on("/api/clearDTCs", HTTP_GET, [](AsyncWebServerRequest *request) {
    Melody2();
    clearDTC_Flag = true;
    request->send(200, "text/plain", "Succesfully");
  });
  server.on("/wifiOptions", HTTP_POST, [](AsyncWebServerRequest *request) {
    request->send(200, "text/plain", "Succesfully");
    String ssid = request->arg("SSID");
    String password = request->arg("WifiPassword");
    String ipAddress = request->arg("ipAddr");
    String subnetMask = request->arg("subnetMask");
    String gateway = request->arg("gateway");
    changeWifiSettings(ssid, password, ipAddress, subnetMask, gateway);
  });
  server.on("/protocolOptions", HTTP_POST, [](AsyncWebServerRequest *request) {
    request->send(200, "text/plain", "Succesfully");
    String protocol = request->arg("protocol");
    changeCommunicationProtocol(protocol);
  });

  server.on("/pidSelect", HTTP_POST, [](AsyncWebServerRequest *request) {
    int pidCount = request->args();

    if (pidCount == 0) {
      request->send(400, "text/plain", "No pids selected");
      return;
    }

    byte newDesired[MAX_SUPPORTED_PIDS];
    memset(newDesired, 0, sizeof(newDesired));
    int validCount = 0;

    for (int i = 0; i < pidCount && validCount < MAX_SUPPORTED_PIDS; i++) {
      long pidVal = request->arg(i).toInt();
      if (pidVal > 0 && pidVal <= 255) {
        newDesired[validCount++] = (byte)pidVal;
      }
    }

    if (validCount == 0) {
      request->send(400, "text/plain", "No valid pids selected");
      return;
    }

    memcpy(desiredLiveData, newDesired, sizeof(desiredLiveData));
    request->send(200, "text/plain", "Successfully received pids");
  });

#ifdef ESP32
  struct OtaUploadState {
    bool spiffsUpdated;
    bool firmwareUpdated;
    bool active;
    bool failed;
    int httpStatus;
    char errorMsg[64];
  };

  server.on(
    "/firmwareUpdate", HTTP_POST, [](AsyncWebServerRequest *request) {
      OtaUploadState *state = (OtaUploadState *)request->_tempObject;
      if (state == nullptr || (!state->spiffsUpdated && !state->firmwareUpdated && !state->failed)) {
        request->send(400, "text/plain", "No files uploaded.");
        return;
      }
      if (state->failed) {
        request->send(state->httpStatus ? state->httpStatus : 500, "text/plain", state->errorMsg);
        return;
      }

      String msg;
      if (state->spiffsUpdated && state->firmwareUpdated) {
        msg = "Firmware and SPIFFS updated successfully. Restarting...";
      } else if (state->firmwareUpdated) {
        msg = "Firmware updated successfully. Restarting...";
      } else {
        msg = "SPIFFS updated successfully. Restarting...";
      }

      request->send(200, "text/plain", msg);
      connectMelody();
      pendingRestartAt = millis() + 800;
      pendingRestart = true;
    },
    [](AsyncWebServerRequest *request, String filename, size_t index, uint8_t *data, size_t len, bool final) {
      OtaUploadState *state = (OtaUploadState *)request->_tempObject;
      if (state == nullptr) {
        state = (OtaUploadState *)calloc(1, sizeof(OtaUploadState));
        if (state == nullptr) {
          return;
        }
        request->_tempObject = state;
      }

      if (state->failed) {
        return;
      }

      if (filename.isEmpty() && index == 0 && len == 0 && final) {
        return;
      }

      String lowerName = filename;
      lowerName.toLowerCase();
      bool isSpiffs = (lowerName.indexOf("spiffs") >= 0);

      if (!index) {
        int command = isSpiffs ? U_SPIFFS : U_FLASH;
        if (!Update.begin(UPDATE_SIZE_UNKNOWN, command)) {
          state->failed = true;
          state->httpStatus = 500;
          snprintf(state->errorMsg, sizeof(state->errorMsg), "%s update failed to begin.", isSpiffs ? "SPIFFS" : "Firmware");
          return;
        }
        state->active = true;
      }

      if (state->active && len > 0 && Update.write(data, len) != len) {
        Update.abort();
        state->active = false;
        state->failed = true;
        state->httpStatus = 500;
        snprintf(state->errorMsg, sizeof(state->errorMsg), "Update failed during writing.");
        return;
      }

      if (final && state->active) {
        state->active = false;
        if (!Update.end(true)) {
          state->failed = true;
          state->httpStatus = 500;
          snprintf(state->errorMsg, sizeof(state->errorMsg), "Update failed to finalize.");
          return;
        }

        if (isSpiffs) {
          state->spiffsUpdated = true;
        } else {
          state->firmwareUpdated = true;
        }
      }
    });
#endif

  server.onNotFound([](AsyncWebServerRequest *request) {
    request->send_P(404, "text/plain", "404 Not found");
  });
  server.begin();
}

void initWebSocket() {
  server.addHandler(&ws);
  ws.onEvent(onEvent);
}

String JsonData() {
  String JSONtxt;
  JsonDocument jsonDoc;

  if (page == -1) {
    JsonObject liveData = jsonDoc.createNestedObject("LiveData");
    for (const auto &mapping : liveDataMappings) {
      if (isInArray(desiredLiveData, sizeof(desiredLiveData), mapping.pid)) {
        JsonObject pidObject = liveData.createNestedObject(mapping.jsonKey);
        pidObject["value"] = mapping.value;
        pidObject["unit"] = mapping.unit;
      }
    }
    jsonDoc["DTCs"] = joinStringsWithComma(storedDTCBuffer, MAX_DTC_COUNT);
  } else if (page == 1) {
    JsonObject liveData = jsonDoc.createNestedObject("LiveData");
    for (const auto &mapping : liveDataMappings) {
      if (isInArray(desiredLiveData, sizeof(desiredLiveData), mapping.pid)) {
        JsonObject pidObject = liveData.createNestedObject(mapping.jsonKey);
        pidObject["value"] = mapping.value;
        pidObject["unit"] = mapping.unit;
      }
    }
  } else if (page == 2) {
    jsonDoc["DTCs"] = joinStringsWithComma(storedDTCBuffer, MAX_DTC_COUNT);
    if (isInArray(supportedLiveData, sizeof(supportedLiveData), DISTANCE_TRAVELED_WITH_MIL_ON)) {
      const PidMapping *milDist = findPidMapping(liveDataMappings, LIVE_DATA_MAPPINGS_COUNT, DISTANCE_TRAVELED_WITH_MIL_ON);
      if (milDist != nullptr) {
        jsonDoc[milDist->jsonKey] = milDist->value;
      }
    }
  } else if (page == 3) {
    jsonDoc["DTCs"] = joinStringsWithComma(storedDTCBuffer, MAX_DTC_COUNT);
    JsonObject freezeFrame = jsonDoc.createNestedObject("FreezeFrame");
    for (const auto &mapping : freezeFrameMappings) {
      if (isInArray(supportedFreezeFrame, sizeof(supportedFreezeFrame), mapping.pid)) {
        JsonObject pidObject = freezeFrame.createNestedObject(mapping.jsonKey);
        pidObject["value"] = mapping.value;
        pidObject["unit"] = mapping.unit;
      }
    }
  } else if (page == 4) {
    if (isInArray(supportedLiveData, sizeof(supportedLiveData), VEHICLE_SPEED)) {
      const PidMapping *speedMapping = findPidMapping(liveDataMappings, LIVE_DATA_MAPPINGS_COUNT, VEHICLE_SPEED);
      if (speedMapping != nullptr) {
        jsonDoc[speedMapping->jsonKey] = speedMapping->value;
      }
    }
  } else if (page == 5) {
    jsonDoc["VIN"] = Vehicle_VIN;
    jsonDoc["ID"] = Vehicle_ID;
    jsonDoc["IDNum"] = Vehicle_ID_Num;
    jsonDoc["supportedLiveData"] = convertBytesToHexStringWithComma(supportedLiveData, sizeof(supportedLiveData));
    jsonDoc["supportedFreezeFrame"] = convertBytesToHexStringWithComma(supportedFreezeFrame, sizeof(supportedFreezeFrame));
    jsonDoc["supportedVehicleInfo"] = convertBytesToHexStringWithComma(supportedVehicleInfo, sizeof(supportedVehicleInfo));
  } else if (page == 6) {
    JsonObject liveData = jsonDoc.createNestedObject("SupportedLiveData");
    for (const auto &mapping : liveDataMappings) {
      if (isInArray(supportedLiveData, sizeof(supportedLiveData), mapping.pid)) {
        JsonObject pidObject = liveData.createNestedObject(mapping.jsonKey);
        pidObject["pid"] = mapping.pid;
      }
    }

    JsonArray desiredLiveDataArray = jsonDoc.createNestedArray("DesiredLiveData");
    for (size_t i = 0; i < sizeof(desiredLiveData); i++) {
      if (desiredLiveData[i] != 0) {
        desiredLiveDataArray.add(desiredLiveData[i]);
      }
    }
  }

  jsonDoc["selectedProtocol"] = selectedProtocol;
  jsonDoc["connectedProtocol"] = connectedProtocol;
  jsonDoc["Voltage"] = VOLTAGE;
  jsonDoc["vehicleStatus"] = connectionStatus;
  serializeJson(jsonDoc, JSONtxt);
  return JSONtxt;
}

void onEvent(AsyncWebSocket *server, AsyncWebSocketClient *client, AwsEventType type, void *arg, uint8_t *data, size_t len) {
  if (type == WS_EVT_DATA) {
    AwsFrameInfo *info = (AwsFrameInfo *)arg;
    if (info->final && info->index == 0 && info->len == len && info->opcode == WS_TEXT) {
      String message = "";
      message.reserve(len);
      for (size_t i = 0; i < len; i++) {
        message += (char)data[i];
      }

      if (message == "clear_dtc") {
        Melody2();
        clearDTC_Flag = true;
      } else if (message == "beep") {
        Melody2();
      } else if (message.startsWith("page")) {
        page = message.substring(4).toInt();
      }
    }
  }
}

void sendDataToServer() {
  ws.cleanupClients();
  if (ws.count() == 0) {
    return;
  }
  String jsonDataString = JsonData();
  ws.textAll(jsonDataString);
}