void initSpiffs() {
  if (!SPIFFS.begin()) {
    while (1) {
      BlinkLed(1000, 100);
    }
  }
  debugPrintln(F("SPIFFS Init Successfully"));
}

void readSettings() {
  if (SPIFFS.exists("/settings.conf")) {
    File configFile = SPIFFS.open("/settings.conf", "r");
    if (!configFile) {
      debugPrintln(F("Failed to open /settings.conf for reading"));
      return;
    }
    while (configFile.available()) {
      String line = configFile.readStringUntil('\n');
      line.trim();
      if (line.startsWith("ssid=")) STA_ssid = line.substring(5);
      else if (line.startsWith("password=")) STA_password = line.substring(9);
      else if (line.startsWith("ipAddress=")) IP_address = line.substring(10);
      else if (line.startsWith("subnetMask=")) SubnetMask = line.substring(11);
      else if (line.startsWith("gateway=")) Gateway = line.substring(8);
      else if (line.startsWith("protocol=")) {
        String proto = line.substring(9);
        if (!proto.isEmpty()) selectedProtocol = proto;
      }
    }
    configFile.close();
  }
  if (selectedProtocol.isEmpty()) {
    selectedProtocol = "Automatic";
  }
}

void updateSetting(const String& key, const String& value) {
  String updatedSettings = "";
  bool found = false;
  String keyPrefix = key + "=";

  if (SPIFFS.exists("/settings.conf")) {
    File configFile = SPIFFS.open("/settings.conf", "r");
    if (configFile) {
      while (configFile.available()) {
        String line = configFile.readStringUntil('\n');
        line.trim();
        if (line.isEmpty()) continue;
        if (line.startsWith(keyPrefix)) {
          updatedSettings += keyPrefix + value + "\n";
          found = true;
        } else {
          updatedSettings += line + "\n";
        }
      }
      configFile.close();
    }
  }

  if (!found) {
    updatedSettings += keyPrefix + value + "\n";
  }

  File configFile = SPIFFS.open("/settings.conf", "w");
  if (!configFile) {
    debugPrintln(F("Failed to open /settings.conf for writing"));
    return;
  }
  configFile.print(updatedSettings);
  configFile.close();
}

void changeWifiSettings(String ssid, String password, String ipAddress, String subnetMask, String gateway) {
  updateSetting("ssid", ssid);
  updateSetting("password", password);
  updateSetting("ipAddress", ipAddress);
  updateSetting("subnetMask", subnetMask);
  updateSetting("gateway", gateway);
  pendingRestartAt = millis() + 500;
  pendingRestart = true;
}

void changeCommunicationProtocol(String communicationProtocol) {
  updateSetting("protocol", communicationProtocol);
  pendingProtocolValue = communicationProtocol;
  pendingProtocolChange = true;
}