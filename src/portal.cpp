#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include <esp_wifi.h>
#include "epochtime.h"
#include "portal.h"
#include "radiomode_enum.h"
#include "txpower_enum.h"
#include "comprotocol_enum.h"
#include "globals.h"


// ---------------------------
// Global Objects
// ---------------------------
WebServer server(80);

String lastUploadStatus = emptyString;

static unsigned long apStartTime = 0;

static int _wifiTimeout_ms = -1;

// =============================
// Web handlers
static void handleRoot() {
    String html = "<html><body>";
    char buffer[20] = {0};
    snprintf(buffer, sizeof(buffer), "NoSoftRF-%06x", thisVehicle.address);

    html += "<h2>";
    html += buffer;
    html += " Setup</h2>";

    html += "<hr><form action='/save' method='POST'>";

    // Protocol list box
    prefs.begin("settings", true);
    int16_t radioProto = prefs.getChar("radioproto", -1);
    int16_t comProto = prefs.getChar("comproto", -1);
    int16_t txpower = prefs.getChar("txpower", -1);
    int32_t uartSpeed = prefs.getInt("uartspeed", SERIAL_SPEED);
    int16_t mavlinkVersion = prefs.getChar("mavlinkversion", 2);
    int16_t wifiTimeOut = prefs.getChar("wifitimeout", 0);
    prefs.end();

    if (comProto < 0 || comProto >= (int8_t)CommunicationProtocol::COM_PROTO_NUMBER)
    {
        comProto = (int16_t)CommunicationProtocol::COM_MAVLINK;
    }

    if (radioProto <  (int8_t)RadioMode::FANET || radioProto >= (int8_t)RadioMode::RADIO_MODES_NUMBER)
    {
        radioProto = (int8_t)RadioMode::FANET;
    }

    html += "<label for='protocols'>Protocol:</label>";
    html += "<select name='protocols' id='protocols'>";

    // FANET option
    html += "<option value='0'";
    if (radioProto == (int8_t)RadioMode::FANET) {
        html += " selected";
    }
    html += ">FANET</option>";

    // FALARM option
    html += "<option value='1'";
    if (radioProto == (int8_t)RadioMode::FALARM) {
        html += " selected";
    }
    html += ">FALARM</option>";
    html += "</select>";
    html += "<br/>";


    // transmit power list box
    if (txpower < (int8_t)TxPower::TX_POWER_OFF ||
        txpower >= (int8_t)TxPower::TX_POWER_NUMBER)
    {
        txpower = (int8_t)TxPower::TX_POWER_OFF;
    }

    html += "<label for='txpower'>Tx Power:</label>";
    html += "<select name='txpower' id='txpower'>";

    // OFF option
    html += "<option value='0'";
    if (txpower == (int8_t)TxPower::TX_POWER_OFF) {
        html += " selected";
    }
    html += ">OFF</option>";

    // MIN option
    html += "<option value='1'";
    if (txpower == (int8_t)TxPower::TX_POWER_LOW) {
        html += " selected";
    }
    html += ">LOW</option>";

    // FULL option
    html += "<option value='2'";
    if (txpower == (int8_t)TxPower::TX_POWER_FULL) {
        html += " selected";
    }
    html += ">Full</option>";
    html += "</select>";
    html += "<br/>";


    // serial speed
    html += "<label for='uartspeed'>UART Speed:</label>";
    html += "<select name='uartspeed' id='uartspeed'>";
    // 57600 option
    html += "<option value='57600'";
    if (uartSpeed == 57600) {
        html += " selected";
    }
    html += ">57600</option>";
    // 115200 option
    html += "<option value='115200'";
    if (uartSpeed == 115200) {
        html += " selected";
    }
    html += ">115200</option>";
    html += "</select>";
    html += "<br/>";

    // communication protocol
    html += "<label for='comprotocol'>Com Protocol:</label>";
    html += "<select name='comprotocol' id='comprotocol'>";
    // MAVLink option
    html += "<option value='0'";
    if (comProto == 0) {
        html += " selected";
    }
    html += ">MAVLink</option>";
    // MSP option
    html += "<option value='1'";
    if (comProto == 1) {
        html += " selected";
    }
    html += ">MSP</option>";
    html += "</select>";
    html += "<br/>";

    // mavlink version
    html += "<label for='mavlinkversion'>MAVLink Version:</label>";
    html += "<select name='mavlinkversion' id='mavlinkversion'";
    if (comProto != 0) {
        html += " disabled";
    }
    html += ">";
    // mavlink 1 option
    html += "<option value='1'";
    if (mavlinkVersion == 1) {
        html += " selected";
    }
    html += ">1</option>";
    // mavlink 2 option
    html += "<option value='2'";
    if (mavlinkVersion == 2) {
        html += " selected";
    }
    html += ">2</option>";
    html += "</select>";
    html += "<br/>";

    // wi-fi switch off timeout
    html += "<label for='wifitimeout'>Wi-Fi Switch Off:</label>";
    html += "<select name='wifitimeout' id='wifitimeout'>";
    // never
    html += "<option value='0'";
    if (wifiTimeOut == 0) {
        html += " selected";
    }
    html += ">Never</option>";
    // After 5 minutes
    html += "<option value='1'";
    if (wifiTimeOut == 1) {
        html += " selected";
    }
    html += ">after 5 min</option>";
    // After 10 minutes
    html += "<option value='2'";
    if (wifiTimeOut == 2) {
        html += " selected";
    }
    html += ">after 10 min</option>";
    html += "</select>";
    html += "<br/>";

    html += R"rawliteral(
    <script>
    document.addEventListener('DOMContentLoaded', function() {
        const comProtocolSelect = document.getElementById('comprotocol');
        const mavlinkVersionSelect = document.getElementById('mavlinkversion');

        function updateMavlinkVersion() {
            // Enable MAVLink version only if MAVLink (value '0') is selected
            if (comProtocolSelect.value == '0') {
                mavlinkVersionSelect.disabled = false;
            } else {
                mavlinkVersionSelect.disabled = true;
            }
        }
        // Run once on page load
        updateMavlinkVersion();

        // Update dynamically when user changes comprotocol
        comProtocolSelect.addEventListener('change', updateMavlinkVersion);
    });
    </script>
    )rawliteral";

    html += "<br/>";
    html += "<input type='submit' value='Save & Reboot'></form>";

    // disable wifi
#if 0
    html += R"rawliteral(
    <hr>
    <button type="button" onclick="fetch('/wifi_off')">Disable WiFi</button>
    )rawliteral";
#endif

    // JS for POST actions
    html += R"rawliteral(
    <hr>
    <h3>Firmware update</h3>

    <input type="file" id="firmware" accept=".bin" required>

    <button type="button" onclick="uploadFirmware()">
        Upload
    </button>

    <span id="uploadStatus" style="margin-left:10px;"></span>

    <script>
    function uploadFirmware()
    {
        const fileInput = document.getElementById('firmware');

        if (fileInput.files.length === 0) {
            alert("Please select firmware");
            return;
        }

        const file = fileInput.files[0];

        const formData = new FormData();
        formData.append("update", file);

        const xhr = new XMLHttpRequest();

        // upload progress
        xhr.upload.onprogress = function(event)
        {
            if (event.lengthComputable)
            {
                const percent =
                    Math.round((event.loaded / event.total) * 100);

                document.getElementById("uploadStatus").innerHTML =
                    percent + "%";
            }
        };

        // upload finished
        xhr.onload = function()
        {
            if (xhr.status === 200 || xhr.status === 303)
            {
                document.getElementById("uploadStatus").innerHTML =
                    "Rebooting...";

                // wait a little before trying reloads
                setTimeout(waitForDevice, 2000);
            }
            else
            {
                document.getElementById("uploadStatus").innerHTML =
                    "Update failed";
            }
        };

        xhr.onerror = function()
        {
            document.getElementById("uploadStatus").innerHTML =
                "Upload error";
        };

        xhr.open("POST", "/update", true);
        xhr.send(formData);
    }

    function waitForDevice()
    {
        fetch("/", { cache: "no-store" })
            .then(() => {
                location.reload();
            })
            .catch(() => {
                setTimeout(waitForDevice, 1000);
            });
    }
    </script>
    )rawliteral";

    html += "<hr>";

    html += "<b>FW Version: </b>";
    html += String(FW_VERSION) + "<br/>";
    html += "<b>System Time: </b>";
    html += String(EpochTime::now()) + "<br/>";
    html += "<b>LAT: </b>";
    html += String(thisVehicle.lat) + "<br/>";
    html += "<b>LON: </b>";
    html += String(thisVehicle.lon) + "<br/>";
    html += "<b>ALT: </b>";
    html += String(thisVehicle.alt/1000) + " m (MSL)<br/>";
    html += "<b>SATS: </b>";
    html += String(thisVehicle.satellites_visible) + "<br/>";
    html += "<b>GPS Fix: </b>";
    html += String(thisVehicle.fix_type) + "d<br/>";

    html += "<hr>";
    html += "<h3>Statistics</h3>";
    html += "Packets Received: " + String(radioStatistics.packetsReceived) + "<br/>";
    html += "Packets Sent: " + String(radioStatistics.packetsSent) + "<br/>";
    html += "Invalid Length Packets: " + String(radioStatistics.invalidLengthPackets) + "<br/>";
    html += "Invalid Packet Types: " + String(radioStatistics.invalidPacketTypes) + "<br/>";
    html += "Invalid CRC Packets: " + String(radioStatistics.invalidCrcPackets) + "<br/>";
    html += "FALARM V6 Packets: " + String(radioStatistics.flPacketsV6) + "<br/>";
    html += "FALARM V7 Packets: " + String(radioStatistics.flPacketsV7) + "<br/>";
    html += "Speed Filtered: " + String(radioStatistics.speedFiltered) + "<br/>";

    html += "</body></html>";

    server.send(200, "text/html", html);
}

static void handleSave() {
    int newProto       = server.arg("protocols").toInt();
    int txpower        = server.arg("txpower").toInt();
    int uartSpeed      = server.arg("uartspeed").toInt();
    int mavlinkVersion = server.arg("mavlinkversion").toInt();
    int comProtocol    = server.arg("comprotocol").toInt();
    int wifiTimeOut    = server.arg("wifitimeout").toInt();

    prefs.begin("settings", false);
    prefs.putChar("radioproto", newProto);
    prefs.putChar("comproto", comProtocol);
    prefs.putChar("txpower", txpower);
    prefs.putInt("uartspeed", uartSpeed);
    prefs.putChar("wifitimeout", wifiTimeOut);
    if (comProtocol == 0) {
        prefs.putChar("mavlinkversion", mavlinkVersion);
    }
    prefs.end();

    // Tell the browser to go to root
    server.sendHeader("Location", "/", true); // true = replace
    server.send(303, "text/html", "Saved. Rebooting...");

    delay(1000);
    ESP.restart();
}

static void handleUpdateUpload()
{
  HTTPUpload& upload = server.upload();

  lastUploadStatus = "OTA: started";

  if (upload.status == UPLOAD_FILE_START)
  {
    // esp deinit is not needed because this call in synchonous
    // and esp_now events are cached only in the callback, so
    // esp_now should not interfere with the updating process
    // esp_now_deinit();
    Serial.printf("OTA: start %s\n", upload.filename.c_str());

    if (!Update.begin(UPDATE_SIZE_UNKNOWN))
    {
      lastUploadStatus = Update.errorString();
    }
  }
  else if (upload.status == UPLOAD_FILE_WRITE)
  {
    if (Update.write(upload.buf, upload.currentSize) != upload.currentSize)
    {
      lastUploadStatus = Update.errorString();
    }
  }
  else if (upload.status == UPLOAD_FILE_END)
  {
    if (Update.end(true))
    {
      //Serial.printf("OTA: success (%u bytes)\n", upload.totalSize);
      lastUploadStatus = String("OTA: success (") + String(upload.totalSize) + String(" bytes)");
    }
    else
    {
      lastUploadStatus = Update.errorString();
    }
  }
  else if (upload.status == UPLOAD_FILE_ABORTED)
  {
    Update.abort();
    lastUploadStatus = "OTA: aborted";
    //Serial.println("OTA: aborted");
  }
}

static void handleUpdateFinish()
{
  if (Update.hasError()) {
    server.send(500, "text/plain", "Update failed");
  } else {

    // Tell the browser to go to root
    server.sendHeader("Location", "/", true); // true = replace
    server.send(303, "text/plain", "Update OK. Rebooting...");

    delay(1000); // small delay to allow browser to receive the response
    ESP.restart();
  }
}

static void handleWiFiOff()
{
  server.send(200, "text/plain", "WiFi turning off...");

  delay(200); // let response go out

  WiFi.disconnect(true);   // optional but clean
  WiFi.mode(WIFI_OFF);     // this actually shuts it down
}

static void startPortal() {
    char buffer[20] = {0};
    snprintf(buffer, sizeof(buffer), "NoSoftRF-%06x", thisVehicle.address);

    IPAddress local_ip(192, 168, 1, 1);
    IPAddress gateway(192, 168, 1, 1);
    IPAddress subnet(255, 255, 255, 0);
    WiFi.softAPConfig(local_ip, gateway, subnet);

    WiFi.softAP(buffer);
    server.on("/", handleRoot);
    server.on("/save", HTTP_POST, handleSave);
    server.on("/update", HTTP_POST, handleUpdateFinish, handleUpdateUpload);
    server.on("/wifi_off", handleWiFiOff);
    server.begin();

    prefs.begin("settings", true);
    int16_t wifiTimeOut = prefs.getChar("wifitimeout", -1);
    prefs.end();
    if (wifiTimeOut == 0) {
        _wifiTimeout_ms = -1;
    } else if (wifiTimeOut == 1) {
        _wifiTimeout_ms = 5 * 60 * 1000; // 5 minutes
    } else if (wifiTimeOut == 2) {
        _wifiTimeout_ms = 10 * 60 * 1000; // 10 minutes
    }
    apStartTime = millis();
}

void portal_loop()
{
  if (WiFi.getMode() != WIFI_OFF)
  {
    server.handleClient();

    int numClients = WiFi.softAPgetStationNum();
    if (numClients > 0 || _wifiTimeout_ms < 0) {
        apStartTime = millis();
    }
    else if ( (apStartTime + _wifiTimeout_ms) < millis() )
    {
        handleWiFiOff();
    }
  }
}

void portal_init()
{
  startPortal();
}
