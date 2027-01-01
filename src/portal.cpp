#include <WiFi.h>
#include <WebServer.h>
#include <Update.h>
#include <esp_wifi.h>
#include "epochtime.h"
#include "portal.h"
#include "radiomode_enum.h"
#include "txpower_enum.h"
#include "comprotocol_enum.h"
#include "freqplan.h"
#include "globals.h"


namespace {
class HtmlWriter
{
public:
    static constexpr size_t BUFFER_SIZE = 256;

    explicit HtmlWriter(WebServer& server)
        : server(server)
    {
    }

    void write(const char* data, size_t len)
    {
        while (len > 0) {
            size_t available = BUFFER_SIZE - pos;
            size_t count = min(available, len);

            memcpy(buffer + pos, data, count);

            pos += count;
            data += count;
            len -= count;

            if (pos == BUFFER_SIZE) {
                flush();
            }
        }
    }

    void print(const char* str)
    {
        if (str) {
            write(str, strlen(str));
        }
    }

    void print(char c)
    {
        write(&c, 1);
    }

    void print(int32_t value)
    {
        char temp[12];
        int len = snprintf(temp, sizeof(temp), "%ld", (long)value);

        if (len > 0) write(temp, len);
    }

    void print(uint32_t value)
    {
        char temp[11];
        int len = snprintf(temp, sizeof(temp), "%lu", (unsigned long)value);

        if (len > 0) write(temp, len);
    }

    void print(int64_t value)
    {
        char temp[21];

        int len = snprintf(temp, sizeof(temp), "%lld", (long long)value);

        if (len > 0 && (size_t)len < sizeof(temp)) {
            write(temp, (size_t)len);
        }
    }

    void print(float value, int precision = 2)
    {
        char temp[48];

        precision = constrain(precision, 0, 9);
#if 0
        if (isnan(value)) {
            print("nan");
            return;
        }

        if (isinf(value)) {
            print(value < 0 ? "-inf" : "inf");
            return;
        }
#endif
        int len = snprintf(temp, sizeof(temp), "%.*f", precision, (double)value);

        if (len > 0 && (size_t)len < sizeof(temp)) {
            write(temp, (size_t)len);
        }
    }

    void printHex(uint32_t value, uint8_t digits = 0)
    {
        static const char hex[] = "0123456789abcdef";
        char temp[8];
        uint8_t count = 0;

        do {
            temp[count++] = hex[value & 0x0F];
            value >>= 4;
        } while (value && count < sizeof(temp));

        while (count < digits && count < sizeof(temp)) {
            temp[count++] = '0';
        }

        while (count > 0) {
            print(temp[--count]);
        }
    }

    void println(const char* str)
    {
        print(str);
        print('\n');
    }

    void flush()
    {
        if (pos > 0) {
            server.sendContent(buffer, pos);
            pos = 0;
        }
    }

private:
    WebServer& server;
    char buffer[BUFFER_SIZE];
    size_t pos = 0;
};
} // namespace

// ---------------------------
// Global Objects
// ---------------------------
WebServer server(80);

String lastUploadStatus = emptyString;

static unsigned long apStartTime = 0;

static int _wifiTimeout_ms = -1;


// =============================
// HTML Header
static void sendHtmlHeader(HtmlWriter& html)
{
    html.println("<html><body>");

    html.print("<h2>NoSoftRF-");
    html.printHex(g_thisVehicle.address, 6);
    html.println(" Setup</h2>");

    html.println("<hr><form action='/save' method='POST'>");
}

// =============================
// HTML Settings
static void sendHtmlSettings(HtmlWriter& html)
{
    // Read preferences
    g_prefs.begin("settings", true);

    int16_t radioProto = g_prefs.getChar("radioproto", -1);
    int16_t comProto = g_prefs.getChar("comproto", -1);
    int16_t txpower = g_prefs.getChar("txpower", -1);
    int32_t uartSpeed = g_prefs.getInt("uartspeed", SERIAL_SPEED);
    int16_t mavlinkVersion = g_prefs.getChar("mavlinkversion", 2);
    int16_t wifiTimeOut = g_prefs.getChar("wifitimeout", 0);
    int16_t region = g_prefs.getChar("region", 0);

    g_prefs.end();

    // Validate settings

    if (comProto < 0 ||
        comProto >= (int8_t)CommunicationProtocol::COM_PROTO_NUMBER)
    {
        comProto = (int16_t)CommunicationProtocol::COM_MAVLINK;
    }

    if (radioProto < (int8_t)RadioMode::FANET ||
        radioProto >= (int8_t)RadioMode::RADIO_MODES_NUMBER)
    {
        radioProto = (int16_t)RadioMode::FANET;
    }

    if (txpower < (int8_t)TxPower::TX_POWER_OFF ||
        txpower >= (int8_t)TxPower::TX_POWER_NUMBER)
    {
        txpower = (int16_t)TxPower::TX_POWER_OFF;
    }

    // Region

    html.println("<label for='region'>Region:</label>");
    html.println("<select name='region' id='region'>");

    for (int i = 0; i < RF_BAND_COUNT; i++)
    {
        html.print("<option value='");
        html.print((int32_t)i);
        html.print("'");

        if (i == region) html.print(" selected");

        html.print(">");
        html.print(FreqPlan::getPlanName(i));
        html.println("</option>");
    }

    html.println("</select><br/>");

    // Radio protocol

    html.println("<label for='protocols'>Protocol:</label>");
    html.println("<select name='protocols' id='protocols'>");

    html.print("<option value='0'");
    if (radioProto == (int8_t)RadioMode::FANET) html.print(" selected");
    html.println(">FANET</option>");

    html.print("<option value='1'");
    if (radioProto == (int8_t)RadioMode::FALARM) html.print(" selected");
    html.println(">FALARM</option>");

    html.print("<option value='2'");
    if (radioProto == (int8_t)RadioMode::ADSL) html.print(" selected");
    html.println(">ADSL</option>");
#ifdef RADIO_MODULE_LR2021
    html.print("<option value='3'");
    if (radioProto == (int8_t)RadioMode::ADSB) html.print(" selected");
    html.println(">ADSB</option>");
#endif
    html.println("</select><br/>");

    // Transmit power

    html.println("<label for='txpower'>Tx Power:</label>");
    html.println("<select name='txpower' id='txpower'>");

    html.print("<option value='0'");
    if (txpower == (int8_t)TxPower::TX_POWER_OFF) html.print(" selected");
    html.println(">OFF</option>");

    html.print("<option value='1'");
    if (txpower == (int8_t)TxPower::TX_POWER_LOW) html.print(" selected");
    html.println(">LOW</option>");

    html.print("<option value='2'");
    if (txpower == (int8_t)TxPower::TX_POWER_FULL) html.print(" selected");
    html.println(">Full</option>");

    html.println("</select><br/>");

    // UART speed

    html.println("<label for='uartspeed'>UART Speed:</label>");
    html.println("<select name='uartspeed' id='uartspeed'>");

    html.print("<option value='57600'");
    if (uartSpeed == 57600) html.print(" selected");
    html.println(">57600</option>");

    html.print("<option value='115200'");
    if (uartSpeed == 115200) html.print(" selected");
    html.println(">115200</option>");

    html.println("</select><br/>");

    // Communication protocol

    html.println("<label for='comprotocol'>Com Protocol:</label>");
    html.println("<select name='comprotocol' id='comprotocol'>");

    html.print("<option value='0'");
    if (comProto == 0) html.print(" selected");
    html.println(">MAVLink</option>");

    html.print("<option value='1'");
    if (comProto == 1) html.print(" selected");
    html.println(">MSP</option>");

    html.println("</select><br/>");

    // MAVLink version

    html.println("<label for='mavlinkversion'>MAVLink Version:</label>");

    html.print("<select name='mavlinkversion' id='mavlinkversion'");
    if (comProto != 0) html.print(" disabled");
    html.println(">");

    html.print("<option value='1'");
    if (mavlinkVersion == 1) html.print(" selected");
    html.println(">1</option>");

    html.print("<option value='2'");
    if (mavlinkVersion == 2) html.print(" selected");
    html.println(">2</option>");

    html.println("</select><br/>");

    // Wi-Fi timeout

    html.println("<label for='wifitimeout'>Wi-Fi Switch Off:</label>");
    html.println("<select name='wifitimeout' id='wifitimeout'>");

    html.print("<option value='0'");
    if (wifiTimeOut == 0) html.print(" selected");
    html.println(">Never</option>");

    html.print("<option value='1'");
    if (wifiTimeOut == 1) html.print(" selected");
    html.println(">after 5 min</option>");

    html.print("<option value='2'");
    if (wifiTimeOut == 2) html.print(" selected");
    html.println(">after 10 min</option>");

    html.println("</select><br/>");

    // JavaScript

    html.print(R"rawliteral(
<script>
document.addEventListener('DOMContentLoaded', function() {

    const comProtocolSelect = document.getElementById('comprotocol');
    const mavlinkVersionSelect = document.getElementById('mavlinkversion');

    function updateMavlinkVersion() {
        mavlinkVersionSelect.disabled = comProtocolSelect.value != '0';
    }

    updateMavlinkVersion();

    comProtocolSelect.addEventListener('change', updateMavlinkVersion);
});
</script>

<br/>
<input type='submit' value='Save & Reboot'></form>
)rawliteral");
}


// =============================
// Firmware Update

static void sendHtmlFirmwareUpdate(HtmlWriter& html)
{
    html.print(R"rawliteral(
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

    xhr.onload = function()
    {
        if (xhr.status === 200 || xhr.status === 303)
        {
            document.getElementById("uploadStatus").innerHTML =
                "Rebooting...";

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
)rawliteral");
}


// =============================
// Statistics

static void sendHtmlStatistics(HtmlWriter& html)
{
    html.println("<hr><h3>Statistics</h3>");

    html.print("Packets Received: ");
    html.print((uint32_t)g_radioStatistics.packetsReceived);
    html.println("<br/>");

    html.print("Packets Sent: ");
    html.print((uint32_t)g_radioStatistics.packetsSent);
    html.println("<br/>");

    html.print("Invalid Length Packets: ");
    html.print((uint32_t)g_radioStatistics.invalidLengthPackets);
    html.println("<br/>");

    html.print("Invalid Packet Types: ");
    html.print((uint32_t)g_radioStatistics.invalidPacketTypes);
    html.println("<br/>");

    html.print("Invalid CRC Packets: ");
    html.print((uint32_t)g_radioStatistics.invalidCrcPackets);
    html.println("<br/>");

    html.print("FALARM V6 Packets: ");
    html.print((uint32_t)g_radioStatistics.flPacketsV6);
    html.println("<br/>");

    html.print("FALARM V7 Packets: ");
    html.print((uint32_t)g_radioStatistics.flPacketsV7);
    html.println("<br/>");

    html.print("Speed Filtered: ");
    html.print((uint32_t)g_radioStatistics.speedFiltered);
    html.println("<br/>");

    html.print("Radio Noise Floor: ");
    html.print((int32_t)(g_radioStatistics.radioNoiseFloor / 256));
    //html.print((float)g_radioStatistics.radioNoiseFloor / 256.0f, 1);
    html.println("<br/>");
}


// =============================
// Footer

static void sendHtmlFooter(HtmlWriter& html)
{
    html.println("<hr>");

    html.print("<b>FW Version: </b>");
    html.print(FW_VERSION);
    html.println("<br/>");

    html.print("<b>System Time: </b>");
    html.print(EpochTime::now());
    html.println("<br/>");

    html.print("<b>LAT: </b>");
    html.print(g_thisVehicle.lat);
    html.println("<br/>");

    html.print("<b>LON: </b>");
    html.print(g_thisVehicle.lon);
    html.println("<br/>");

    html.print("<b>ALT: </b>");
    html.print((int32_t)(g_thisVehicle.alt / 1000));
    html.println(" m (MSL)<br/>");

    html.print("<b>SATS: </b>");
    html.print((int32_t)g_thisVehicle.satellites_visible);
    html.println("<br/>");

    html.print("<b>GPS Fix: </b>");
    html.print((int32_t)g_thisVehicle.fix_type);
    html.println("d<br/>");

    html.println("</body></html>");
}

 // =============================
// Web handlers
static void handleRoot() {
    server.setContentLength(CONTENT_LENGTH_UNKNOWN);
    server.send(200, "text/html", "");

    HtmlWriter html(server);

    sendHtmlHeader(html);
    sendHtmlSettings(html);
    sendHtmlFirmwareUpdate(html);
    sendHtmlStatistics(html);
    sendHtmlFooter(html);

    html.flush();

    server.sendContent("");
}

static void handleSave() {
    int newProto       = server.arg("protocols").toInt();
    int txpower        = server.arg("txpower").toInt();
    int uartSpeed      = server.arg("uartspeed").toInt();
    int mavlinkVersion = server.arg("mavlinkversion").toInt();
    int comProtocol    = server.arg("comprotocol").toInt();
    int wifiTimeOut    = server.arg("wifitimeout").toInt();
    int region         = server.arg("region").toInt();

    g_prefs.begin("settings", false);
    g_prefs.putChar("radioproto", newProto);
    g_prefs.putChar("comproto", comProtocol);
    g_prefs.putChar("txpower", txpower);
    g_prefs.putInt("uartspeed", uartSpeed);
    g_prefs.putChar("wifitimeout", wifiTimeOut);
    g_prefs.putChar("region", region);
    if (comProtocol == 0) {
        g_prefs.putChar("mavlinkversion", mavlinkVersion);
    }
    g_prefs.end();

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
    snprintf(buffer, sizeof(buffer), "NoSoftRF-%06x", g_thisVehicle.address);

    IPAddress local_ip(192, 168, 1, 1);
    IPAddress gateway(192, 168, 1, 1);
    IPAddress subnet(255, 255, 255, 0);
    WiFi.softAPConfig(local_ip, gateway, subnet);

    WiFi.softAP(buffer);
    server.on("/", HTTP_GET, handleRoot);
    server.on("/save", HTTP_POST, handleSave);
    server.on("/update", HTTP_POST, handleUpdateFinish, handleUpdateUpload);
    server.on("/wifi_off", HTTP_GET, handleWiFiOff);
    server.on("/favicon.ico", HTTP_GET, []() {server.send(204);});
    server.begin();

    g_prefs.begin("settings", true);
    int16_t wifiTimeOut = g_prefs.getChar("wifitimeout", -1);
    g_prefs.end();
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
