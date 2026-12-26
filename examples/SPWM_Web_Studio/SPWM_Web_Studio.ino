// SPDX-License-Identifier: GPL-3.0-or-later
// Optional ESP32 Wi-Fi Captive Portal "SPWM Bring-Up Studio"
// Starts SoftAP "ESP32-SPWM-STUDIO" (http://192.168.4.1) so you can tune
// Chip, RegProfile, RowMux, OE Look-Ahead, MSB bit, and test raw .rcfgx hex
// register payloads live from your phone or desktop browser!

#include <Arduino.h>
#include <WebServer.h>
#include <WiFi.h>
#include <ESP32-SPWM-MatrixPanel-DMA.h>

static const char *AP_SSID = "ESP32-SPWM-STUDIO";
static const char *AP_PASS = "spwm1234";

spwm::SpwmMatrixPanel    matrix;
spwm::SpwmRegisterFinder finder(matrix);
WebServer                server(80);

static String lastLog;
static void logSink(const char *text, void *) {
  Serial.print(text);
  lastLog += text;
  if (lastLog.length() > 2048) lastLog.remove(0, lastLog.length() - 2048);
}

static const char INDEX_HTML[] PROGMEM = R"HTML(
<!DOCTYPE html><html><head><meta name="viewport" content="width=device-width,initial-scale=1">
<title>ESP32 SPWM Bring-Up Studio</title>
<style>body{font-family:system-ui,sans-serif;background:#111;color:#eee;max-width:680px;margin:20px auto;padding:0 14px}
button{padding:10px 14px;margin:4px;border-radius:6px;border:none;background:#3a86ff;color:#fff;font-weight:600;cursor:pointer}
pre{background:#1b1f26;padding:12px;border-radius:8px;overflow:auto;font-size:12px}
textarea{width:100%;height:90px;background:#1b1f26;color:#eee;border:1px solid #333;border-radius:6px;font-family:monospace}
</style></head><body>
<h2>ESP32 S-PWM Bring-Up Studio</h2>
<div>
  <button onclick="cmd('d')">Cycle Chip</button>
  <button onclick="cmd('p')">Prev Reg</button>
  <button onclick="cmd('n')">Next Reg</button>
  <button onclick="cmd('m')">Cycle Mux</button>
  <button onclick="cmd('[')">LookAhead -2</button>
  <button onclick="cmd(']')">LookAhead +2</button>
  <button onclick="cmd('-')">MSB -1</button>
  <button onclick="cmd('+')">MSB +1</button>
  <button onclick="cmd('c')">Toggle RGB/Bcast</button>
  <button onclick="cmd('t')">Cycle Pattern</button>
  <button onclick="cmd('s')">Save NVS</button>
  <button onclick="cmd('e')">Export C++</button>
</div>
<h3>Live Custom Hex Registers (space-separated 4-digit hex)</h3>
<textarea id="hex" placeholder="0000 0100 021f 033f ..."></textarea><br>
<button onclick="sendHex()">Apply Custom Registers</button>
<pre id="out">Ready.</pre>
<script>
async function cmd(k){const r=await fetch('/cmd?k='+encodeURIComponent(k));document.getElementById('out').textContent=await r.text();}
async function sendHex(){const r=await fetch('/hex',{method:'POST',body:document.getElementById('hex').value});document.getElementById('out').textContent=await r.text();}
cmd('?');
</script></body></html>
)HTML";

void setup() {
  Serial.begin(115200);

  spwm::PanelConfig cfg;
  cfg.chip         = spwm::ChipType::FM6373;
  cfg.row_mux      = spwm::RowMuxType::BINARY_ABCDE;
  cfg.panel_width  = 128;
  cfg.panel_height = 64;
  cfg.scan_lines   = 32;
  cfg.pins         = spwm::Pins::seengreatS3();

  if (!matrix.begin(cfg)) {
    Serial.println("Panel begin() failed");
    while (true) delay(1000);
  }

  finder.setPrinter(logSink);
  finder.begin();

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASS);
  Serial.printf("Web Studio AP ready: %s -> http://%s\n", AP_SSID, WiFi.softAPIP().toString().c_str());

  server.on("/", HTTP_GET, []() { server.send_P(200, "text/html", INDEX_HTML); });
  server.on("/cmd", HTTP_GET, []() {
    lastLog = "";
    if (server.hasArg("k") && server.arg("k").length() > 0) {
      char k = server.arg("k")[0];
      if (k == '?') finder.printStatus();
      else finder.handleKey(k);
    }
    server.send(200, "text/plain", lastLog);
  });
  server.on("/hex", HTTP_POST, []() {
    lastLog = "";
    String body = server.arg("plain");
    spwm::RegisterProfile custom = finder.activeProfile();
    custom.reg_id = 999;
    custom.label = "Web Studio Live Hex";
    size_t count = 0;
    const char *p = body.c_str();
    while (*p && count < spwm::MAX_CONFIG_REGS) {
      while (*p && !isxdigit(static_cast<unsigned char>(*p))) ++p;
      if (!*p) break;
      char *endp = nullptr;
      unsigned long v = strtoul(p, &endp, 16);
      custom.r[count] = custom.g[count] = custom.b[count] = static_cast<uint16_t>(v & 0xFFFFu);
      ++count;
      p = endp;
    }
    if (count > 0) {
      custom.word_count = static_cast<uint8_t>(count);
      finder.applyCustomProfile(custom);
      server.send(200, "text/plain", lastLog);
    } else {
      server.send(400, "text/plain", "No hex words parsed.");
    }
  });
  server.begin();
}

void loop() {
  server.handleClient();
  finder.tick(millis());
  delay(2);
}
