#include <Arduino.h>
#include <WiFi.h>
#include <WiFiManager.h> // https://github.com/tzapu/WiFiManager
#include <Preferences.h>
#include <time.h>
#include <WebServer.h>
#include <Update.h>
#include <LittleFS.h>

// Podminena kompilace pro ruzny hardware
#if CONFIG_IDF_TARGET_ESP32S3 // Cílem je Heltec WiFi LoRa 32 V3
#include <U8g2lib.h>
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_cali.h"
#include "esp_adc/adc_cali_scheme.h"
#include "esp_task_wdt.h"
#endif

// Nastavte na 0 pro vytvoreni "release" verze bez serioveho vypisu, coz zmensuje velikost kodu.
constexpr bool DEBUG_ENABLED = false;
constexpr const char* FIRMWARE_VERSION = "1.2.0";

#if DEBUG_ENABLED
#define DEBUG_PRINT(...) Serial.print(__VA_ARGS__)
#define DEBUG_PRINTLN(...) Serial.println(__VA_ARGS__)
#define DEBUG_PRINTF(...) Serial.printf(__VA_ARGS__)
#else
#define DEBUG_PRINT(...)
#define DEBUG_PRINTLN(...)
#define DEBUG_PRINTF(...)
#endif

// NTP servers
constexpr const char* ntpServer = "pool.ntp.org";
constexpr long gmtOffset_sec = 1 * 3600;
constexpr int daylightOffset_sec = 3600;

// Timeout pro Watchdog v sekundach
constexpr int WDT_TIMEOUT = 10;

// Interval pro kontrolu WiFi pripojeni
constexpr unsigned long WIFI_CHECK_INTERVAL = 30000; // 30 sekund
unsigned long lastWifiCheckTime = 0;

// --- Konfigurace specificka pro hardware ---
#if CONFIG_IDF_TARGET_ESP32S3 // Cílem je Heltec WiFi LoRa 32 V3
    const int buttonPin = 0;
    const int LORA_RST_PIN = 12;
    const int VBAT_ADC_EN = 35;
    const int VBAT_ADC_PIN = 1;
    // Napěťový dělič na desce Heltec V3.1 se skládá z rezistorů 390kΩ a 100kΩ.
    // Teoretický přepočtový faktor je (390+100)/100 = 4.9.
    // V praxi se však ukázalo, že kvůli toleranci součástek je pro přesné měření
    // nutné použít empiricky odvozený kalibrační faktor.
    constexpr float BATTERY_CALIBRATION_FACTOR = 5.056;
    const int DEVICE1_PIN = 45;
    const int DEVICE2_PIN = 46;

#elif CONFIG_IDF_TARGET_ESP32C3 // Cílem je ESP32-C3 Dev Board
    // DULEZITE: Overte si cisla pinu pro vasi ESP32-C3 desku!
    const int buttonPin = 9; // Vestavene tlacitko na mnoha C3 deskach
    const int DEVICE1_PIN = 4;
    const int DEVICE2_PIN = 5;
    // nazev souboru musi byt definovan i pro ESP32-C3
    const char* batteryLogFile = "/battery_log.csv";


#else
    #error "Nepodporovany hardware. Tento kod je urcen pro ESP32-S3 nebo ESP32-C3."
#endif

// Pro lepsi citelnost kodu definujeme stavy zarizeni.
// Rele se typicky spinaji do LOW, proto ON = LOW.
enum class DeviceState {
    ON = LOW,
    OFF = HIGH
};
struct Device {
    const char* name;
    const char* displayName;
    const int pin;
    const char* id;
    int onHour;
    int onMinute;
    int offHour;
    int offMinute;
    bool manualOverride;
    DeviceState lastState;

    // Metody pro praci s ulozistem
    void load(Preferences& prefs) {
        char key[15];
        snprintf(key, sizeof(key), "%s_on_h", id);
        onHour = prefs.getInt(key, onHour);
        snprintf(key, sizeof(key), "%s_on_m", id);
        onMinute = prefs.getInt(key, onMinute);
        snprintf(key, sizeof(key), "%s_off_h", id);
        offHour = prefs.getInt(key, offHour);
        snprintf(key, sizeof(key), "%s_off_m", id);
        offMinute = prefs.getInt(key, offMinute);
    }

    void save(Preferences& prefs) {
        char key[15];
        snprintf(key, sizeof(key), "%s_on_h", id); prefs.putInt(key, onHour);
        snprintf(key, sizeof(key), "%s_on_m", id); prefs.putInt(key, onMinute);
        snprintf(key, sizeof(key), "%s_off_h", id); prefs.putInt(key, offHour);
        snprintf(key, sizeof(key), "%s_off_m", id); prefs.putInt(key, offMinute);
    }
};

Device devices[] = {
    {"Bublák", "Bublak", DEVICE1_PIN, "dev1", 10, 0, 20, 0, false, DeviceState::OFF},
    {"Světlo", "Svetlo", DEVICE2_PIN, "dev2", 13, 0, 20, 0, false, DeviceState::OFF}
};
const int NUM_DEVICES = sizeof(devices) / sizeof(devices[0]);

// Promenne pro obsluhu tlacitka
int buttonState = HIGH;         // Soucasny stabilni stav tlacitka
int lastButtonReading = HIGH;   // Posledni nacteny stav (pro debounce)
unsigned long lastDebounceTime = 0;
unsigned long debounceDelay = 50;

unsigned long buttonPressStartTime = 0;
constexpr unsigned long longPressDuration = 10000; // 10 sekund
bool longPressHandled = false;

WebServer server(80);
WiFiManager wm;
Preferences preferences; // Spolecne pro oba mody
#if CONFIG_IDF_TARGET_ESP32S3 // Cílem je Heltec WiFi LoRa 32 V3
float batteryVoltage = 0.0;
unsigned long lastBatteryReadTime = 0;
constexpr unsigned long batteryReadInterval = 5000; // Cist napeti kazdych 5 sekund

unsigned long lastLogTime = 0;
constexpr unsigned long logInterval = 5 * 60 * 1000; // Logovat kazdych 5 minut
const char* batteryLogFile = "/battery_log.csv";

adc_oneshot_unit_handle_t adc1_handle;
adc_cali_handle_t adc1_cali_handle = NULL;
bool adc_cali_enable = false;

// Heltec V3: SDA=17, SCL=18, RST=21, I2C address=0x3C
U8G2_SSD1306_128X64_NONAME_F_HW_I2C display(U8G2_R2, /* reset=*/ 21, /* clock=*/ 18, /* data=*/ 17);
unsigned long displayTimeout = 20000; // 20 seconds
unsigned long displayOnTime = 0;
bool displayIsOn = true;
#endif

// Funkce pro formatovani casu do poskytnuteho bufferu
bool getFormattedDateTime(char* buffer, size_t len, const char* format) {
    struct tm timeinfo;
    if (!getLocalTime(&timeinfo)) {
        snprintf(buffer, len, "N/A");
        return false;
    }
    strftime(buffer, len, format, &timeinfo);
    return true;
}

void turnDisplayOn(); // Deklarace funkce pro použití v setDeviceState

// Pomocna funkce pro nastaveni stavu zarizeni
void setDeviceState(Device& device, DeviceState state) {
    // Pokud se stav zmenil, zapneme displej a ulozime novy stav
    if (state != device.lastState) {
        turnDisplayOn();
        device.lastState = state;
    }
    // Fyzicke nastaveni pinu
    digitalWrite(device.pin, static_cast<int>(state));
}

// Funkce pro aktualizaci displeje
void updateDisplay() {
    #if CONFIG_IDF_TARGET_ESP32S3
    display.clearBuffer();
    display.setFont(u8g2_font_luRS10_tf);
    
    char line_buffer[48];

    if (WiFi.status() == WL_CONNECTED) {
        snprintf(line_buffer, sizeof(line_buffer), "IP: %s", WiFi.localIP().toString().c_str());
    } else {
        snprintf(line_buffer, sizeof(line_buffer), "WiFi odpojeno...");
    }
    display.drawStr(0, 12, line_buffer);

    for (int i = 0; i < NUM_DEVICES; i++) {
        snprintf(line_buffer, sizeof(line_buffer), "%s: %s", devices[i].displayName, (digitalRead(devices[i].pin) == static_cast<int>(DeviceState::ON)) ? "ZAPNUTO" : "VYPNUTO");
        display.drawStr(0, 28 + (i * 16), line_buffer);
    }

    snprintf(line_buffer, sizeof(line_buffer), "Baterie: %.2fV", batteryVoltage);
    display.drawStr(0, 60, line_buffer);

    display.sendBuffer();
    #endif
}

// Funkce pro zapnuti displeje
void turnDisplayOn() {
    #if CONFIG_IDF_TARGET_ESP32S3
    display.setPowerSave(0);
    updateDisplay();
    displayOnTime = millis();
    displayIsOn = true;
    #endif
}

// Funkce pro vypnuti displeje
void turnDisplayOff() {
    #if CONFIG_IDF_TARGET_ESP32S3
    display.setPowerSave(1);
    displayIsOn = false;
    #endif
}

// Funkce pro generovani stavu v JSON formatu
String getStatusJSON() {
    // Velikost bufferu: {"devices":[{},{}],"datetime_date":"","datetime_time":"","battery":}
    // Device: ~40B, Datetime: ~45B, Battery: ~15B, Zbytek: ~30B => 30 + 2*40 + 45 + 15 = 170. Volime 256.
    constexpr size_t JSON_BUFFER_SIZE = 256;
    char buffer[JSON_BUFFER_SIZE];
    char *p = buffer;
    const char *end = buffer + sizeof(buffer);

    p += snprintf(p, end - p, "{\"devices\":[");
    for (int i = 0; i < NUM_DEVICES; i++) {
        p += snprintf(p, end - p, "%s{\"state\":%d,\"manual\":%s}",
            (i > 0 ? "," : ""), // digitalRead vraci 0 (LOW) pro zapnuto
            digitalRead(devices[i].pin),
            devices[i].manualOverride ? "true" : "false"
        );
    }
    p += snprintf(p, end - p, "]");

    char dateStr[11];
    char timeStr[9];
    getFormattedDateTime(dateStr, sizeof(dateStr), "%d.%m.%Y");
    getFormattedDateTime(timeStr, sizeof(timeStr), "%H:%M:%S");

    p += snprintf(p, end - p, ",\"datetime_date\":\"%s\"", dateStr);
    p += snprintf(p, end - p, ",\"datetime_time\":\"%s\"", timeStr);

    #if CONFIG_IDF_TARGET_ESP32S3
    p += snprintf(p, end - p, ",\"battery\":%.2f", batteryVoltage);
    #endif
    p += snprintf(p, end - p, "}");
    return String(buffer);
}

// Pomocna funkce pro generovani HTML karty zarizeni
void sendDeviceCardHtml(int deviceIndex) {
    Device &d = devices[deviceIndex];
    bool isDeviceOn = (digitalRead(d.pin) == static_cast<int>(DeviceState::ON));
    
    char buffer[200];

    server.sendContent(F("<div class='card'>"));
    snprintf(buffer, sizeof(buffer), "<h2>%s</h2>", d.name);
    server.sendContent(buffer);

    // New control row with toggle switch
    server.sendContent(F("<div class='control-row'><div>"));
    snprintf(buffer, sizeof(buffer), "Stav: <b id='state-text-%d' class='status-text %s'>%s</b><br>Režim: <b id='mode-text-%d'>%s</b>",
        deviceIndex,
        isDeviceOn ? "status-on" : "status-off",
        isDeviceOn ? "ZAPNUTO" : "VYPNUTO",
        deviceIndex,
        d.manualOverride ? "Manuální" : "Automatický"
    );
    server.sendContent(buffer);
    server.sendContent(F("</div>"));

    snprintf(buffer, sizeof(buffer), "<label class='toggle-switch'><input type='checkbox' id='toggle-%d' %s onchange='toggleDevice(%d)'><span class='slider'></span></label>",
        deviceIndex,
        isDeviceOn ? "checked" : "",
        deviceIndex
    );
    server.sendContent(buffer);
    server.sendContent(F("</div>")); // close control-row

    snprintf(buffer, sizeof(buffer), "<p class='center-btn'><button onclick='setDeviceMode(%d, \"auto\")'>Nastavit Auto</button></p>", deviceIndex);
    server.sendContent(buffer);
    
    snprintf(buffer, sizeof(buffer), "<form method='post' action='/settimes'><input type='hidden' name='device' value='%d'>", deviceIndex);
    server.sendContent(buffer);
    
    snprintf(buffer, sizeof(buffer), "<p>Zapnutí: <input type='number' name='on_h' min='0' max='23' value='%d'> : <input type='number' name='on_m' min='0' max='59' value='%d'></p>", d.onHour, d.onMinute);
    server.sendContent(buffer);
    
    snprintf(buffer, sizeof(buffer), "<p>Vypnutí: <input type='number' name='off_h' min='0' max='23' value='%d'> : <input type='number' name='off_m' min='0' max='59' value='%d'></p>", d.offHour, d.offMinute);
    server.sendContent(buffer);
    
    server.sendContent(F("<p class='center-btn'><input type='submit' value='Uložit čas'></p></form></div>"));
}

// Funkce pro vytvoreni hlavni webove stranky
void createWebPage() {
    // Odeslani stranky po castech pro usporu pameti a velikosti kodu
    server.setContentLength(CONTENT_LENGTH_UNKNOWN);
    server.send(200, "text/html", ""); // Odesle hlavicku
    server.sendContent(F("<!DOCTYPE html><html><head><title>Akváriuuum</title><meta charset='UTF-8'><meta name='viewport' content='width=device-width, initial-scale=1.0'><link href='https://fonts.googleapis.com/css2?family=Roboto:wght@300;400;700&display=swap' rel='stylesheet'>"));
    server.sendContent(F("<style>"
        "body{font-family:'Roboto',-apple-system,BlinkMacSystemFont,'Segoe UI',sans-serif;background-color:#f4f7f6;color:#333;max-width:500px;margin:0 auto;padding:15px;}"
        "h1,h2{text-align:center;color:#00796b;font-weight:300;}h1{font-weight:400;margin-top:0;margin-bottom:20px;}"
        ".card{background-color:#fff;padding:20px;margin-bottom:20px;border-radius:12px;box-shadow:0 4px 12px rgba(0,0,0,0.08);text-align:left;}"
        ".card h2{margin-top:0;margin-bottom:15px;font-size:1.5em;font-weight:400;border-bottom:1px solid #eee;padding-bottom:10px;text-align:center;}"
        ".info-bar p{display:flex;justify-content:space-between;margin:0;font-size:0.9em;color:#555;}"
        "button,input[type=submit]{background-color:#00796b;color:#fff;border:none;padding:12px 20px;border-radius:8px;cursor:pointer;font-size:1em;transition:background-color .2s ease;font-weight:400;}"
        "button:hover,input[type=submit]:hover{background-color:#004d40;}"
        "input[type=submit]{background-color:#43a047;} input[type=submit]:hover{background-color:#2e7d32;}"
        "input[type=number]{width:50px;padding:8px;background-color:#f4f7f6;color:#333;border:1px solid #ddd;border-radius:6px;text-align:center;font-size:1em;}"
        ".control-row{display:flex;justify-content:space-between;align-items:center;margin-bottom:15px;}"
        ".toggle-switch{position:relative;display:inline-block;width:60px;height:34px;}"
        ".toggle-switch input{opacity:0;width:0;height:0;}"
        ".slider{position:absolute;cursor:pointer;top:0;left:0;right:0;bottom:0;background-color:#ccc;transition:.4s;border-radius:34px;}"
        ".slider:before{position:absolute;content:'';height:26px;width:26px;left:4px;bottom:4px;background-color:white;transition:.4s;border-radius:50%;}"
        "input:checked+.slider{background-color:#43a047;} input:checked+.slider:before{transform:translateX(26px);}"
        ".status-text{font-weight:bold;} .status-on{color:#43a047;} .status-off{color:#d32f2f;}"
        ".footer{text-align:center;margin-top:2em;color:#888;} .footer a{color:#00796b;}"
        ".footer .button-group{display:flex;gap:10px;justify-content:center;flex-wrap:wrap;margin-bottom:10px;}"
        ".center-btn{display:flex;justify-content:center;}"
        ".footer-info{font-size:0.8em;color:#999;margin-top:15px;}"
        "body.dark-mode{background-color:#222;color:#eee;}"
        "body.dark-mode .card{background-color:#333;color:#eee;box-shadow:0 4px 12px rgba(0,0,0,0.2);}"
        "body.dark-mode h1,body.dark-mode h2{color:#00bcd4;}"
        "body.dark-mode .card h2{border-bottom-color:#444;}"
        "body.dark-mode .info-bar p{color:#ccc;}"
        "body.dark-mode button,body.dark-mode input[type=submit]{background-color:#008C9E;color:#fff;} body.dark-mode button:hover,body.dark-mode input[type=submit]:hover{background-color:#006064;}"
        "body.dark-mode input[type=submit]{background-color:#4CAF50;} body.dark-mode input[type=submit]:hover{background-color:#388E3C;}"
        "body.dark-mode input[type=number]{background-color:#444;color:#eee;border-color:#666;}"
        "body.dark-mode .slider{background-color:#555;}"
        "body.dark-mode input:checked+.slider{background-color:#4CAF50;}"
        "body.dark-mode .status-on{color:#81c784;} body.dark-mode .status-off{color:#e57373;}"
        "body.dark-mode .footer a{color:#00bcd4;}"
        "body.dark-mode .footer-info{color:#777;}"
        "</style></head><body>"));
    
    char top_bar_buffer[128];

    char dateStr[11];
    char timeStr[9];
    getFormattedDateTime(dateStr, sizeof(dateStr), "%d.%m.%Y");
    getFormattedDateTime(timeStr, sizeof(timeStr), "%H:%M:%S");

    server.sendContent(F("<h1>Akvárium</h1>"));

    server.sendContent(F("<div class='card info-bar'><p>"));
    snprintf(top_bar_buffer, sizeof(top_bar_buffer), "<span id='datetime'>%s %s</span>", dateStr, timeStr);
    server.sendContent(top_bar_buffer);

    #if CONFIG_IDF_TARGET_ESP32S3
    snprintf(top_bar_buffer, sizeof(top_bar_buffer), "<span id='battery'>Baterie: %.2fV</span>", batteryVoltage);
    server.sendContent(top_bar_buffer);
    #endif
    server.sendContent(F("</p></div>"));

    for (int i = 0; i < NUM_DEVICES; i++) {
        sendDeviceCardHtml(i);
    }

    // Paticka s novou strukturou
    server.sendContent(F("<div class='footer'><h2>Ovládání desky</h2><div class='button-group'><a href='/settings'><button>Nastavení</button></a></div><button id='theme-toggle' style='margin-top:10px;'>Přepnout vzhled</button>"));

    // Informace o verzi a dobe behu
    unsigned long seconds = millis() / 1000;
    int days = seconds / (24 * 3600);
    seconds %= (24 * 3600);
    int hours = seconds / 3600;
    seconds %= 3600;
    int minutes = seconds / 60;
    char footer_info_buffer[100];
    snprintf(footer_info_buffer, sizeof(footer_info_buffer), "<p class='footer-info'>Verze: %s | Doba běhu: %d d, %d h, %d m</p>", FIRMWARE_VERSION, days, hours, minutes);
    server.sendContent(footer_info_buffer);
    server.sendContent(F("</div>")); // Konec .footer

    // JavaScript pro automatickou aktualizaci
    server.sendContent(F("<script>"));
    // --- Theme ---
    server.sendContent(F("const themeToggleBtn=document.getElementById('theme-toggle');const bodyEl=document.body;"));
    server.sendContent(F("function setTheme(theme){if(theme==='dark'){bodyEl.classList.add('dark-mode');themeToggleBtn.textContent='Světlý režim';}else{bodyEl.classList.remove('dark-mode');themeToggleBtn.textContent='Tmavý režim';}}"));
    server.sendContent(F("themeToggleBtn.addEventListener('click',()=>{const newTheme=bodyEl.classList.contains('dark-mode')?'light':'dark';localStorage.setItem('theme',newTheme);setTheme(newTheme);});"));
    // --- Status & Controls ---
    server.sendContent(F("function updateStatus(){fetch('/status').then(r=>r.json()).then(d=>{document.getElementById('datetime').textContent=d.datetime_date+' '+d.datetime_time;const bat=document.getElementById('battery');if(bat&&d.battery!==undefined)bat.textContent='Baterie: '+d.battery.toFixed(2)+'V';"));
    server.sendContent(F("d.devices.forEach((dev,i)=>{const s=document.getElementById('state-text-'+i),m=document.getElementById('mode-text-'+i),t=document.getElementById('toggle-'+i);if(s&&m&&t){const isOn=dev.state===0;s.textContent=isOn?'ZAPNUTO':'VYPNUTO';s.className=isOn?'status-text status-on':'status-text status-off';m.textContent=dev.manual?'Manuální':'Automatický';const oldOnChange=t.onchange;t.onchange=null;t.checked=isOn;t.onchange=oldOnChange;}});"));
    server.sendContent(F("}).catch(e=>console.error('Chyba aktualizace:',e));}"));
    server.sendContent(F("function toggleDevice(idx){const state=document.getElementById('toggle-'+idx).checked?'on':'off';fetch(`/set?device=${idx}&state=${state}`).then(r=>{if(r.ok)setTimeout(updateStatus,500);});}"));
    server.sendContent(F("function setDeviceMode(idx,mode){fetch(`/set?device=${idx}&mode=${mode}`).then(r=>{if(r.ok)setTimeout(updateStatus,500);});}"));
    // --- Init ---
    server.sendContent(F("document.addEventListener('DOMContentLoaded',()=>{const saved=localStorage.getItem('theme');setTheme(saved||'light');});"));
    server.sendContent(F("setInterval(updateStatus,5000);"));
    server.sendContent(F("</script></body></html>"));
    
    server.sendContent(""); // Ukonceni prenosu
}

// Funkce pro vytvoreni stranky s nastavenim
void createSettingsPage() {
    server.setContentLength(CONTENT_LENGTH_UNKNOWN);
    server.send(200, "text/html", "");
    server.sendContent(F("<!DOCTYPE html><html><head><title>Nastavení</title><meta charset='UTF-8'><meta name='viewport' content='width=device-width, initial-scale=1.0'><link href='https://fonts.googleapis.com/css2?family=Roboto:wght@300;400;700&display=swap' rel='stylesheet'>"));
    // Zkopirovany styl z createWebPage()
    server.sendContent(F("<style>"
        "body{font-family:'Roboto',-apple-system,BlinkMacSystemFont,'Segoe UI',sans-serif;background-color:#f4f7f6;color:#333;max-width:500px;margin:0 auto;padding:15px;}"
        "h1,h2{text-align:center;color:#00796b;font-weight:300;}h1{font-weight:400;margin-top:0;margin-bottom:20px;}"
        ".card{background-color:#fff;padding:20px;margin-bottom:20px;border-radius:12px;box-shadow:0 4px 12px rgba(0,0,0,0.08);text-align:left;}"
        ".card h2{margin-top:0;margin-bottom:15px;font-size:1.5em;font-weight:400;border-bottom:1px solid #eee;padding-bottom:10px;text-align:center;}"
        "button{background-color:#00796b;color:#fff;border:none;padding:12px 20px;border-radius:8px;cursor:pointer;font-size:1em;transition:background-color .2s ease;font-weight:400;}"
        "button:hover{opacity:0.8;}"
        ".footer{text-align:center;margin-top:2em;color:#888;} .footer a{color:#00796b;}"
        ".button-group{display:flex;flex-direction:column;gap:10px;align-items:stretch;margin-bottom:10px;}"
        ".button-group a button{width:100%;box-sizing:border-box;}"
        "body.dark-mode{background-color:#222;color:#eee;} body.dark-mode .card{background-color:#333;} body.dark-mode h1,body.dark-mode h2{color:#00bcd4;} body.dark-mode .card h2{border-bottom-color:#444;}"
        "body.dark-mode button{background-color:#008C9E;} body.dark-mode button:hover{background-color:#006064;} body.dark-mode .footer a{color:#00bcd4;}"
        "</style></head><body>"));
    
    server.sendContent(F("<h1>Nastavení</h1>"));
    server.sendContent(F("<div class='card'><h2>Správa zařízení</h2><div class='button-group'><a href='/restart'><button>Restartovat zařízení</button></a><a href='/update'><button>Aktualizace firmwaru</button></a></div></div>"));
    server.sendContent(F("<div class='card'><h2>Správa logu</h2><div class='button-group'><a href='/log/battery.csv' download><button>Stáhnout log</button></a><a href='/log/clear' onclick='return confirm(\"Opravdu smazat log baterie?\")'><button>Smazat log</button></a></div></div>"));
    server.sendContent(F("<div class='footer'><a href='/'><button>Zpět na hlavní stránku</button></a></div>"));

    // Skript pro prepinani vzhledu
    server.sendContent(F("<script>document.addEventListener('DOMContentLoaded',()=>{const e=localStorage.getItem('theme')||'light';'dark'===e?document.body.classList.add('dark-mode'):document.body.classList.remove('dark-mode')});</script></body></html>"));
    server.sendContent("");
}

// Funkce pro kontrolu casoveho planu (spolecna pro oba mody)
void checkSchedule(Device &device) {
    if (device.manualOverride) {
        return;
    }

    struct tm timeinfo;
    if (!getLocalTime(&timeinfo)) {
        return;
    }

    int currentMinutes = timeinfo.tm_hour * 60 + timeinfo.tm_min;
    int onMinutes = device.onHour * 60 + device.onMinute;
    int offMinutes = device.offHour * 60 + device.offMinute;

    bool shouldBeOn = false;
    if (onMinutes < offMinutes) {
        if (currentMinutes >= onMinutes && currentMinutes < offMinutes) {
            shouldBeOn = true;
        }
    } else { 
        if (currentMinutes >= onMinutes || currentMinutes < offMinutes) {
            shouldBeOn = true;
        }
    }

    if (shouldBeOn && digitalRead(device.pin) == static_cast<int>(DeviceState::OFF)) {
        setDeviceState(device, DeviceState::ON);
        DEBUG_PRINTF("%s se zapina automaticky.\n", device.name);
    } else if (!shouldBeOn && digitalRead(device.pin) == static_cast<int>(DeviceState::ON)) {
        setDeviceState(device, DeviceState::OFF);
        DEBUG_PRINTF("%s se vypina automaticky.\n", device.name);
    }
}

// Funkce pro precteni napeti baterie
#if CONFIG_IDF_TARGET_ESP32S3
void readBatteryVoltage() {
    // Cteni a prumerovani hodnoty z ADC pro stabilnejsi vysledek
    int adc_raw = 0;
    uint64_t adc_sum = 0;
    for (int i = 0; i < 16; i++) {
        adc_oneshot_read(adc1_handle, ADC_CHANNEL_0, &adc_raw);
        adc_sum += adc_raw;
        delay(1); // Kratka pauza mezi merenimi
    }
    adc_raw = adc_sum / 16;

    if (adc_cali_enable) {
        int voltage_mv = 0;
        adc_cali_raw_to_voltage(adc1_cali_handle, adc_raw, &voltage_mv);
        batteryVoltage = voltage_mv * BATTERY_CALIBRATION_FACTOR / 1000.0;
    }
    DEBUG_PRINTF("Battery voltage: %.2fV\n", batteryVoltage);
}
#endif

// Funkce pro logovani napeti baterie do souboru s efektivni rotaci podle velikosti
void logBatteryVoltage() {
    #if CONFIG_IDF_TARGET_ESP32S3
    // Jeden zaznam ma cca 25 bytu. 50KB / 25B = ~2000 zaznamu.
    constexpr size_t MAX_LOG_SIZE = 50 * 1024; // 50 kB
    const char* tempLogFile = "/battery_log.tmp";

    char timestamp[20];
    if (!getFormattedDateTime(timestamp, sizeof(timestamp), "%Y-%m-%d %H:%M:%S")) {
        return; // Nemame cas, nelze logovat
    }

    // Zkontrolujeme velikost souboru a pripadne provedeme rotaci.
    File file = LittleFS.open(batteryLogFile, "r");
    if (file && file.size() > MAX_LOG_SIZE) {
        DEBUG_PRINTF("Log dosahl limitu velikosti (%u > %u). Provadim rotaci...\n", file.size(), MAX_LOG_SIZE);
        
        File newLog = LittleFS.open(tempLogFile, "w");
        if (newLog) {
            // Preskocime prvni radek (nejstarsi zaznam)
            while(file.available() && file.read() != '\n'); 
            
            // Zkopirujeme zbytek souboru pomoci bufferu pro vyssi vykon
            uint8_t copy_buffer[256];
            while(file.available()){
                size_t bytes_read = file.read(copy_buffer, sizeof(copy_buffer));
                newLog.write(copy_buffer, bytes_read);
            }
            newLog.close();
            file.close(); // Zavreme stary log

            // Nahradime stary log novym
            LittleFS.remove(batteryLogFile);
            LittleFS.rename(tempLogFile, batteryLogFile);
        } else {
            DEBUG_PRINTLN("Chyba pri vytvareni docasneho logu pro rotaci.");
            file.close();
        }
    } else if (file) {
        file.close(); // Jen jsme kontrolovali, zavreme.
    }

    // Nyni pridame novy zaznam.
    file = LittleFS.open(batteryLogFile, "a");
    if (!file) { DEBUG_PRINTLN("Nepodarilo se otevrit soubor pro logovani!"); return; }
    file.printf("%s,%.2f\n", timestamp, batteryVoltage);
    size_t currentSize = file.size();
    file.close();
    DEBUG_PRINTF("Zapsano do logu. Nova velikost: %u B. Zaznam: %s, %.2fV\n", currentSize, timestamp, batteryVoltage);
    #endif
}

void configModeCallback (WiFiManager *myWiFiManager) {
  DEBUG_PRINTLN("Vstup do konfiguracniho modu");
  DEBUG_PRINTLN(WiFi.softAPIP());
  DEBUG_PRINTLN(myWiFiManager->getConfigPortalSSID());
  
  #if CONFIG_IDF_TARGET_ESP32S3
  display.clearBuffer();
  display.setFont(u8g2_font_luRS10_tf);
  display.drawStr(0, 12, "Konfigurace WiFi");
  display.drawStr(0, 28, "Pripojte se k siti:");
  display.drawStr(0, 44, myWiFiManager->getConfigPortalSSID().c_str());
  display.drawStr(0, 60, ("IP: " + WiFi.softAPIP().toString()).c_str());
  display.sendBuffer();
  #endif
}

void setup() {
    #if DEBUG_ENABLED
      Serial.begin(115200);
    #endif
    delay(100);

    // Inicializace uloziste a nacteni casu
    preferences.begin("akva-app", false); // false = read/write
    for (int i = 0; i < NUM_DEVICES; i++) {
        devices[i].load(preferences);
    }

    // setCpuFrequencyMhz(80); // Odstraneno omezeni frekvence CPU

    // Inicializace souboroveho systemu LittleFS (parametr 'true' zformatuje FS, pokud neexistuje)
    if(!LittleFS.begin(true)){
        DEBUG_PRINTLN("Chyba pri inicializaci LittleFS!");
    }

    #if CONFIG_IDF_TARGET_ESP32S3
        // Uvedeni LoRa cipu do resetu, aby nerusil mereni na sdilenem pinu GPIO1
        pinMode(LORA_RST_PIN, OUTPUT);
        digitalWrite(LORA_RST_PIN, LOW);

        pinMode(VBAT_ADC_EN, OUTPUT);
        digitalWrite(VBAT_ADC_EN, LOW);

        // --- Nová inicializace ADC pro ESP32-S3 ---
        // 1. Inicializace ADC jednotky
        adc_oneshot_unit_init_cfg_t init_config1 = {
            .unit_id = ADC_UNIT_1,
        };
        ESP_ERROR_CHECK(adc_oneshot_new_unit(&init_config1, &adc1_handle));

        // 2. Konfigurace ADC kanálu
        adc_oneshot_chan_cfg_t config = {
            .atten = ADC_ATTEN_DB_12,
            .bitwidth = ADC_BITWIDTH_DEFAULT,
        };
        ESP_ERROR_CHECK(adc_oneshot_config_channel(adc1_handle, ADC_CHANNEL_0, &config)); // GPIO1 je ADC1_CHANNEL_0

        // 3. Kalibrace ADC
        adc_cali_curve_fitting_config_t cali_config = {
            .unit_id = ADC_UNIT_1,
            .chan = ADC_CHANNEL_0,
            .atten = ADC_ATTEN_DB_12,
            .bitwidth = ADC_BITWIDTH_DEFAULT,
        };
        esp_err_t ret = adc_cali_create_scheme_curve_fitting(&cali_config, &adc1_cali_handle);
        adc_cali_enable = (ret == ESP_OK);
    #endif

    pinMode(buttonPin, INPUT_PULLUP);

    #if CONFIG_IDF_TARGET_ESP32S3
    display.begin();
    display.clearBuffer();
    #endif

    for (int i = 0; i < NUM_DEVICES; i++) {
        pinMode(devices[i].pin, OUTPUT);
        // Pocatecni stav je VYPNUTO (OFF)
        setDeviceState(devices[i], DeviceState::OFF);
    }

    // WiFiManager - spravce pripojeni
    // Pokud se WiFiManager prepne do rezimu AP, zavola se tato funkce
    wm.setAPCallback(configModeCallback);

    // Spusti konfiguracni portal, pokud se nepodari pripojit.
    // Jmeno AP (Access Point) bude "Akva-Setup".
    wm.autoConnect("Akva-Setup");

    DEBUG_PRINTLN("");
    DEBUG_PRINTLN("Pripojeno k WiFi!");
    DEBUG_PRINT("IP adresa: ");
    DEBUG_PRINTLN(WiFi.localIP());

    // Inicializace Watchdogu - AZ PO PRIPOJENI K WIFI
    // Predejde se tak restartu, pokud pripojeni nebo NTP synchronizace trva dele.
    #if CONFIG_IDF_TARGET_ESP32S3
    DEBUG_PRINTLN("Inicializace Watchdogu...");
    esp_task_wdt_config_t wdt_config = {
        .timeout_ms = WDT_TIMEOUT * 1000,
        .idle_core_mask = 0,
        .trigger_panic = true
    };
    esp_task_wdt_init(&wdt_config);
    esp_task_wdt_add(NULL); // Pridat soucasny task (loop) do sledovani
    #endif

    configTime(gmtOffset_sec, daylightOffset_sec, ntpServer);
    DEBUG_PRINTLN("\nCekam na NTP synchronizaci...");
    struct tm timeinfo;
    while (!getLocalTime(&timeinfo)) {
        DEBUG_PRINT(".");
        #if CONFIG_IDF_TARGET_ESP32S3
        esp_task_wdt_reset(); // Reset watchdogu behem cekani na cas
        #endif
        delay(1000);
    }
    DEBUG_PRINTLN("\nCas synchronizovan.");
    char fullDateTime[20];
    getFormattedDateTime(fullDateTime, sizeof(fullDateTime), "%d.%m.%Y %H:%M:%S");
    DEBUG_PRINTLN(fullDateTime);

    #if CONFIG_IDF_TARGET_ESP32S3
    DEBUG_PRINTLN("Mereni a logovani napeti baterie pri startu...");
    readBatteryVoltage(); // Zmerime napeti
    logBatteryVoltage();  // A hned ho zalogujeme
    #endif

    turnDisplayOn();

    server.on("/", HTTP_GET, []() {
      createWebPage();
    });

    server.on("/settings", HTTP_GET, []() {
        createSettingsPage();
    });

    // JSON endpoint pro ziskani aktualniho stavu
    server.on("/status", HTTP_GET, []() {
        server.send(200, "application/json", getStatusJSON());
    });

    // Univerzalni handler pro ovladani zarizeni
    server.on("/set", HTTP_GET, []() {
        if (!server.hasArg("device")) {
            server.send(400, "text/plain", "Chybi parametr 'device'");
            return;
        }
        int deviceIndex = server.arg("device").toInt();
        if (deviceIndex < 0 || deviceIndex >= NUM_DEVICES) {
            server.send(400, "text/plain", "Neplatny 'device'");
            return;
        }

        if (server.hasArg("state")) {
            DeviceState newState = (server.arg("state") == "on") ? DeviceState::ON : DeviceState::OFF;
            setDeviceState(devices[deviceIndex], newState);
            devices[deviceIndex].manualOverride = true;
            DEBUG_PRINTF("%s rucne %s. Planovac pozastaven.\n", devices[deviceIndex].name, (newState == DeviceState::ON) ? "zapnuto" : "vypnuto");
        } else if (server.hasArg("mode") && server.arg("mode") == "auto") {
            devices[deviceIndex].manualOverride = false;
            DEBUG_PRINTF("Planovac prevzal kontrolu nad %s.\n", devices[deviceIndex].name);
        }
        server.sendHeader("Location", "/", true);
        server.send(302, "text/plain", "OK");
    });

    server.on("/restart", HTTP_GET, []() {
        server.sendHeader("Location", "/", true);
        server.send(302, "text/plain", "Restarting...");
        delay(100);
        ESP.restart();
    });

    // Handler pro ulozeni novych casu
    server.on("/settimes", HTTP_POST, []() {
        int deviceIndex = server.arg("device").toInt();
        int on_h = server.arg("on_h").toInt();
        int on_m = server.arg("on_m").toInt();
        int off_h = server.arg("off_h").toInt();
        int off_m = server.arg("off_m").toInt();

        // Zakladni validace
        if (on_h < 0 || on_h > 23 || on_m < 0 || on_m > 59 ||
            off_h < 0 || off_h > 23 || off_m < 0 || off_m > 59) {
            server.send(400, "text/plain", "Neplatne hodnoty casu.");
            return;
        }

        if (deviceIndex >= 0 && deviceIndex < NUM_DEVICES) {
            Device &d = devices[deviceIndex];
            d.onHour = on_h;
            d.onMinute = on_m;
            d.offHour = off_h;
            d.offMinute = off_m;
            d.save(preferences);
            DEBUG_PRINTF("Nove casy pro %s ulozeny.\n", d.name);
        }

        server.sendHeader("Location", "/", true);
        server.send(302, "text/plain", "OK");
    });

    // Stranka pro OTA update
    server.on("/update", HTTP_GET, []() {
        server.send(200, "text/html", F("<!DOCTYPE html><html><head><title>Aktualizace OTA</title><meta charset='UTF-8'><meta name='viewport' content='width=device-width, initial-scale=1.0'><style>"
            "body{font-family:-apple-system,BlinkMacSystemFont,'Segoe UI',sans-serif;background-color:#222;color:#eee;max-width:500px;margin:0 auto;padding:15px;text-align:center;}"
            "h1{color:#00bcd4;font-weight:normal;}"
            "form{background-color:#333;padding:20px;margin-top:20px;border-radius:8px;}"
            "input[type=file]{color:#eee;}"
            "input[type=submit]{background-color:#008C9E;color:#fff;border:none;padding:10px 15px;border-radius:4px;cursor:pointer;font-size:1em;margin-top:15px;}"
            "input[type=submit]:hover{opacity:0.8;}"
            "</style></head><body><h1>Aktualizace firmwaru</h1><form method='POST' action='/update' enctype='multipart/form-data'><input type='file' name='update'><br><input type='submit' value='Nahrát'></form></body></html>"));
    });

    // Handler pro zpracovani nahraneho firmwaru
    server.on("/update", HTTP_POST, []() {
      server.sendHeader("Connection", "close");
      server.send(200, "text/plain", (Update.hasError()) ? "CHYBA" : "OK");
      ESP.restart();
    }, []() {
      HTTPUpload& upload = server.upload();
      if (upload.status == UPLOAD_FILE_START) {
        DEBUG_PRINTF("Update: %s\n", upload.filename.c_str());
        if (!Update.begin(UPDATE_SIZE_UNKNOWN)) { //start with max available size
          #if DEBUG_ENABLED
          Update.printError(Serial);
          #endif
        }
      } else if (upload.status == UPLOAD_FILE_WRITE) {
        /* flashing firmware to ESP*/
        #if CONFIG_IDF_TARGET_ESP32S3
        esp_task_wdt_reset(); // Reset watchdogu behem OTA
        #endif
        if (Update.write(upload.buf, upload.currentSize) != upload.currentSize) {
          #if DEBUG_ENABLED
          Update.printError(Serial);
          #endif
        }
      } else if (upload.status == UPLOAD_FILE_END) {
        if (Update.end(true)) { //true to set the size to the current progress
          DEBUG_PRINTF("Update Success: %u\nRebooting...\n", upload.totalSize);
        } else {
          #if DEBUG_ENABLED
          Update.printError(Serial);
          #endif
        }
      }
    });

    // Endpoint pro stazeni logu baterie
    server.on("/log/battery.csv", HTTP_GET, []() {
        if (LittleFS.exists(batteryLogFile)) {
            File file = LittleFS.open(batteryLogFile, "r");
            server.streamFile(file, "text/csv");
            file.close();
        } else {
            server.send(404, "text/plain", "Log nenalezen.");
        }
    });

    // Endpoint pro smazani logu baterie
    server.on("/log/clear", HTTP_GET, []() {
        if (LittleFS.exists(batteryLogFile)) {
            LittleFS.remove(batteryLogFile);
            DEBUG_PRINTLN("Log baterie smazan.");
        }
        server.sendHeader("Location", "/", true);
        server.send(302, "text/plain", "OK");
    });

    server.begin();
    DEBUG_PRINTLN("Webovy server spusten.");
}

void loop() {
    // "Nakrmeni" watchdogu, aby nedoslo k restartu
    #if CONFIG_IDF_TARGET_ESP32S3
    esp_task_wdt_reset();
    #endif

    // Pravidelna kontrola a pripadne znovupripojeni k WiFi
    if (millis() - lastWifiCheckTime > WIFI_CHECK_INTERVAL) {
        lastWifiCheckTime = millis();
        if (WiFi.status() != WL_CONNECTED) {
            DEBUG_PRINTLN("Ztrata WiFi pripojeni. Pokus o znovupripojeni...");
            // Tato funkce je neblokujici a pokusi se pripojit na pozadi
            WiFi.reconnect();
        }
    }

    server.handleClient();
    #if CONFIG_IDF_TARGET_ESP32S3
    if (millis() - lastBatteryReadTime > batteryReadInterval) {
        lastBatteryReadTime = millis();
        readBatteryVoltage();
        // Pokud je displej zapnuty, aktualizujeme ho o novou hodnotu napeti
        if (displayIsOn) {
            updateDisplay();
        }
    }

    // Casovac pro vypnuti displeje
    if (displayIsOn && millis() - displayOnTime > displayTimeout) {
        turnDisplayOff();
    }
    #endif

    // Pravidelne logovani napeti baterie
    #if CONFIG_IDF_TARGET_ESP32S3
    if (millis() - lastLogTime > logInterval) {
        lastLogTime = millis();
        logBatteryVoltage();
    }
    #endif

    for (int i = 0; i < NUM_DEVICES; i++) {
        checkSchedule(devices[i]);
    }

    // Obsluha tlačítka s detekcí dlouhého stisku
    int reading = digitalRead(buttonPin);

    // Reset casovace pro debounce, pokud se stav zmenil (kvuli zakmitum)
    if (reading != lastButtonReading) {
        lastDebounceTime = millis();
    }

    if ((millis() - lastDebounceTime) > debounceDelay) {
        // Stav je stabilni po dobu debounceDelay, muzeme ho povazovat za platny
        if (reading != buttonState) {
            buttonState = reading;
 
            if (buttonState == LOW) {
                // Tlačítko bylo právě stisknuto
                DEBUG_PRINTLN("Tlacitko stisknuto.");
                buttonPressStartTime = millis();
                longPressHandled = false;
            } else { // buttonState == HIGH
                // Tlačítko bylo právě uvolněno
                DEBUG_PRINTLN("Tlacitko uvolneno.");
                // Pokud byl detekován a označen dlouhý stisk, provedeme reset
                if (longPressHandled) {
                    DEBUG_PRINTLN("Dlouhý stisk potvrzen uvolněním. Resetuji WiFi, heslo a restartuji...");
                    #if CONFIG_IDF_TARGET_ESP32S3
                    display.setPowerSave(0);
                    display.clearBuffer();
                    display.setFont(u8g2_font_luRS10_tf);
                    display.drawStr(0, 25, "Resetuji WiFi");
                    display.drawStr(0, 45, "a heslo...");
                    display.sendBuffer();
                    #endif
                    wm.resetSettings();
                    // Smazani ulozeneho hesla, pokud by tam z predchozi verze zustalo
                    preferences.remove("www_pass");
                    delay(1000);
                    ESP.restart();
                } else {
                    // Jinak to byl krátký stisk
                    turnDisplayOn();
                }
            }
        }
    }
 
    // Kontrola dlouhého stisku, pokud je tlačítko stále drženo
    if (buttonState == LOW && !longPressHandled) {
        if (millis() - buttonPressStartTime > longPressDuration) {
            DEBUG_PRINTLN("Dlouhý stisk detekován. Čekám na uvolnění tlačítka...");
            longPressHandled = true; // Označíme, že došlo k dlouhému stisku, ale nic víc neděláme
            
            #if CONFIG_IDF_TARGET_ESP32S3
            display.setPowerSave(0);
            display.clearBuffer();
            display.setFont(u8g2_font_luRS10_tf);
            display.drawStr(0, 25, "Dlouhý stisk.");
            display.drawStr(0, 45, "Uvolněte pro reset.");
            display.sendBuffer();
            #endif
        }
    }

    lastButtonReading = reading; 
}
