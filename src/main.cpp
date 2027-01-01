/**
 * ============================================================================
 * ESP32-C5 Passiivinen Wi-Fi Probe Request -skanneri & MAX7219 LED-näyttö
 * ============================================================================
 * Laitteisto:
 *   - Waveshare / generic ESP32-C5 (16MB Flash, 8MB PSRAM, 2.4 GHz & 5 GHz)
 *   - 4x ketjutettu MAX7219 8x8 LED-matriisi (32x8 px)
 *   - PIR mini SR602 liike-/läsnäolotunnistin (3.3V digitaalinen OUT)
 *
 * Toiminta:
 *   - Kuuntelee 802.11 Management -> Probe Request (subtype 0x04) -paketteja
 *     promiscuous-tilassa 2.4 GHz ja 5 GHz kanavilla.
 *   - Suodattaa pois Beaconit ja tyhjät (wildcard) Probe Requestit.
 *   - Tallentaa LittleFS-muistiin (/ssids.csv) VAIN aikaleiman ja SSID-nimen.
 *   - Pitää nähdyt SSID:t RAM/PSRAM-hajautustaulukossa (O(1) tarkistus).
 *   - Näyttö pysyy pimeänä, kunnes PIR havaitsee liikettä JA jonossa on uusia
 *     alle tunnin sisällä havaittuja näyttämättömiä SSID-nimiä.
 *   - Herätessään laite on live-tilassa: juuri livenä löytyneet uudet SSID:t
 *     näytetään aina ensin. Jos livenä ei juuri löydy uusia, näytetään muistista
 *     alle 1h sisällä havaittuja näyttämättömiä SSID-nimiä uusimmasta vanhimpaan.
 *     Yli tunnin vanhoja ei näytetä näytöllä (ne pysyvät tallessa LittleFS:ssä).
 *   - Serial Monitor (115200 baud) komennot: "dump" ja "clear".
 * ============================================================================
 */

#include <Arduino.h>
#include <LittleFS.h>
#include <MD_Parola.h>
#include <MD_MAX72XX.h>

#include "esp_wifi.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"

#include <unordered_set>
#include <deque>
#include <string>
#include <time.h>

// ============================================================================
// 1. PINNIMÄÄRITYKSET (Muokkaa tarvittaessa oman kytkennän mukaan)
// ============================================================================
// Huom ESP32-C5: Vältä Flash/PSRAM-pinnejä (GPIO 15-22) ja USB-pinnejä (13-14).

// MAX7219 LED-matriisi (SPI)
#define PIN_MAX_DIN         5     // MOSI / Data In
#define PIN_MAX_CLK         6     // SCK  / Clock
#define PIN_MAX_CS          4     // CS   / Load

// PIR mini SR602 liike-/läsnäolotunnistin (digitaalinen OUT, 3.3V)
#define PIN_PIR_OUT         10

// ============================================================================
// 2. LAITTEISTO- JA TOIMINTA-ASETUKSET
// ============================================================================

// MAX7219-moduulien tyyppi ja määrä
// Yleisin 4-in-1 moduuli on FC16_HW. Jos teksti on peilikuvana/käännettynä,
// kokeile GENERIC_HW, PAROLA_HW tai ICSTATION_HW.
#define MAX_HARDWARE_TYPE   MD_MAX72XX::FC16_HW
#define MAX_DEVICES         4     // 4 kpl 8x8 moduuleja = 32x8 pikseliä

// Näytön rullausnopeus (pienempi arvo = nopeampi rullaus, ms per askel)
#define SCROLL_SPEED_MS     35
// Erotin SSID-nimien välissä LED-näytöllä (kaksi välilyöntiä)
#define DISPLAY_SSID_GAP    "  "
// Suurin ikä (ms), jonka sisällä havaittu uusi SSID voidaan näyttää näytöllä (1 tunti)
#define MAX_DISPLAY_AGE_MS  (60ULL * 60ULL * 1000ULL)
// Kiinteä näytön kirkkaus (0 = himmein, 15 = kirkkain)
#define DISPLAY_BRIGHTNESS  4

// Kanavahyppelyn viive per kanava (ms)
#define CHANNEL_HOP_MS      250

// LittleFS-tietokantatiedosto ja minimivapaa tila kirjoitukselle (tavua)
#define DB_FILE_PATH        "/ssids.csv"
#define FS_MIN_FREE_BYTES   512

// FreeRTOS-jonon koko Wi-Fi-callbackin ja loop()-funktion välillä
#define PROBE_QUEUE_LEN     64

// Suurin muistissa pidettävä näyttämättömien SSID:iden määrä (suojaa RAM:ia)
#define MAX_UNREAD_QUEUE    256

// Suurin muistissa pidettävien hashien määrä (suojaa RAM/PSRAM:ia flood-tilanteessa)
#define MAX_SEEN_HASHES     50000

// ============================================================================
// 3. SKANNATTAVAT WI-FI-KANAVAT (2.4 GHz + 5 GHz ESP32-C5:llä)
// ============================================================================
#if defined(CONFIG_SOC_WIFI_SUPPORT_5G) && CONFIG_SOC_WIFI_SUPPORT_5G
// 2.4 GHz (EU 1-13) + yleisimmät 5 GHz kanavat (UNII-1, UNII-2A, UNII-2C, UNII-3)
static const uint8_t SCAN_CHANNELS[] = {
    1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13,
    36, 40, 44, 48,
    52, 56, 60, 64,
    100, 104, 108, 112, 116, 120, 124, 128, 132, 136, 140,
    149, 153, 157, 161, 165
};
#else
// Fallback 2.4 GHz -piireille
static const uint8_t SCAN_CHANNELS[] = {
    1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13
};
#endif

static constexpr size_t NUM_SCAN_CHANNELS = sizeof(SCAN_CHANNELS) / sizeof(SCAN_CHANNELS[0]);

// ============================================================================
// 4. TIETORAKENTEET JA GLOBAALIT OLIOT
// ============================================================================

// Kevyt rakenne Wi-Fi-callbackin ja loop():n väliseen FreeRTOS-jonoon
struct ProbeEvent {
    char ssid[33]; // 802.11 maksimi SSID-pituus on 32 tavua + '\0'
};

// Näyttämätön uusi SSID ja sen havaitsemishetki (monotoninen uptime ms)
struct UnreadSsid {
    std::string ssid;
    uint64_t discoveredAtMs;
};

// MD_Parola (ohjelmallinen SPI määritellyillä pinneillä on varma ESP32-C5:llä)
MD_Parola display = MD_Parola(MAX_HARDWARE_TYPE, PIN_MAX_DIN, PIN_MAX_CLK, PIN_MAX_CS, MAX_DEVICES);

// FreeRTOS-jono pakettien siirtoon callbackista loop():iin
QueueHandle_t probeQueue = nullptr;

// O(1) hajautustaulukko kaikille koskaan nähdyille SSID-nimille (64-bit FNV-1a)
std::unordered_set<uint64_t> seenSsidHashes;

// Live-jono: näytön ollessa hereillä juuri löytyneet uudet SSID:t (aina ykkösprioriteetti)
std::deque<UnreadSsid> liveQueue;

// Muistijono: aiemmin (unen aikana) löytyneet näyttämättömät uudet SSID:t
// Tallennetaan aikajärjestyksessä (uusin lopussa -> puretaan uusimmasta vanhimpaan)
std::deque<UnreadSsid> recentUnreadQueue;

// Näytön tila ja aktiivisen rullaustekstin pysyvä puskuri
// (MD_Parola säilyttää osoittimen tekstiin, joten puskurin on pysyttävä muuttumattomana rullauksen ajan)
bool displayActive = false;
std::string activeScrollText;

// Järjestelmän alustustilat (virheensietoisuus)
bool fsReady   = false;
bool wifiReady = false;

// Ajastimet
uint64_t lastChannelHopMs = 0;
size_t currentChannelIdx  = 0;

// Serial-komentopuskuri
String serialCmdBuffer;

// ============================================================================
// 5. APUFUNKTIOT: HASH, AIKALEIMA JA CSV-KÄSITTELY
// ============================================================================

/**
 * 64-bittinen FNV-1a tiiviste (hash) SSID-merkkijonolle.
 * Erittäin nopea ja käytännössä törmäysvapaa O(1)-hakuihin.
 */
static uint64_t hashSsid64(const char* str, size_t len) {
    uint64_t hash = 14695981039346656037ULL;
    for (size_t i = 0; i < len; ++i) {
        hash ^= static_cast<uint8_t>(str[i]);
        hash *= 1099511628211ULL;
    }
    return hash;
}

static uint64_t hashSsid64(const std::string& s) {
    return hashSsid64(s.c_str(), s.size());
}

/**
 * Muuntaa UTF-8-merkkijonon MAX7219-näytölle sopivaan 7-bit ASCII-muotoon.
 * Esim. Ä/Å -> A, ä/å -> a, Ö -> O, ö -> o, Ü -> U, ’ -> ', – -> -.
 * Tuntemattomat ei-ASCII-merkit (kuten emojit) ohitetaan siististi.
 */
static std::string toDisplayAscii(const std::string& input) {
    std::string out;
    out.reserve(input.size());

    const size_t n = input.size();
    for (size_t i = 0; i < n; ) {
        const uint8_t b0 = static_cast<uint8_t>(input[i]);

        // Normaali tulostettava 7-bit ASCII
        if (b0 >= 0x20 && b0 <= 0x7E) {
            out += static_cast<char>(b0);
            ++i;
            continue;
        }

        // 2-tavuinen UTF-8 (esim. pohjoismaiset ja eurooppalaiset kirjaimet)
        if ((b0 & 0xE0) == 0xC0 && (i + 1) < n) {
            const uint8_t b1 = static_cast<uint8_t>(input[i + 1]);
            if ((b1 & 0xC0) == 0x80) {
                if (b0 == 0xC2) {
                    if (b1 == 0xA0) out += ' '; // Non-breaking space
                } else if (b0 == 0xC3) {
                    switch (b1) {
                        case 0x80: case 0x81: case 0x82: case 0x83: case 0x84: case 0x85: out += 'A'; break; // ÀÁÂÃÄÅ
                        case 0x86: out += "AE"; break; // Æ
                        case 0x87: out += 'C'; break;  // Ç
                        case 0x88: case 0x89: case 0x8A: case 0x8B: out += 'E'; break; // ÈÉÊË
                        case 0x8C: case 0x8D: case 0x8E: case 0x8F: out += 'I'; break; // ÌÍÎÏ
                        case 0x90: out += 'D'; break;  // Ð
                        case 0x91: out += 'N'; break;  // Ñ
                        case 0x92: case 0x93: case 0x94: case 0x95: case 0x96: case 0x98: out += 'O'; break; // ÒÓÔÕÖØ
                        case 0x99: case 0x9A: case 0x9B: case 0x9C: out += 'U'; break; // ÙÚÛÜ
                        case 0x9D: out += 'Y'; break;  // Ý
                        case 0x9F: out += "ss"; break; // ß
                        case 0xA0: case 0xA1: case 0xA2: case 0xA3: case 0xA4: case 0xA5: out += 'a'; break; // àáâãäå
                        case 0xA6: out += "ae"; break; // æ
                        case 0xA7: out += 'c'; break;  // ç
                        case 0xA8: case 0xA9: case 0xAA: case 0xAB: out += 'e'; break; // èéêë
                        case 0xAC: case 0xAD: case 0xAE: case 0xAF: out += 'i'; break; // ìíîï
                        case 0xB0: out += 'd'; break;  // ð
                        case 0xB1: out += 'n'; break;  // ñ
                        case 0xB2: case 0xB3: case 0xB4: case 0xB5: case 0xB6: case 0xB8: out += 'o'; break; // òóôõöø
                        case 0xB9: case 0xBA: case 0xBB: case 0xBC: out += 'u'; break; // ùúûü
                        case 0xBD: case 0xBF: out += 'y'; break; // ýÿ
                        default: break;
                    }
                } else if (b0 == 0xC4) {
                    if (b1 == 0x8C) out += 'C';      // Č
                    else if (b1 == 0x8D) out += 'c'; // č
                } else if (b0 == 0xC5) {
                    if (b1 == 0xA0) out += 'S';      // Š
                    else if (b1 == 0xA1) out += 's'; // š
                    else if (b1 == 0xBD) out += 'Z'; // Ž
                    else if (b1 == 0xBE) out += 'z'; // ž
                }
                i += 2;
                continue;
            }
        }

        // 3-tavuinen UTF-8 (esim. iPhone-hotspotin kaareva heittomerkki ’ tai ajatusviivat –/—)
        if ((b0 & 0xF0) == 0xE0 && (i + 2) < n) {
            const uint8_t b1 = static_cast<uint8_t>(input[i + 1]);
            const uint8_t b2 = static_cast<uint8_t>(input[i + 2]);
            if ((b1 & 0xC0) == 0x80 && (b2 & 0xC0) == 0x80) {
                if (b0 == 0xE2 && b1 == 0x80) {
                    if (b2 == 0x98 || b2 == 0x99) out += '\'';      // ‘ ’
                    else if (b2 == 0x9C || b2 == 0x9D) out += '"';  // “ ”
                    else if (b2 == 0x93 || b2 == 0x94) out += '-';  // – —
                }
                i += 3;
                continue;
            }
        }

        // 4-tavuinen UTF-8 (esim. emojit) -> ohita siististi
        if ((b0 & 0xF8) == 0xF0 && (i + 3) < n) {
            i += 4;
            continue;
        }

        // Yksittäinen tuntematon/virheellinen tavu -> ohita
        ++i;
    }

    // Poista mahdolliset alku- ja loppuvälilyönnit
    size_t start = out.find_first_not_of(' ');
    if (start == std::string::npos) {
        return "";
    }
    size_t end = out.find_last_not_of(' ');
    return out.substr(start, end - start + 1);
}

/**
 * Palauttaa monotonisen käyntiajan millisekunteina (64-bit, ei ylivuoda 49 pv kohdalla).
 */
static uint64_t getUptimeMs() {
    return static_cast<uint64_t>(esp_timer_get_time() / 1000ULL);
}

/**
 * Muodostaa aikaleiman:
 * - Jos NTP/järjestelmäkello on synkronoitu (vuosi >= 2024), palauttaa ISO-ajan (YYYY-MM-DD HH:MM:SS).
 * - Muutoin palauttaa uptime-aikaleiman käynnistyksestä (HH:MM:SS tai Dd HH:MM:SS).
 */
static std::string getTimestampString() {
    time_t now = time(nullptr);
    struct tm timeinfo;
    char buf[32];

    if (now > 1704067200) { // >= 2024-01-01 -> järjestelmäkello synkronoitu
        localtime_r(&now, &timeinfo);
        strftime(buf, sizeof(buf), "%Y-%m-%d %H:%M:%S", &timeinfo);
        return std::string(buf);
    }

    // Käynnistyksestä kulunut aika (uptime)
    uint64_t totalSec = esp_timer_get_time() / 1000000ULL;
    uint32_t days  = totalSec / 86400ULL;
    uint32_t hours = (totalSec % 86400ULL) / 3600ULL;
    uint32_t mins  = (totalSec % 3600ULL) / 60ULL;
    uint32_t secs  = totalSec % 60ULL;

    if (days > 0) {
        snprintf(buf, sizeof(buf), "%lud %02lu:%02lu:%02lu",
                 (unsigned long)days, (unsigned long)hours,
                 (unsigned long)mins, (unsigned long)secs);
    } else {
        snprintf(buf, sizeof(buf), "%02lu:%02lu:%02lu",
                 (unsigned long)hours, (unsigned long)mins, (unsigned long)secs);
    }
    return std::string(buf);
}

/**
 * CSV-suojaus SSID-nimelle (jos SSID sisältää pilkun tai lainausmerkin).
 */
static std::string escapeCsvField(const std::string& field) {
    bool needsQuotes = (field.find(',') != std::string::npos) ||
                       (field.find('"') != std::string::npos);
    if (!needsQuotes) {
        return field;
    }

    std::string escaped = "\"";
    for (char c : field) {
        if (c == '"') {
            escaped += "\"\"";
        } else {
            escaped += c;
        }
    }
    escaped += "\"";
    return escaped;
}

/**
 * Purkaa CSV-suojatun kentän alkuperäiseksi SSID-merkkijonoksi.
 */
static std::string unescapeCsvField(const std::string& field) {
    if (field.size() >= 2 && field.front() == '"' && field.back() == '"') {
        std::string out;
        out.reserve(field.size() - 2);
        for (size_t i = 1; i < field.size() - 1; ++i) {
            if (field[i] == '"' && (i + 1 < field.size() - 1) && field[i + 1] == '"') {
                out += '"';
                ++i;
            } else {
                out += field[i];
            }
        }
        return out;
    }
    return field;
}

// ============================================================================
// 6. LITTLEFS-TIETOKANNAN HALLINTA
// ============================================================================

/**
 * Varmistaa, että tietokantatiedosto on olemassa ja sisältää CSV-otsikkorivin.
 */
static void ensureDatabaseFile() {
    if (!fsReady) {
        return;
    }
    if (!LittleFS.exists(DB_FILE_PATH)) {
        File f = LittleFS.open(DB_FILE_PATH, FILE_WRITE);
        if (f) {
            f.println("timestamp,ssid");
            f.close();
        } else {
            Serial.println("[FS] Virhe: tietokantatiedoston luonti epaonnistui.");
        }
    }
}

/**
 * Lataa käynnistyksessä kaikki aiemmin tallennetut SSID-nimet LittleFS:stä
 * RAM/PSRAM-hajautustaulukkoon (seenSsidHashes) O(1)-tarkistusta varten.
 */
static void loadDatabaseToMemory() {
    seenSsidHashes.clear();
    if (!fsReady) {
        return;
    }
    ensureDatabaseFile();

    File f = LittleFS.open(DB_FILE_PATH, FILE_READ);
    if (!f) {
        Serial.println("[FS] Virhe: tietokantatiedostoa ei voitu avata lukua varten.");
        return;
    }

    bool firstLine = true;
    size_t loadedCount = 0;

    while (f.available()) {
        String line = f.readStringUntil('\n');
        // Poista vain rivinvaihtomerkit (\r), säilytä mahdolliset SSID:n välilyönnit
        while (line.length() > 0 && (line[line.length() - 1] == '\r' || line[line.length() - 1] == '\n')) {
            line.remove(line.length() - 1);
        }
        if (line.length() == 0) {
            continue;
        }
        // Ohita CSV-otsikkorivi
        if (firstLine && line.equalsIgnoreCase("timestamp,ssid")) {
            firstLine = false;
            continue;
        }
        firstLine = false;

        int commaIdx = line.indexOf(',');
        if (commaIdx < 0 || commaIdx + 1 >= (int)line.length()) {
            continue;
        }

        std::string rawSsid(line.c_str() + commaIdx + 1);
        std::string ssid = unescapeCsvField(rawSsid);
        if (!ssid.empty() && seenSsidHashes.size() < MAX_SEEN_HASHES) {
            seenSsidHashes.insert(hashSsid64(ssid));
            ++loadedCount;
        }
    }

    f.close();
    Serial.printf("[FS] Ladattu %u aiempaa SSID-tiivistetta muistiin.\n", (unsigned)loadedCount);
}

/**
 * Tallentaa yhden uuden rivin (VAIN aikaleima ja SSID) LittleFS-tiedoston loppuun.
 */
static bool appendSsidToDatabase(const std::string& timestamp, const std::string& ssid) {
    if (!fsReady) {
        return false;
    }

    // Tarkista, että LittleFS:ssä on riittävästi tilaa uuden rivin kirjoitukseen
    size_t totalBytes = LittleFS.totalBytes();
    size_t usedBytes  = LittleFS.usedBytes();
    if (totalBytes <= usedBytes || (totalBytes - usedBytes) < FS_MIN_FREE_BYTES) {
        Serial.println("[FS] Varoitus: LittleFS-muisti taynna, rivia ei tallennettu.");
        return false;
    }

    File f = LittleFS.open(DB_FILE_PATH, FILE_APPEND);
    if (!f) {
        Serial.println("[FS] Virhe: tiedostoon kirjoitus epaonnistui.");
        return false;
    }

    std::string csvSsid = escapeCsvField(ssid);
    size_t written = f.print(timestamp.c_str());
    written += f.print(',');
    written += f.println(csvSsid.c_str());
    f.close();
    return written > 0;
}

/**
 * Tulostaa koko LittleFS-tietokannan CSV-muodossa Serial Monitoriin.
 */
static void dumpDatabaseToSerial() {
    if (!fsReady) {
        Serial.println("[FS] Virhe: LittleFS ei ole kaytossa.");
        return;
    }
    ensureDatabaseFile();
    File f = LittleFS.open(DB_FILE_PATH, FILE_READ);
    if (!f) {
        Serial.println("[FS] Virhe: tietokantaa ei voitu lukea.");
        return;
    }

    Serial.println("--- BEGIN CSV DUMP ---");
    uint8_t buf[128];
    while (f.available()) {
        size_t n = f.read(buf, sizeof(buf));
        if (n > 0) {
            Serial.write(buf, n);
        }
    }
    Serial.println("--- END CSV DUMP ---");
    f.close();
}

/**
 * Tyhjentää LittleFS-tietokannan, RAM-hajautustaulukon, FreeRTOS-jonon ja näyttöjonon.
 */
static void clearAllData() {
    // Tyhjennä Wi-Fi-jono
    if (probeQueue != nullptr) {
        xQueueReset(probeQueue);
    }

    // Tyhjennä RAM-hajautustaulukko ja näyttöjonot
    seenSsidHashes.clear();
    liveQueue.clear();
    recentUnreadQueue.clear();

    // Sammuta näyttö, jos se oli rullaamassa
    if (displayActive) {
        display.displayClear();
        display.displayShutdown(true);
        displayActive = false;
        activeScrollText.clear();
    }

    // Korvaa LittleFS-tiedosto tyhjällä otsikkorivillä
    if (fsReady) {
        File f = LittleFS.open(DB_FILE_PATH, FILE_WRITE);
        if (f) {
            f.println("timestamp,ssid");
            f.close();
        } else {
            Serial.println("[FS] Virhe: tietokantatiedoston tyhjennys epaonnistui.");
        }
    }

    Serial.println("[SYS] Tietokanta, RAM-hajautustaulukko ja nayttojono tyhjennetty.");
}

// ============================================================================
// 7. WI-FI PROMISCUOUS CALLBACK & KANAVAHYPPELY
// ============================================================================

/**
 * Wi-Fi Promiscuous Callback.
 * Suoritetaan Wi-Fi-ajurin kontekstissa: pidä tämä erittäin kevyenä!
 * EI tiedostokirjoitusta, EI Serial-tulostusta, EI dynaamista muistinvarausta.
 */
static void wifiPromiscuousCallback(void* buf, wifi_promiscuous_pkt_type_t type) {
    // Käsittele vain Management-kehyksiä
    if (type != WIFI_PKT_MGMT || buf == nullptr || probeQueue == nullptr) {
        return;
    }

    const wifi_promiscuous_pkt_t* pkt = static_cast<const wifi_promiscuous_pkt_t*>(buf);

    // Hylkää CRC-/PHY-virheelliset paketit (rx_state != 0), jotta kohinasta ei tule roskanimiä
    if (pkt->rx_ctrl.rx_state != 0) {
        return;
    }

    const uint8_t* payload = pkt->payload;
    const uint16_t sigLen  = pkt->rx_ctrl.sig_len;

    // 802.11 Management-otsikko on 24 tavua + vähintään 2 tavua SSID IE -otsikolle
    // (sig_len sisältää usein 4 tavun FCS-tarkistussumman lopussa)
    if (sigLen < 26) {
        return;
    }

    // Frame Control -kentän ensimmäinen tavu:
    // Bitit 2-3: Type (0x00 = Management)
    // Bitit 4-7: Subtype (0x04 = Probe Request -> 0x40; Beacon olisi 0x08 -> 0x80)
    const uint8_t frameControl0 = payload[0];
    if ((frameControl0 & 0xFC) != 0x40) {
        return; // Ei ole Probe Request -> ohita heti
    }

    // Probe Request -kehyksessä EI ole kiinteitä parametreja:
    // Information Elements (IE) alkavat suoraan tavusta 24.
    const uint16_t maxLen = (sigLen > 4) ? (sigLen - 4) : sigLen;
    uint16_t offset = 24;

    while (offset + 2 <= maxLen) {
        const uint8_t tagNumber = payload[offset];
        const uint8_t tagLength = payload[offset + 1];

        if (offset + 2 + tagLength > maxLen) {
            break; // Virheellinen/katkennut paketti
        }

        // Tag 0 = SSID
        if (tagNumber == 0) {
            // Ohita tyhjä (wildcard) SSID sekä standardin ylittävät (> 32 tavua)
            if (tagLength == 0 || tagLength > 32) {
                return;
            }

            ProbeEvent ev;
            bool hasPrintableChar = false;

            for (uint8_t i = 0; i < tagLength; ++i) {
                uint8_t c = payload[offset + 2 + i];
                // Hylkää kontrollimerkit (< 0x20 tai 0x7F), jotka voivat tulla korruptoituneista paketeista
                if (c < 0x20 || c == 0x7F) {
                    return;
                }
                if (c != ' ') {
                    hasPrintableChar = true;
                }
                ev.ssid[i] = static_cast<char>(c);
            }

            if (!hasPrintableChar) {
                return; // Pelkkiä välilyöntejä -> ohita
            }

            ev.ssid[tagLength] = '\0';

            // Lähetä kevyesti FreeRTOS-jonoon estämättä (timeout = 0)
            xQueueSend(probeQueue, &ev, 0);
            return;
        }

        offset += 2 + tagLength;
    }
}

/**
 * Alustaa ESP32-C5 Wi-Fi-radion passiiviseen promiscuous-tilaan (2.4 GHz + 5 GHz).
 * Virheensietoinen: ei kaada laitetta abort()-kutsulla, jos yksittäinen vaihe palauttaa virheen.
 */
static bool initWifiSniffer() {
    // NVS tarvitaan Wi-Fi-ajurin alustukseen
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        ret = nvs_flash_init();
    }
    if (ret != ESP_OK) {
        Serial.printf("[WIFI] NVS-alustus epaonnistui (0x%x)\n", ret);
        return false;
    }

    ret = esp_netif_init();
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        Serial.printf("[WIFI] esp_netif_init epaonnistui (0x%x)\n", ret);
        return false;
    }

    ret = esp_event_loop_create_default();
    if (ret != ESP_OK && ret != ESP_ERR_INVALID_STATE) {
        Serial.printf("[WIFI] event_loop epaonnistui (0x%x)\n", ret);
        return false;
    }

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ret = esp_wifi_init(&cfg);
    if (ret != ESP_OK) {
        Serial.printf("[WIFI] esp_wifi_init epaonnistui (0x%x)\n", ret);
        return false;
    }

    esp_wifi_set_storage(WIFI_STORAGE_RAM);
    ret = esp_wifi_set_mode(WIFI_MODE_STA);
    if (ret != ESP_OK) {
        Serial.printf("[WIFI] esp_wifi_set_mode epaonnistui (0x%x)\n", ret);
        return false;
    }

#if defined(CONFIG_SOC_WIFI_SUPPORT_5G) && CONFIG_SOC_WIFI_SUPPORT_5G
    // ESP32-C5: salli sekä 2.4 GHz että 5 GHz kanavahyppely
    ret = esp_wifi_set_band_mode(WIFI_BAND_MODE_AUTO);
    if (ret == ESP_OK) {
        Serial.println("[WIFI] Dual-band (2.4 GHz + 5 GHz) tila kaytossa.");
    } else {
        Serial.printf("[WIFI] Varoitus: 5 GHz band_mode epaonnistui (0x%x), jatketaan 2.4 GHz:lla.\n", ret);
    }
#else
    Serial.println("[WIFI] 2.4 GHz tila kaytossa.");
#endif

    ret = esp_wifi_start();
    if (ret != ESP_OK) {
        Serial.printf("[WIFI] esp_wifi_start epaonnistui (0x%x)\n", ret);
        return false;
    }

    esp_wifi_set_ps(WIFI_PS_NONE); // Virransäästö pois parempaa kuuntelua varten

    // Suodata laitteistotasolla vain Management-kehykset
    wifi_promiscuous_filter_t filter = {
        .filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT
    };
    esp_wifi_set_promiscuous_filter(&filter);
    esp_wifi_set_promiscuous_rx_cb(&wifiPromiscuousCallback);
    ret = esp_wifi_set_promiscuous(true);
    if (ret != ESP_OK) {
        Serial.printf("[WIFI] Promiscuous-tilan kaynnistys epaonnistui (0x%x)\n", ret);
        return false;
    }

    // Aseta aloituskanava
    esp_wifi_set_channel(SCAN_CHANNELS[0], WIFI_SECOND_CHAN_NONE);
    return true;
}

/**
 * Vaihtaa seuraavalle skannattavalle kanavalle säännöllisin väliajoin.
 */
static void handleChannelHopping() {
    if (!wifiReady) {
        return;
    }
    uint64_t now = getUptimeMs();
    if (now - lastChannelHopMs >= CHANNEL_HOP_MS) {
        lastChannelHopMs = now;
        currentChannelIdx = (currentChannelIdx + 1) % NUM_SCAN_CHANNELS;
        uint8_t nextCh = SCAN_CHANNELS[currentChannelIdx];
        // Jos jokin 5 GHz -kanava ei ole sallittu aluerajoitusten vuoksi,
        // esp_wifi_set_channel palauttaa virheen, jonka ohitamme hiljaisesti.
        esp_wifi_set_channel(nextCh, WIFI_SECOND_CHAN_NONE);
    }
}

// ============================================================================
// 8. MAX7219-NÄYTÖN & LÄSNÄOLOTUNNISTIMEN OHJAUS
// ============================================================================

/**
 * Poistaa näyttöjonoista kaikki SSID:t, joiden havaitsemisesta on kulunut yli tunti.
 * Itse SSID:t säilyvät edelleen LittleFS-tietokannassa ja seenSsidHashes-taulukossa.
 */
static void pruneExpiredUnread() {
    const uint64_t nowMs = getUptimeMs();

    while (!liveQueue.empty() && (nowMs - liveQueue.front().discoveredAtMs > MAX_DISPLAY_AGE_MS)) {
        liveQueue.pop_front();
    }
    while (!recentUnreadQueue.empty() && (nowMs - recentUnreadQueue.front().discoveredAtMs > MAX_DISPLAY_AGE_MS)) {
        recentUnreadQueue.pop_front();
    }
}

/**
 * Hakee seuraavan näytettävän uuden SSID:n ASCII-muodossa prioriteettijärjestyksessä:
 * 1. Livenä juuri löytyneet (liveQueue) -> aina ensin.
 * 2. Muistissa olevat alle 1h vanhat näyttämättömät (recentUnreadQueue) -> uusimmasta vanhimpaan.
 * Ohittaa automaattisesti SSID:t, joista ei jää tulostettavia ASCII-merkkejä (esim. pelkät emojit).
 * Palauttaa true, jos näytettävä SSID löytyi.
 */
static bool popNextDisplaySsid(std::string& outAsciiSsid) {
    pruneExpiredUnread();

    while (!liveQueue.empty() || !recentUnreadQueue.empty()) {
        std::string raw;
        if (!liveQueue.empty()) {
            raw = liveQueue.front().ssid;
            liveQueue.pop_front();
        } else {
            raw = recentUnreadQueue.back().ssid;
            recentUnreadQueue.pop_back(); // Uusimmasta vanhimpaan
        }

        std::string ascii = toDisplayAscii(raw);
        if (!ascii.empty()) {
            outAsciiSsid = ascii;
            return true;
        }
    }

    return false;
}

/**
 * Käynnistää seuraavan uuden SSID-nimen rullauksen näytöllä.
 * Lisää jokaisen SSID:n perään kaksi välilyöntiä (DISPLAY_SSID_GAP), jotta
 * peräkkäiset nimet erottuvat selkeästi toisistaan.
 * Palauttaa true, jos näytettävää oli ja rullaus käynnistyi.
 */
static bool startNextDisplayScroll() {
    std::string nextSsid;
    if (!popNextDisplaySsid(nextSsid)) {
        return false;
    }

    // Lisää kaksi välilyöntiä perään selkeäksi erottimeksi seuraavaan SSID:hen
    activeScrollText = nextSsid + DISPLAY_SSID_GAP;

    if (!displayActive) {
        // Herätä näyttö virransäästöstä ja aseta määritelty kirkkaus (0-15)
        const uint8_t clampedBrightness = (DISPLAY_BRIGHTNESS > 15) ? 15 : DISPLAY_BRIGHTNESS;
        display.displayShutdown(false);
        display.setIntensity(clampedBrightness);
        displayActive = true;
    }

    // Rullaa pelkkä ASCII-muunnettu SSID-nimi + 2 välilyöntiä oikealta vasemmalle
    display.displayScroll(activeScrollText.c_str(), PA_LEFT, PA_SCROLL_LEFT, SCROLL_SPEED_MS);
    return true;
}

/**
 * Huolehtii PIR-läsnäolotunnistimen lukemisesta, live-tilasta ja näytön animoinnista.
 */
static void handleDisplayAndPir() {
    if (displayActive) {
        // displayAnimate() palauttaa true, kun nykyinen SSID on rullattu loppuun
        if (display.displayAnimate()) {
            // Tarkista heti seuraava näytettävä (liveQueue ensin, sitten recentUnreadQueue uusimmasta vanhimpaan).
            // Jos mitään alle 1h vanhaa uutta SSID:tä ei ole jonossa, sammuta näyttö.
            if (!startNextDisplayScroll()) {
                display.displayClear();
                display.displayShutdown(true); // Takaisin täysin pimeäksi / virransäästöön
                displayActive = false;
                activeScrollText.clear();
            }
        }
    } else {
        // Näyttö on pimeänä: tarkista PIR. Jos liikettä havaitaan, näytetään vain
        // alle tunnin sisällä havaitut uudet SSID:t (live ensin, sitten uusimmasta vanhimpaan).
        // Jos näytettäviä ei ole, näyttö pysyy täysin pimeänä.
        if (digitalRead(PIN_PIR_OUT) == HIGH) {
            startNextDisplayScroll();
        }
    }
}

// ============================================================================
// 9. SAAPUNEIDEN PAKETTIEN KÄSITTELY & SERIAL-KOMENNOT
// ============================================================================

/**
 * Purkaa FreeRTOS-jonosta saapuneet Probe Request -tapahtumat.
 * Tarkistaa O(1)-ajassa RAM-hajautustaulukosta, onko SSID uusi.
 */
static void processProbeQueue() {
    if (probeQueue == nullptr) {
        return;
    }

    ProbeEvent ev;
    // Käsittele korkeintaan muutama paketti per loop-kierros, jotta näyttöanimaatio pysyy sulavana
    int processed = 0;
    while (processed < 10 && xQueueReceive(probeQueue, &ev, 0) == pdTRUE) {
        ++processed;

        ev.ssid[sizeof(ev.ssid) - 1] = '\0'; // Varmista null-terminointi
        std::string ssid(ev.ssid);
        if (ssid.empty()) {
            continue;
        }

        uint64_t h = hashSsid64(ssid);

        // O(1) tarkistus RAM/PSRAM-muistista ilman levylukua
        if (seenSsidHashes.find(h) != seenSsidHashes.end()) {
            continue; // Jo aiemmin nähty SSID
        }

        // Uusi SSID löytyi! (Rajoita hash-taulukon maksimikokoa OOM-suojaksi)
        if (seenSsidHashes.size() < MAX_SEEN_HASHES) {
            seenSsidHashes.insert(h);
        }
        std::string ts = getTimestampString();

        // 1. Tallenna LittleFS-muistiin (VAIN aikaleima ja SSID)
        appendSsidToDatabase(ts, ssid);

        // 2. Lisää oikeaan näyttöjonoon havaitsemishetken kanssa
        UnreadSsid item{ssid, getUptimeMs()};
        if (displayActive) {
            // Näyttö on live-tilassa -> priorisoi juuri löytyneet uudet SSID:t aina ensin
            if (liveQueue.size() >= MAX_UNREAD_QUEUE) {
                liveQueue.pop_front();
            }
            liveQueue.push_back(item);
        } else {
            // Näyttö on unessa -> tallenna aikajärjestyksessä muistijonoon (puretaan uusimmasta vanhimpaan)
            if (recentUnreadQueue.size() >= MAX_UNREAD_QUEUE) {
                recentUnreadQueue.pop_front();
            }
            recentUnreadQueue.push_back(item);
        }

        // 3. Tulosta selkeä loki Serial Monitoriin (vain aikaleima ja SSID)
        Serial.printf("[%s] %s\n", ts.c_str(), ssid.c_str());
    }
}

/**
 * Käsittelee Serial Monitorin komennot: "dump" ja "clear".
 */
static void handleSerialCommands() {
    while (Serial.available()) {
        char c = static_cast<char>(Serial.read());
        if (c == '\r') {
            continue;
        }
        if (c == '\n') {
            serialCmdBuffer.trim();
            serialCmdBuffer.toLowerCase();

            if (serialCmdBuffer == "dump") {
                dumpDatabaseToSerial();
            } else if (serialCmdBuffer == "clear") {
                clearAllData();
            } else if (serialCmdBuffer.length() > 0) {
                Serial.println("[CMD] Tuntematon komento. Kaytettavissa: dump, clear");
            }
            serialCmdBuffer = "";
        } else {
            if (serialCmdBuffer.length() < 64) {
                serialCmdBuffer += c;
            }
        }
    }
}

// ============================================================================
// 10. SETUP JA LOOP
// ============================================================================

void setup() {
    Serial.begin(115200);
    delay(500);
    Serial.println("\n=== ESP32-C5 Wi-Fi Probe Request Scanner ===");

    // 1. PIR-liiketunnistimen pinni (SR602 antaa aktiivisen HIGH/LOW-signaalin)
    pinMode(PIN_PIR_OUT, INPUT);

    // 2. Alusta MAX7219-näyttö ja sammuta se heti virransäästötilaan
    const uint8_t clampedBrightness = (DISPLAY_BRIGHTNESS > 15) ? 15 : DISPLAY_BRIGHTNESS;
    display.begin();
    display.setIntensity(clampedBrightness);
    display.setPause(0); // Jatkuva rullaus ilman pysähdystä SSID-nimien välissä
    display.displayClear();
    display.displayShutdown(true);
    displayActive = false;

    // 3. Alusta LittleFS ja lataa aiemmat SSID-tiivisteet muistiin
    fsReady = LittleFS.begin(true);
    if (!fsReady) {
        Serial.println("[FS] LittleFS-alustus epaonnistui! Jatketaan vain RAM-muistilla.");
    } else {
        loadDatabaseToMemory();
    }

    // 4. Luo FreeRTOS-jono Wi-Fi-callbackille
    probeQueue = xQueueCreate(PROBE_QUEUE_LEN, sizeof(ProbeEvent));
    if (probeQueue == nullptr) {
        Serial.println("[SYS] Virhe: FreeRTOS-jonon luonti epaonnistui!");
    }

    // 5. Käynnistä passiivinen Wi-Fi-kuuntelu (2.4 GHz + 5 GHz)
    wifiReady = initWifiSniffer();
    if (!wifiReady) {
        Serial.println("[WIFI] Wi-Fi-skannerin kaynnistys epaonnistui!");
    }

    Serial.println("[SYS] Valmis! Komennot Serial Monitorissa: dump | clear");
}

void loop() {
    // 1. Vaihda Wi-Fi-kanavaa säännöllisesti
    handleChannelHopping();

    // 2. Käsittele uudet Probe Request -paketit jonosta (O(1) tarkistus + LittleFS)
    processProbeQueue();

    // 3. Ohjaa näyttöä PIR-läsnäolotunnistimen perusteella
    handleDisplayAndPir();

    // 4. Kuuntele Serial-komentoja (dump / clear)
    handleSerialCommands();
}
