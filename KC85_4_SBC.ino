/////////////////////////////////////////////////////////////////////////////////////
//                                                                                 //
//              Emulator des DDR-Kleincomputers KC85/4  V2.0                       //
//              Video 400x300 über FabGl mit 16 Vorder-und 8 Hintergrundfarben     //
//              aktiver Bereich: 320x256Pixel                                      //
//              100% - Originalgeschwindigkeit, Soundausgabe GPIO25                //
//              für TTGO VGA32, Olimex-SBC                                         //
//              48kB Ram (Vollausbau mit 2 Ram-Moduen + ROM-Basic)                 //
//              Modulemulation (10, 14, 18, 1C) mit F4                             //
//              Turbomodus An/Aus - F5 (Normal/2fach)                              //
//              Speichermonitor - F9                                               //
//              Systemmenu mit allen Einstellungen (Slots,Sound,Floppy,GIDE usw.)  //
//              F11-Warmstart Shift+F10-KC85-Hardwarereset                         //
//              SD-Kartenanbindung (F12-load und  F11-save - nur SSS)              //
//              Laden von KCC, SSS, ROM - Dateien                                  //
//              D004-Floppy-Emulation mit Microdos-Diskette (J FC)                 //
//              ROM-Module über SD-Karte, RAM-Module Auswahl 16KB, 64KB 256KB      //
//              GIDE-Modul mit SD-Karten-Unterstützung - noch nicht perfekt!       //
//              M052-Modul zur direkten Unterstützung von (C)load (C)Save          //
//              statt USB-Stick wird die SD-Karte (Verz. USB) genutzt              //
//              programmiert von @Zille9 11/2026                                   //
//                        14.12.2026                                               //
//                                                                                 //
/////////////////////////////////////////////////////////////////////////////////////

#include "fabgl.h"
#include "emudevs/Z80.h"
#include "chips_common.h"
#include "z80pio.h"
#include "z80ctc.h"
#include "devdrivers/soundgen.h"
#include "D004.h"
#include "kc85_roms.h"
KC85D004 d004;  //Floppy-Emulation
#include "GIDE.h"
KC85GIDE gide;
#include "M003.h"  //V24-Treiber
#include "M052.h"
KC85M052 m052;
#include "esp_ota_ops.h"
#include "esp_partition.h"

// Peripherie-Instanzen 1x PIO & 1x CTC
z80pio_t pio;
z80ctc_t ctc;
// Oben bei deinen globalen Sound-Variablen definieren:
static bool     ctc2_irq_enabled = true;
static uint32_t ctc2_period_us   = 20000; // Standard: 50 Hz = 20.000 µs (CAOS)

#include <SPI.h>
#include <SD.h>
#include <vector>
#include <algorithm>

#define SD_CS_PIN   13
#define SD_MOSI_PIN 12
#define SD_MISO_PIN 35  //2 bei TTGO-VGA
#define SD_SCK_PIN  14

static SPIClass sdSPI(HSPI);
static bool sd_ready = false;
static bool system_ready = false;
// Virtuelles Kassettenlaufwerk im PSRAM (für mehrteilige .SSS/.KCC-Container wie Boulder Dash)
uint8_t* tape_buf  = nullptr;
size_t   tape_size = 0;
size_t   tape_pos  = 0;

//Druckerausgabe
bool printer_enabled = false;
uint8_t v24_ctrl_a   = 0x00;
uint8_t dart_reg_ptr[2] = { 0, 0 }; // Registerzeiger für Kanal A (0) und Kanal B (1)

// Empfangs-Ringpuffer für M003 / M053 V.24 (PC -> KC85)
uint8_t  v24_rx_buf[256];
uint8_t  v24_rx_head = 0;
uint8_t  v24_rx_tail = 0;

fabgl::VGA16Controller DisplayController;
fabgl::PS2Controller   PS2Controller;
fabgl::Keyboard        Keyboard;
fabgl::Z80             cpu;
// FabGL 2-Kanal-Soundgenerator (GPIO 25 = DAC1 auf Olimex ESP32-SBC-FabGL)
fabgl::SoundGenerator          SoundGenerator(16384, GPIO_NUM_25, fabgl::SoundGenMethod::DAC);
fabgl::TriangleWaveformGenerator kc_tone0;  //Versuch mit Dreieck
fabgl::SquareWaveformGenerator kc_tone1;
static bool sound_enabled = true;
static int  sound_ticks_left = 0;
static bool sound_infinite   = false;
static uint32_t tone0_min_until = 0;
static uint32_t tone1_min_until = 0;
static uint32_t last_freq0     = 0;
static uint32_t last_freq1     = 0;

// KC85/4 Speicher im PSRAM
uint8_t* kc_ram     = nullptr; // 64 KB Arbeitsspeicher
uint8_t* kc_irm     = nullptr; // 64 KB Videospeicher (4 Bänke à 16 KB)
const uint8_t* rom_caos_e = caos42e_rom;
const uint8_t* rom_caos_c = caos42c_rom;
const uint8_t* rom_basic  = basic_rom;

// KC85/4 Schalt-Register
uint8_t pio_a = 0x05; // Reset-Default: CAOS E000 + IRM aktiv
uint8_t pio_b = 0x00;
uint8_t io84  = 0x00; // Bildspeicher-Steuerung (Pixel/Farbe, Bild 0/1)
uint8_t io86 = 0x00; // RAM8 & CAOS C000-ROM Steuerung
bool     c000_ram_mode  = false;
bool     c000_in_caos   = false;
uint16_t c000_return_pc = 0;
static int irm_wait_cycles = 0;
uint8_t  ctc_vec_base       = 0xE8;
bool     ctc0_irq_enabled   = false;
bool     ctc1_irq_enabled   = false;
bool     ctc3_irq_enabled   = false;
bool     ctc3_is_counter    = false;
uint32_t ctc0_period_cycles = 0;
uint32_t ctc1_period_cycles = 0;
uint32_t ctc3_period_cycles = 0;
uint32_t ctc3_tc            = 256;
uint32_t ctc3_counter       = 0;

uint8_t* kc_ram8 = nullptr; // 4 x 16 KB Segmente für 0x8000..0xBFFF (io84 Bits 5..4)
uint8_t ram8_ctrl = 0x00;
static bool turbo_mode = false;

struct KC85UserSlot {
  uint8_t  slot_addr;
  uint8_t* data;
  uint32_t size;
  uint8_t  id_byte;
  uint8_t  ctrl;
  bool     is_ram;
};

KC85UserSlot user_slots[6] = {
  { 0x08, nullptr, 0, 0xFF, 0x00, false }, // Basisgerät D001 rechter Schacht
  { 0x0C, nullptr, 0, 0xFF, 0x00, false }, // Basisgerät D001 linker Schacht
  { 0x10, nullptr, 0, 0xFF, 0x00, false }, // Aufsatz D002 Schacht 1
  { 0x14, nullptr, 0, 0xFF, 0x00, false }, // Aufsatz D002 Schacht 2
  { 0x18, nullptr, 0, 0xFF, 0x00, false }, // Aufsatz D002 Schacht 3
  { 0x1C, nullptr, 0, 0xFF, 0x00, false }  // Aufsatz D002 Schacht 4
};

String user_slot_paths[6]; // Dateipfade für ROM-Module (für CONFIG.INI)

// CHIPS Bus-Pin-Definitionen für z80pio.h und z80ctc.h
#ifndef Z80_IORQ
#define Z80_IORQ (1ULL << 26)
#define Z80_RD   (1ULL << 27)
#define Z80_WR   (1ULL << 28)
#define Z80_SET_DATA(p, d) { p = ((p & ~0xFF0000ULL) | (((uint64_t)(d) & 0xFF) << 16)); }
#define Z80_GET_DATA(p)    ((uint8_t)((p >> 16) & 0xFF))
#endif

// Universelle OSD-Einblendung (z. B. für Turbo, Reset, Sound, Joystick)
char osd_text[40];
int  osd_frames = 0;
static uint16_t last_screen_hash[256];
static int last_rendered_y = 0;
static int cur_beam_y      = 0;

// Die 16 Vordergrundfarben des KC85/4 (RGB222 für VGA16Controller)
const fabgl::RGB888 kc_fg_palette[16] = {
  {0,   0,   0},   // 0: Schwarz
  {0,   0,   150}, // 1: Vordergrund Blau (hell)
  {150, 0,   0},   // 2: Vordergrund Rot (hell)
  {150, 0,   150}, // 3: Vordergrund Purpur (hell)
  {0,   100, 0},   // 4: Vordergrund Grün (hell)
  {0,   127, 127}, // 5: Vordergrund Türkis (dunkel)
  {180, 180, 0},   // 6: Vordergrund Gelb (hell)
  {255, 255, 255}, // 7: Vordergrund Weiß (15)
  {127, 127, 127}, // 8: Vordergrund Weiß (7) / Hintergrund Grau (7)
  {127,  0,   255}, // 9: Violett (Rot 85 + Blau 255)
  {255, 150,  0},   // 10: Orange (Rot 255 + Grün 85)
  {255, 0,   150},  // 11: Purpurrot (Rot 255 + Blau 85)
  {0,   150,  127}, // 12: Grünblau (Grün 85 + Blau 255)
  {0,   127, 255},  // 13: Blaugrün (Grün 255 + Blau 85)
  {127,  150, 0},   // 14: Gelbgrün (Rot 85 + Grün 255)
  {0,   0,   140}  // 15: Hintergrund Blau (gedämpft, satter CAOS-Hintergrund!)
};


const uint8_t kc_fg_to_vga16[16] = {
  0,  // 0: schwarz
  1,  // 1: blau
  2,  // 2: rot
  3,  // 3: purpur
  4,  // 4: grün
  5,  // 5: türkis
  6,  // 6: gelb
  7,  // 7: weiß (normal)
  0,  // 8: schwarz
  9,  // 9: violett
  10, // 10: orange
  11, // 11: purpurrot
  12, // 12: grünblau
  13, // 13: blaugrün
  14, // 14: gelbgrün
  8   // 15: weiß (hell)
};


// Mapping für die 8 Hintergrundfarben (0..7 -> gedämpfte Plätze 9..15)
// Hintergrundfarben 0..7 exakt nach Tabelle 6 (mit gedämpftem KC-Blau & Grau)

const uint8_t kc_bg_to_vga16[8] = {
  0,  // 0: schwarz
  15, // 1: blau (gedämpft -> Platz 15)
  2,  // 2: rot
  3,  // 3: purpur
  4,  // 4: grün
  5,  // 5: türkis
  6,  // 6: gelb
  8   // 7: grau (Platz 8)
};

// Kleiner Ringpuffer für verlustfreies Tippen
uint8_t kc_key_buf[16];
uint8_t kc_key_head = 0;
uint8_t kc_key_tail = 0;
static bool kc_shift_lock = true; // true = Großbuchstaben (ideal für CAOS/BASIC), false = Kleinbuchstaben


uint32_t px8_mask[256];


String saveKC85Screenshot() {
  if (!sd_ready) return "KEINE SD-KARTE!";

  // Freien Dateinamen /KC85/SNAP000.BMP .. SNAP999.BMP suchen
  char path[32];
  bool found = false;
  for (int n = 0; n < 1000; n++) {
    snprintf(path, sizeof(path), "/KC85/SNAP%03d.BMP", n);
    if (!SD.exists(path)) {
      found = true;
      break;
    }
  }
  if (!found) return "SNAP-LIMIT (999)!";

  File f = SD.open(path, FILE_WRITE);
  if (!f) return "BMP SCHREIBFEHLER!";

  // 4-Bit BMP Header (320 x 256, 16 Farben = 54 + 64 + 40960 = 41.078 Bytes)
  const uint32_t hdr_size  = 14 + 40 + 64;
  const uint32_t img_size  = 160UL * 256UL; // 320 Pixel / 2 = 160 Bytes pro Zeile
  const uint32_t file_size = hdr_size + img_size;

  uint8_t bmp_hdr[54] = { 0 };
  bmp_hdr[0] = 'B';
  bmp_hdr[1] = 'M';
  bmp_hdr[2] = file_size & 0xFF;
  bmp_hdr[3] = (file_size >> 8) & 0xFF;
  bmp_hdr[4] = (file_size >> 16) & 0xFF;
  bmp_hdr[5] = (file_size >> 24) & 0xFF;
  bmp_hdr[10] = hdr_size & 0xFF;
  bmp_hdr[14] = 40;               // BITMAPINFOHEADER Größe
  bmp_hdr[18] = 320 & 0xFF;       // Breite = 320
  bmp_hdr[19] = (320 >> 8) & 0xFF;
  bmp_hdr[22] = 256 & 0xFF;       // Höhe = 256 (positiv = Bottom-Up BMP)
  bmp_hdr[23] = (256 >> 8) & 0xFF;
  bmp_hdr[26] = 1;                // Planes = 1
  bmp_hdr[28] = 4;                // 4 Bit pro Pixel (16 Farben)
  bmp_hdr[34] = img_size & 0xFF;
  bmp_hdr[35] = (img_size >> 8) & 0xFF;
  f.write(bmp_hdr, 54);

  // 16-Farben-Palette (BGR0) direkt aus kc_fg_palette übernehmen
  for (int i = 0; i < 16; i++) {
    uint8_t pal[4] = {
      kc_fg_palette[i].B,
      kc_fg_palette[i].G,
      kc_fg_palette[i].R,
      0x00
    };
    f.write(pal, 4);
  }

  // Aktuellen Bildspeicher (kc_irm) auslesen (BMP speichert von unten y=255 nach oben y=0)
  uint32_t frame_base = (io84 & 0x01) ? 0x8000 : 0x0000;
  uint8_t* pixel_ram  = kc_irm + frame_base;
  uint8_t* color_ram  = kc_irm + frame_base + 0x4000;
  bool     hires_mode = ((io84 & 0x08) == 0);
  const uint8_t hires_vga[4] = { 0, 2, 5, 7 };

  uint8_t row_buf[160];
  for (int y = 255; y >= 0; y--) {
    for (int col = 0; col < 40; col++) {
      uint16_t addr   = (col << 8) | y;
      uint8_t  pixels = pixel_ram[addr];
      uint8_t  color  = color_ram[addr];
      int dst = col * 4;

      if (hires_mode) {
        row_buf[dst + 0] = (hires_vga[((pixels >> 7) & 1) | ((color >> 6) & 2)] << 4)

                           |  hires_vga[((pixels >> 6) & 1) | ((color >> 5) & 2)];
        row_buf[dst + 1] = (hires_vga[((pixels >> 5) & 1) | ((color >> 4) & 2)] << 4)

                           |  hires_vga[((pixels >> 4) & 1) | ((color >> 3) & 2)];
        row_buf[dst + 2] = (hires_vga[((pixels >> 3) & 1) | ((color >> 2) & 2)] << 4)

                           |  hires_vga[((pixels >> 2) & 1) | ((color >> 1) & 2)];
        row_buf[dst + 3] = (hires_vga[((pixels >> 1) & 1) | ((color >> 0) & 2)] << 4)

                           |  hires_vga[((pixels >> 0) & 1) | ((color << 1) & 2)];
      } else {
        uint8_t fg = kc_fg_to_vga16[(color >> 3) & 0x0F];
        uint8_t bg = kc_bg_to_vga16[color & 0x07];
        for (int p = 0; p < 4; p++) {
          uint8_t c_left  = (pixels & (0x80 >> (p * 2)))     ? fg : bg;
          uint8_t c_right = (pixels & (0x80 >> (p * 2 + 1))) ? fg : bg;
          row_buf[dst + p] = (c_left << 4) | c_right;
        }
      }
    }
    f.write(row_buf, 160);
  }

  f.close();
  return String(path + 6); // z. B. "SNAP000.BMP"
}


void v24PollSerial() {
  if (!printer_enabled) return;
  while (Serial.available() > 0) {
    uint8_t next = (v24_rx_head + 1) & 0xFF;
    if (next == v24_rx_tail) break; // Puffer voll
    v24_rx_buf[v24_rx_head] = (uint8_t)Serial.read();
    v24_rx_head = next;
  }
}

inline bool v24RxAvailable() {
  v24PollSerial();
  return (v24_rx_head != v24_rx_tail);
}

inline uint8_t v24RxRead() {
  v24PollSerial();
  if (v24_rx_head == v24_rx_tail) return 0x00;
  uint8_t b = v24_rx_buf[v24_rx_tail];
  v24_rx_tail = (v24_rx_tail + 1) & 0xFF;
  return b;
}



void showKC85OSD(const char* msg, int duration_ms = 1500) {
  snprintf(osd_text, sizeof(osd_text), " %-39s ", msg);
  osd_frames = duration_ms / 20; //Anzeigedauer / 20ms
}


bool isTexorActive() {
  // 1. Typisches Texor-Speicherbild: 0x0200 == 0x00 und 0x0201 enthält Text oder ebenfalls 0x00 (leerer Puffer)
  for (int i = 0; i < 4; i++) {
    if (user_slots[i].id_byte == 0xFB && (user_slots[i].ctrl & 0x01)) {
      return true; // 8K ROM-Modul aktiv (TEXOR M012)
    }
  }
  return (kc_ram[0x0200] == 0x00 &&
          ((kc_ram[0x0201] >= 0x20 && kc_ram[0x0201] <= 0x7E) || kc_ram[0x0201] == 0x0D));
}

String exportKC85Text(const String& customName) {
  if (!sd_ready) return "KEINE SD-KARTE!";

  String clean = customName;
  clean.trim();
  clean.toUpperCase();
  if (clean.length() == 0) return "ABGEBROCHEN!";

  bool is_texor       = isTexorActive();
  uint16_t start_addr = is_texor ? 0x0201 : 0x0300;
  uint16_t end_addr   = start_addr;

  while (end_addr < 0x7FFF) {
    uint8_t b = kc_ram[end_addr];
    if (b == 0x00 || b == 0x03 || b == 0x1A || b == 0xFF) break;
    end_addr++;
  }

  if (end_addr <= start_addr) {
    return "KEIN TEXT IM SPEICHER!";
  }

  String fullPath = "/KC85/" + clean + ".TXT";
  if (SD.exists(fullPath.c_str())) SD.remove(fullPath.c_str());

  File f = SD.open(fullPath.c_str(), FILE_WRITE);
  if (!f) return "SCHREIBFEHLER!";

  Serial.println("\r\n--- KC85 TEXT-EXPORT START ---");
  for (uint16_t a = start_addr; a < end_addr; a++) {
    uint8_t ch = kc_ram[a];
    if (ch < 0x20 && ch != 0x0D && ch != 0x0A && ch != 0x09) continue;

    char utf8[4] = { 0 };
    switch (ch) {
      case 0x0D: strcpy(utf8, "\r\n"); break;
      case 0x5B: strcpy(utf8, "Ä");    break;
      case 0x5C: strcpy(utf8, "Ö");    break;
      case 0x5D: strcpy(utf8, "Ü");    break;
      case 0x7B: strcpy(utf8, "ä");    break;
      case 0x7C: strcpy(utf8, "ö");    break;
      case 0x7D: strcpy(utf8, "ü");    break;
      case 0x7E: strcpy(utf8, "ß");    break;
      default:
        utf8[0] = (char)ch;
        utf8[1] = '\0';
        break;
    }
    f.print(utf8);
    Serial.print(utf8);
  }
  Serial.println("\r\n--- KC85 TEXT-EXPORT ENDE ---");
  f.close();

  return "EXPORT: " + clean + ".TXT";
}

bool importKC85Text(const char* path) {
  File f = SD.open(path, FILE_READ);
  if (!f) return false;

  bool is_texor = isTexorActive();
  if (is_texor) {
    kc_ram[0x0200] = 0x00;
  }

  uint16_t start_addr    = is_texor ? 0x0201 : 0x0300;
  uint16_t write_ptr     = start_addr;
  const uint16_t max_ptr = 0x7FFE;

  while (f.available() && write_ptr < max_ptr) {
    uint8_t c = f.read();

    if (c == 0xC3 && f.available()) {
      uint8_t c2 = f.read();
      switch (c2) {
        case 0x84: c = 0x5B; break; // Ä
        case 0x96: c = 0x5C; break; // Ö
        case 0x9C: c = 0x5D; break; // Ü
        case 0xA4: c = 0x7B; break; // ä
        case 0xB6: c = 0x7C; break; // ö
        case 0xBC: c = 0x7D; break; // ü
        case 0x9F: c = 0x7E; break; // ß
        default:   c = '?';  break;
      }
    } else if (c == 0x0D) {
      if (f.available() && f.peek() == 0x0A) f.read();
      c = 0x0D;
    } else if (c == 0x0A) {
      c = 0x0D;
    }

    kc_ram[write_ptr++] = c;
  }
  f.close();

  if (is_texor) {
    kc_ram[write_ptr]     = 0x00;
    kc_ram[write_ptr + 1] = 0x00;
    // Auch 0x0132/0x0133 aktualisieren, falls Texor den Endzeiger dort hält
    uint16_t texor_end    = write_ptr + 2;
    kc_ram[0x0132]        = texor_end & 0xFF;
    kc_ram[0x0133]        = (texor_end >> 8) & 0xFF;
  } else {
    kc_ram[write_ptr]     = 0x03;
    kc_ram[write_ptr + 1] = 0x00;
  }

  char msg[40];
  snprintf(msg, sizeof(msg), "TEXT GELADEN (%u BYTES)", (unsigned)(write_ptr - start_addr));
  showKC85OSD(msg);
  return true;
}

// Wandelt KC85-Zeichen (inkl. DDR-Umlauten 0x5B..0x5D, 0x7B..0x7E) in UTF-8 um und schreibt auf SD + USB
void printKC85Char(uint8_t ch) {
  if (!printer_enabled) return;
  // Steuerzeichen außer CR (0x0D), LF (0x0A), TAB (0x09) und FF (0x0C) ignorieren
  if (ch < 0x20 && ch != 0x0D && ch != 0x0A && ch != 0x09 && ch != 0x0C) return;

  char utf8[4] = { 0 };
  switch (ch) {
    case 0x5B: strcpy(utf8, "Ä"); break;
    case 0x5C: strcpy(utf8, "Ö"); break;
    case 0x5D: strcpy(utf8, "Ü"); break;
    case 0x7B: strcpy(utf8, "ä"); break;
    case 0x7C: strcpy(utf8, "ö"); break;
    case 0x7D: strcpy(utf8, "ü"); break;
    case 0x7E: strcpy(utf8, "ß"); break;
    case 0x0C: strcpy(utf8, "\r\n--- SEITENENDE ---\r\n"); break;
    default:
      utf8[0] = (char)ch;
      utf8[1] = '\0';
      break;
  }

  // 1. Live über USB (Serial) an den PC senden
  Serial.print(utf8);

  // 2. Gleichzeitig in /KC85/DRUCKER.TXT auf der SD-Karte anhängen
  if (sd_ready) {
    File pf = SD.open("/KC85/DRUCKER.TXT", FILE_APPEND);
    if (!pf) pf = SD.open("/KC85/DRUCKER.TXT", FILE_WRITE);
    if (pf) {
      pf.print(utf8);
      pf.close();
    }
  }
}


void clearAllUserSlots() {
  for (int i = 0; i < 6; i++) {
    user_slots[i].size    = 0;
    user_slots[i].id_byte = 0xFF;
    user_slots[i].ctrl    = 0x00;
    user_slots[i].is_ram  = false;
    if (user_slots[i].data) {
      memset(user_slots[i].data, 0xFF, 0x40000);
    }
  }
}


void initKC85RenderLUT() {
  for (int b = 0; b < 256; b++) {
    uint32_t m = 0;
    for (int p = 0; p < 4; p++) {
      uint8_t byte_mask = 0;
      if (b & (0x80 >> (p * 2)))     byte_mask |= 0xF0; // linkes Pixel (High-Nibble)
      if (b & (0x80 >> (p * 2 + 1))) byte_mask |= 0x0F; // rechtes Pixel (Low-Nibble)
      m |= ((uint32_t)byte_mask << (p * 8));            // Little-Endian: p=0 -> Byte 0
    }
    px8_mask[b] = m;
  }
}

void pushKC85Key(uint8_t k) {
  uint8_t next = (kc_key_head + 1) & 0x0F;
  if (next != kc_key_tail) {
    kc_key_buf[kc_key_head] = k;
    kc_key_head = next;
  }
}

// Palette im VGA16Controller registrieren (im setup() nach DisplayController.begin() aufrufen!)
void setupKCPalette() {
  for (int i = 0; i < 16; i++) {
    DisplayController.setPaletteItem(i, kc_fg_palette[i]);
  }
}




void renderKC85Scanlines(int y_from, int y_to) {
  if (y_from < 0) y_from = 0;
  if (y_to > 256) y_to = 256;
  if (y_from >= y_to) return;

  uint32_t frame_base = (io84 & 0x01) ? 0x8000 : 0x0000;

  uint8_t* pixel_ram  = kc_irm + frame_base;
  uint8_t* color_ram  = kc_irm + frame_base + 0x4000;

  bool blink_phase = (io86 == 0x63) ? true : (((millis() / 250) & 1) != 0);
  bool blink_enabled = ((pio_a & 0x01) != 0) && !(io86 & 0x80);
  bool hires_mode    = ((io84 & 0x08) == 0);
  const uint8_t hires_vga[4] = { 0, 2, 5, 7 };

  int start_y = y_from;
  if (osd_frames > 0 && y_from < 8) {
    start_y = 8;
  }

  for (int y = start_y; y < y_to; y++) {
    uint32_t* scanline32 = (uint32_t*)DisplayController.getScanline(y);
    for (int col = 0; col < 40; col++) {
      uint16_t addr   = (col << 8) | y;
      uint8_t  pixels = pixel_ram[addr];
      uint8_t  color  = color_ram[addr];

      if (hires_mode) {
        uint8_t b0 = (hires_vga[((pixels >> 7) & 1) | ((color >> 6) & 2)] << 4)

                     |  hires_vga[((pixels >> 6) & 1) | ((color >> 5) & 2)];
        uint8_t b1 = (hires_vga[((pixels >> 5) & 1) | ((color >> 4) & 2)] << 4)

                     |  hires_vga[((pixels >> 4) & 1) | ((color >> 3) & 2)];
        uint8_t b2 = (hires_vga[((pixels >> 3) & 1) | ((color >> 2) & 2)] << 4)

                     |  hires_vga[((pixels >> 2) & 1) | ((color >> 1) & 2)];
        uint8_t b3 = (hires_vga[((pixels >> 1) & 1) | ((color >> 0) & 2)] << 4)

                     |  hires_vga[((pixels >> 0) & 1) | ((color << 1) & 2)];
        scanline32[col] = (uint32_t)b0 | ((uint32_t)b1 << 8) | ((uint32_t)b2 << 16) | ((uint32_t)b3 << 24);
      } else {
        uint8_t fg = kc_fg_to_vga16[(color >> 3) & 0x0F];
        uint8_t bg = kc_bg_to_vga16[color & 0x07];

        if ((color & 0x80) && blink_enabled) {
          if (io86 == 0x63) {
            // Nur die Vordergrund-Raute des Diamanten glitzert (Hintergrund bleibt schwarz!)
            if (((y - (int)(millis() / 50)) & 0x07) < 3) {
              fg = 0; // Strahlendes Weiß auf den gesetzten Diamant-Pixeln
            }
          } else if (blink_phase) {
            uint8_t tmp = fg;
            fg = bg;
            bg = tmp;
          }
        }
        uint32_t fg32   = (uint32_t)((fg << 4) | fg) * 0x01010101UL;
        uint32_t bg32   = (uint32_t)((bg << 4) | bg) * 0x01010101UL;
        uint32_t mask32 = px8_mask[pixels];
        scanline32[col] = (fg32 & mask32) | (bg32 & ~mask32);
      }
    }
  }
}

void renderKC85Screen() {
  if (osd_frames > 0) {
    osd_frames--;
    const uint8_t* font = fabgl::FONT_8x8.data;
    int len = strlen(osd_text);
    for (int glyph_y = 0; glyph_y < 8; glyph_y++) {
      uint32_t* line32 = (uint32_t*)DisplayController.getScanline(glyph_y);
      for (int i = 0; i < len && i < 40; i++) {
        uint8_t  bits   = font[((uint8_t)osd_text[i] << 3) + glyph_y];
        uint32_t mask32 = px8_mask[bits];
        line32[i] = 0x66666666UL & ~mask32;
      }
    }
  }
  renderKC85Scanlines(0, 256);
}


// Hilfsfunktion: PIO-Zugriff über CHIPS-Pinbus abbilden (mit Pull-Ups = 0xFF an den Eingängen!)
uint8_t pio_io(bool is_write, uint8_t port, uint8_t data) {
  uint64_t pins = Z80PIO_CE | Z80_IORQ;
  if (port & 0x01) pins |= Z80PIO_BASEL;
  if (port & 0x02) pins |= Z80PIO_CDSEL;

  Z80PIO_SET_PA(pins, pio_a);
  Z80PIO_SET_PB(pins, pio_b);

  if (is_write) {
    pins |= Z80_WR;
    Z80_SET_DATA(pins, data);
    if (port == 0x88) pio_a = data;
    if (port == 0x89) {
      pio_b = data;
      // Lautstärke ohne Bit-0-Stummschaltung (Bits 1..3 Low-Aktiv: 0 = laut, 7 = leise)
      uint8_t att = (data >> 1) & 0x07;
      int vol = ((7 - att) * 45) / 7;
      if (vol < 10) vol = 10; // Mindestlautstärke, damit nie komplett stumm
      kc_tone0.setVolume(vol);
      kc_tone1.setVolume(vol);
    }
  } else {
    pins |= Z80_RD;
  }

  pins = z80pio_tick(&pio, pins);

  if (is_write && (port == 0x8A || port == 0x8B)) {
    pio_a = pio.port[Z80PIO_PORT_A].output;
    pio_b = pio.port[Z80PIO_PORT_B].output;
  }

  return Z80_GET_DATA(pins);
}

/*
  uint8_t ctc_io(bool is_write, uint8_t port, uint8_t data) {
  static bool     expect_tc[4]   = { false, false, false, false };
  static uint16_t prescaler[4]   = { 16, 16, 16, 16 };
  static bool     ch2_tone_timer = false;
  static bool     ch2_is_counter = false;

  Serial.printf("CTC_IO: wr=%d port=%d data=%d", is_write, port, data);
  Serial.println();

  uint64_t pins = Z80CTC_CE | Z80_IORQ;
  if (port & 0x01) pins |= Z80CTC_CS0;
  if (port & 0x02) pins |= Z80CTC_CS1;

  if (is_write) {
    pins |= Z80_WR;
    Z80_SET_DATA(pins, data);

    uint8_t ch = port & 0x03;
    if (expect_tc[ch]) {
      expect_tc[ch] = false;
      uint32_t tc = data;//(data == 0) ? 256 : data;

      if (ch == 2 && ch2_tone_timer) {
        ch2_tone_timer = false;
        if (ch2_is_counter) {
          // 50-Hz-Counter-Mode (CAOS BEEP / ERROR-Beep / UP 35H)
          if (data == 0) {
            sound_infinite   = true;
            sound_ticks_left = 0;
          } else {
            sound_infinite   = false;
            sound_ticks_left = data;
          }
        } else {
          // Timer-Mode (Spieleffekte wie Diamanten): nach 1 Frame (20 ms) sauber beenden
          sound_infinite   = false;
          sound_ticks_left = 1;
        }
      } else if (ch == 0 || ch == 1) {
        uint32_t base_clk = (prescaler[ch] == 1) ? 875000UL : 1750000UL;
        uint32_t freq     = base_clk / (2UL * prescaler[ch] * tc);
        //if (freq > 20000) freq = 6000; // Ultra-kurze Klick-Impulse (tc=1..2 wie bei Boulder Dash) hörbar machen!

        if (ch == 0) {
          if (sound_enabled && freq >= 15) { // && freq <= 20000) {
            if (freq != last_freq0) {
              kc_tone0.setFrequency(freq);
              last_freq0 = freq;
            }
            kc_tone0.enable(true);
            tone0_min_until = millis() + 12;
          } else {
            kc_tone0.enable(false);
            last_freq0 = 0;
          }
        } else {
          if (sound_enabled && freq >= 15) { // && freq <= 20000) {
            if (freq != last_freq1) {
              kc_tone1.setFrequency(freq);
              last_freq1 = freq;
            }
            kc_tone1.enable(true);
            tone1_min_until = millis() + 12;
          } else {
            kc_tone1.enable(false);
            last_freq1 = 0;
          }
        }
      }
    } else if (data & 0x01) {
      if (data & 0x40) {
        prescaler[ch] = 1;
      } else {
        prescaler[ch] = (data & 0x20) ? 256 : 16;
      }
      expect_tc[ch] = ((data & 0x04) != 0);

      if (ch == 2) {
        ctc2_irq_enabled = ((data & 0x80) != 0);
        ch2_is_counter   = ((data & 0x40) != 0);
        ch2_tone_timer   = ((data & 0x04) != 0);
        if (data == 0x03 || ((data & 0x02) && !(data & 0x04))) {
          sound_ticks_left = 0;
          sound_infinite   = false;
          kc_tone0.enable(false);
          kc_tone1.enable(false);
          last_freq0 = 0;
          last_freq1 = 0;
        }
      }

      if (data & 0x02) {
        uint32_t now = millis();
        if (ch == 0 && now >= tone0_min_until) {
          kc_tone0.enable(false);
          last_freq0 = 0;
        }
        if (ch == 1 && now >= tone1_min_until) {
          kc_tone1.enable(false);
          last_freq1 = 0;
        }
      }
    }
  } else {
    pins |= Z80_RD;
  }
  pins = z80ctc_tick(&ctc, pins);
  return Z80_GET_DATA(pins);
  }*/


uint8_t ctc_io(bool is_write, uint8_t port, uint8_t data) {
  static bool     expect_tc[4]   = { false, false, false, false };
  static uint16_t prescaler[4]   = { 16, 16, 16, 16 };
  static bool     ch2_tone_timer = false;
  static bool     ch2_is_counter = false;

  uint64_t pins = Z80CTC_CE | Z80_IORQ;
  if (port & 0x01) pins |= Z80CTC_CS0;
  if (port & 0x02) pins |= Z80CTC_CS1;



  if (is_write) {
    pins |= Z80_WR;
    Z80_SET_DATA(pins, data);

    uint8_t ch = port & 0x03;
    /*
        static int ctc_dbg = 0;
        if (ctc_dbg < 80) {
          ctc_dbg++;
          Serial.printf("#%02d CH%d=%02X (PC=%04X P88=%02X)\n", ctc_dbg, ch, data, cpu.getPC(), pio_a);
        }*/

    if (expect_tc[ch]) {
      expect_tc[ch] = false;
      uint32_t tc = (data == 0) ? 256UL : (uint32_t)data; // Z80-CTC: 0 bedeutet Teiler 256!

      if (ch == 2 && ch2_tone_timer) {
        ch2_tone_timer = false;
        if (ch2_is_counter) {
          if (data == 0) {
            sound_infinite   = true;
            sound_ticks_left = 0;
          } else {
            sound_infinite   = false;
            sound_ticks_left = data;
          }
        } else {
          sound_infinite   = false;
          sound_ticks_left = 1;
        }
      } else if (ch == 3) {
        ctc3_tc            = tc;
        ctc3_counter       = tc;
        ctc3_period_cycles = (uint32_t)prescaler[3] * tc;
      } else if (ch == 0 || ch == 1) {
        uint32_t base_clk = (prescaler[ch] == 1) ? 875000UL : 1750000UL;
        uint32_t freq     = base_clk / (2UL * prescaler[ch] * tc);

        if (ch == 0) {
          ctc0_period_cycles = (uint32_t)prescaler[0] * tc;
          if (sound_enabled && freq >= 15 && freq <= 18000) {
            if (freq != last_freq0) {
              kc_tone0.setFrequency(freq);
              last_freq0 = freq;
            }
            kc_tone0.enable(true);
            tone0_min_until = millis() + 100; // Multiplex-Note mindestens 55 ms hörbar halten!
          } else if (millis() >= tone0_min_until) {
            kc_tone0.enable(false);
            last_freq0 = 0;
          }
        } else {
          ctc1_period_cycles = (uint32_t)prescaler[1] * tc;
          if (sound_enabled && freq >= 15 && freq <= 18000) {
            if (freq != last_freq1) {
              kc_tone1.setFrequency(freq);
              last_freq1 = freq;
            }
            kc_tone1.enable(true);
            tone1_min_until = millis() + 55;
          } else if (millis() >= tone1_min_until) {
            kc_tone1.enable(false);
            last_freq1 = 0;
          }
        }
      }
    } else if (data & 0x01) {
      // Bit 0 == 1 -> Kanal-Steuerwort
      if (data & 0x40) {
        prescaler[ch] = 1;
      } else {
        prescaler[ch] = (data & 0x20) ? 256 : 16;
      }
      expect_tc[ch] = ((data & 0x04) != 0);

      if (ch == 0) ctc0_irq_enabled = ((data & 0x80) != 0);
      if (ch == 1) ctc1_irq_enabled = ((data & 0x80) != 0);

      if (ch == 2) {
        ctc2_irq_enabled = ((data & 0x80) != 0);
        ch2_is_counter   = ((data & 0x40) != 0);
        ch2_tone_timer   = ((data & 0x04) != 0);
        if (data == 0x03 || ((data & 0x02) && !(data & 0x04))) {
          sound_ticks_left = 0;
          sound_infinite   = false;
          kc_tone0.enable(false);
          kc_tone1.enable(false);
          last_freq0 = 0;
          last_freq1 = 0;
        }
      }
      if (ch == 3) {
        ctc3_irq_enabled = ((data & 0x80) != 0);
        ctc3_is_counter  = ((data & 0x40) != 0);
        if (data & 0x02) ctc3_irq_enabled = false;
      }

      if ((data & 0x02) && !(data & 0x04)) {
        uint32_t now = millis();
        if (ch == 0) {
          if (!(data & 0x80)) ctc0_irq_enabled = false;
          if (now >= tone0_min_until) {
            kc_tone0.enable(false);
            last_freq0 = 0;
          }
        }
        if (ch == 1) {
          if (!(data & 0x80)) ctc1_irq_enabled = false;
          if (now >= tone1_min_until) {
            kc_tone1.enable(false);
            last_freq1 = 0;
          }
        }
      }
    } else {
      // Bit 0 == 0 -> Interrupt-Vektor-Basisbyte für alle 4 CTC-Kanäle!
      ctc_vec_base = data & 0xF8;
    }
  } else {
    pins |= Z80_RD;
  }
  pins = z80ctc_tick(&ctc, pins);
  return Z80_GET_DATA(pins);
}

int readByte(void* context, int address) {
  uint16_t addr = address & 0xFFFF;

  // 1. CAOS-E ROM (8 KB, E000-FFFF): nur aktiv, wenn PIO A Bit 0 = 1!
  if (addr >= 0xE000 && (pio_a & 0x01)) {
    return rom_caos_e[addr - 0xE000];
  }

  // 2. Aktive Autostart-Module (ID 0x01, z. B. M033 TYPESTAR) auf C000-DFFF
  //    (solange kein aktiver CAOS-Systemaufruf via RST 28H / 0xF003 läuft!)
  if (addr >= 0xC000 && addr < 0xE000 && !c000_in_caos) {
    for (int i = 0; i < 6; i++) {
      if (user_slots[i].id_byte == 0x01 && (user_slots[i].ctrl & 0x01)) {
        uint32_t phys_offset = 0;
        if (resolveUserSlot(user_slots[i], addr, phys_offset)) {
          return user_slots[i].data[phys_offset];
        }
      }
    }
  }

  // 3. Wenn CAOS aktiv läuft (PC >= E000 bei aktivem CAOS-E oder während RST 28H), hat CAOS-C Vorrang
  bool cpu_in_caos = ((cpu.getPC() >= 0xE000) && (pio_a & 0x01)) || c000_in_caos;
  if (addr >= 0xC000 && addr < 0xE000 && cpu_in_caos && (io86 & 0x80)) {
    return rom_caos_c[(addr - 0xC000) & 0x0FFF];
  }
  /*
    // 2. Wenn CAOS aktiv läuft (PC >= E000 bei aktivem CAOS-E oder während RST 28H), hat CAOS-C Vorrang
    bool cpu_in_caos = ((cpu.getPC() >= 0xE000) && (pio_a & 0x01)) || c000_in_caos;
    if (addr >= 0xC000 && addr < 0xE000 && cpu_in_caos && (io86 & 0x80)) {
      return rom_caos_c[(addr - 0xC000) & 0x0FFF];
    }

    // 3. Aktive Autostart-Module (ID 0x01, z. B. M033 TYPESTAR) auf C000-DFFF
    if (addr >= 0xC000 && addr < 0xE000) {
      for (int i = 0; i < 6; i++) {
        if (user_slots[i].id_byte == 0x01 && (user_slots[i].ctrl & 0x01)) {
          uint32_t phys_offset = 0;
          if (resolveUserSlot(user_slots[i], addr, phys_offset)) {
            return user_slots[i].data[phys_offset];
          }
        }
      }
    }
  */
  // 4. Reguläres CAOS-C / BASIC / RAM-C-Modus auf C000-DFFF
  if (addr >= 0xC000 && addr < 0xE000) {
    if (c000_ram_mode) {
      return c000_in_caos ? rom_caos_c[(addr - 0xC000) & 0x0FFF] : kc_ram[addr];
    }
    if (io86 & 0x80) {
      return rom_caos_c[(addr - 0xC000) & 0x0FFF];
    }
    if (pio_a & 0x80) {
      return rom_basic[addr - 0xC000];
    }
  }

  // 5. D004-Boot-ROM (Schacht 0xFC, C000-DFFF oder E000-FFFF, wenn interne ROMs aus sind)
  uint8_t d004_val = 0xFF;
  if (d004.kcReadMem(addr, d004_val)) {
    return d004_val;
  }

  // 6. IRM / Bildspeicher 8000-BFFF (hat Vorrang vor Modulen auf 8000h)
  if (addr >= 0x8000 && addr < 0xC000 && (pio_a & 0x04)) {

    if (addr >= 0xB700) return kc_irm[addr - 0x8000];
    uint32_t bank  = (addr < 0xA800 && (io84 & 0x04)) ? 0x8000 : 0x0000;
    uint32_t plane = (io84 & 0x02) ? 0x4000 : 0x0000;
    return kc_irm[bank + plane + (addr - 0x8000)];
  }

  // 7. Internes Basis-RAM0 (0000-3FFF hat immer Vorrang vor externen Modulen)
  if (addr < 0x4000) {
    if (pio_a == 0x00 && addr >= 0x0800 && addr < 0x1E00 &&
        user_slots[2].id_byte == 0xF6 && user_slots[2].data) {
      return user_slots[2].data[0x4000UL + addr];
    }
    return kc_ram[addr];
  }

  // 7a. Internes 64 KB RAM8 (Schacht 0C: 0x8000-0xBFFF, 4 Segmente über io84 Bits 5..4)
  if (kc_ram8 && (ram8_ctrl & 0x01) && addr >= 0x8000 && addr < 0xC000) {
    uint8_t  bank = (io84 >> 4) & 0x03;
    uint32_t seg  = (uint32_t)bank << 14;
    return kc_ram8[seg + (addr - 0x8000)];
  }

  // 8. Externe Modulschächte (0x10 -> 0x14 -> 0x18 -> 0x1C)
  for (int i = 0; i < 6; i++) {
    uint32_t phys_offset = 0;
    if (resolveUserSlot(user_slots[i], addr, phys_offset)) {
      return user_slots[i].data[phys_offset];
    }
  }

  // 9. Grund-RAM ab 0x4000..0xBFFF (inkl. internem 64 KB RAM8 ab 0x8000 über PIO B Bit 5 + IO 84h Bits 5..4)
  if (addr < 0x8000) {
    return kc_ram[addr];
  }


  if (addr < 0xC000) {
    if (kc_ram8 && ((pio_b & 0x20) || (ram8_ctrl & 0x01))) {
      uint8_t bank = (ram8_ctrl & 0x01) ? ((ram8_ctrl >> 4) & 0x03) : ((io84 >> 4) & 0x03);
      uint32_t seg = (uint32_t)bank << 14;
      return kc_ram8[seg + (addr - 0x8000)];
    }
    return kc_ram[addr];
  }

  // 10. Internes RAM-C (C000-DFFF, wenn io86 Bit 0 = 1 und kein Modul dort liegt)
  if (addr >= 0xC000 && addr < 0xE000 && ((io86 & 0x01) || (io86 & 0x40))) {
    return kc_ram[addr];
  }
  return 0xFF;
}


void writeByte(void* context, int address, int value) {
  uint16_t addr = address & 0xFFFF;
  uint8_t  val  = value & 0xFF;

  // 1. IRM / Bildspeicher 8000-BFFF (wenn aktiv, fängt Schreibzugriffe ab)
  if (addr >= 0x8000 && addr < 0xC000 && (pio_a & 0x04)) {

    if (addr >= 0xB700) {
      kc_irm[addr - 0x8000] = val;
      return;
    }
    uint32_t bank  = (addr < 0xA800 && (io84 & 0x04)) ? 0x8000 : 0x0000;
    uint32_t plane = (io84 & 0x02) ? 0x4000 : 0x0000;
    kc_irm[bank + plane + (addr - 0x8000)] = val;
    return;
  }


  // 2. Internes Basis-RAM0 (nur 0000-3FFF hat Vorrang vor Modulen!)
  if (addr < 0x4000) {
    if (pio_a == 0x00 && addr >= 0x0800 && addr < 0x1E00 &&
        user_slots[2].id_byte == 0xF6 && user_slots[2].data) {
      user_slots[2].data[0x4000UL + addr] = val;
      return;
    }
    kc_ram[addr] = val;
    return;
  }

  // 2a. Internes 64 KB RAM8 (Schacht 0C: 0x8000-0xBFFF, 4 Segmente über io84 Bits 5..4)
  if (kc_ram8 && (ram8_ctrl & 0x01) && addr >= 0x8000 && addr < 0xC000) {
    if (ram8_ctrl & 0x02) { // Bit 1 = Schreibfreigabe!
      uint8_t  bank = (io84 >> 4) & 0x03;
      uint32_t seg  = (uint32_t)bank << 14;
      kc_ram8[seg + (addr - 0x8000)] = val;
    }
    return;
  }

  // 3. Beschreibbare externe RAM-Module (überlagern RAM4 4000-7FFF & RAM8 8000-BFFF)
  for (int i = 0; i < 6; i++) {
    if (user_slots[i].is_ram && (user_slots[i].ctrl & 0x03) == 0x03) {
      uint32_t phys_offset = 0;
      if (resolveUserSlot(user_slots[i], addr, phys_offset)) {
        user_slots[i].data[phys_offset] = val;
        return;
      }
    }
  }

  // 3a. Internes RAM4 (4000-7FFF) & RAM8 (8000-BFFF in 4 x 16 KB Segmenten über io84 Bits 5..4)
  if (addr < 0x8000) {
    kc_ram[addr] = val;
    return;
  }


  // 4. Grund-RAM bis 0xBFFF (inkl. internem 64 KB RAM8 ab 0x8000)
  if (addr < 0xC000) {
    if (kc_ram8 && ((pio_b & 0x20) || (io86 & 0x01))) {
      if ((pio_b & 0x40) || (io86 & 0x02)) {
        uint8_t bank = (ram8_ctrl & 0x01) ? ((ram8_ctrl >> 4) & 0x03) : ((io84 >> 4) & 0x03);
        uint32_t seg = (uint32_t)bank << 14;
        //uint32_t seg = (uint32_t)((io84 >> 4) & 0x03) << 14;
        kc_ram8[seg + (addr - 0x8000)] = val;
      }
      return;
    }
    kc_ram[addr] = val;
    return;
  }

  // 5. Internes RAM-C (C000-DFFF, wenn io86 Bit 0 + Bit 1 freigegeben)
  if (addr >= 0xC000 && addr < 0xE000 && (((io86 & 0x03) == 0x03) || (io86 & 0x20))) {
    kc_ram[addr] = val;
    return;
  }
}


int readWord(void* context, int address) {
  return readByte(context, address) | (readByte(context, address + 1) << 8);
}

void writeWord(void* context, int address, int value) {
  writeByte(context, address, value & 0xFF);
  writeByte(context, address + 1, (value >> 8) & 0xFF);
}


inline bool isGIDEPortActive() {
  if (!gide.enabled) return false;
  for (int i = 0; i < 6; i++) {
    if (user_slots[i].id_byte == 0xF9) {
      // Wenn ein GIDE-ROM steckt, entscheidet dessen Steuerbyte Bit 2 (P)
      return (user_slots[i].ctrl & 0x04) != 0;
    }
  }
  // Ohne GIDE-ROM sind die Ports bei aktiviertem GIDE immer direkt offen
  return true;
}

int readIO(void* context, int address) {
  uint8_t port = address & 0xFF;

  // 1. D004-Koppel-RAM & Steuerung (Ports 0xF0..0xF4)
  if (port >= 0xF0 && port <= 0xF4 && d004.enabled) {
    return d004.kcReadIO(address & 0xFFFF);
  }

  // 2. Modulschacht-Abfrage (Port 0x80)
  if (port == 0x80) {
    uint8_t slot = (address >> 8) & 0xFF;
    if (slot == 0) slot = cpu.readRegByte(Z80_B);

    if (slot == 0xFC && d004.enabled) return 0xA7; // D004-Kennbyte!
    if (slot == 0x1C && gide.enabled && user_slots[5].id_byte == 0xFF) return 0xF9; // GIDE-Kennbyte ohne ROM!

    // Alle 6 Steckplätze (08, 0C, 10, 14, 18, 1C) auf eingesteckte Module prüfen (inkl. 0xEE / 0xFD)
    for (int i = 0; i < 6; i++) {
      if (user_slots[i].slot_addr == slot && user_slots[i].id_byte != 0xFF) {
        return user_slots[i].id_byte;
      }
    }

    // Fallback, wenn Schacht 08 oder 0C leer ist -> internes BASIC-ROM / 64K RAM8
    if (slot == 0x08) return 0xFC;
    if (slot == 0x0C) return 0xF4;

    return 0xFF;
  }

  // 3. M003 / M053 V.24-Ports (0x08..0x0F laut Handbuch Tafel 1):
  //    0x08 = Daten Kanal A (RxD), 0x09 = Daten Kanal B (RxD)
  //    0x0A = Status Kanal A (RR0/RR1), 0x0B = Status Kanal B (RR0/RR1)
  if (printer_enabled && (port & 0xF8) == 0x08) {
    if (port == 0x08) {
      return v24RxRead(); // Empfangenes Zeichen vom PC an KC85 übergeben
    }
    if (port == 0x09) {
      return 0x00;
    }
    if (port == 0x0A || port == 0x0B) {
      uint8_t ch  = port & 0x01;
      uint8_t reg = dart_reg_ptr[ch];
      dart_reg_ptr[ch] = 0;
      if (reg == 1) return 0x01; // RR1: All Sent = 1
      uint8_t rr0 = 0x2C;        // Tx Buffer Empty (0x04) + DCD (0x08) + CTS (0x20)
      if (port == 0x0A && v24RxAvailable()) {
        rr0 |= 0x01;             // RR0 Bit 0: Rx Character Available
      }
      return rr0;
    }
    return 0x00;
  }

  // 4. M052 USB-PIO (Ports 0x2C..0x2F)
  if ((port & 0xFC) == 0x2C && m052.enabled) {
    return m052.readIO(port);
  }

  // 5. System-PIO (0x88..0x8B), CTC (0x8C..0x8F) & Schaltports (0x84, 0x86)
  if (port == 0x88) return pio_a;
  if (port == 0x89) return pio_b;
  if (port == 0x84) return io84;
  if (port == 0x86) return io86;
  if ((port & 0xFC) == 0x88) return pio_io(false, port, 0);
  if ((port & 0xFC) == 0x8C) return ctc_io(false, port, 0);

  // 6. GIDE-Ports (0x50..0x5F): nur aktiv, wenn Bit 2 (P = 0x04) im Steuerbyte gesetzt ist
  if ((port & 0xF0) == 0x50) {
    return isGIDEPortActive() ? gide.readIO(address & 0xFFFF) : 0xFF;
  }

  return 0xFF;
}

void writeIO(void* context, int address, int value) {
  uint8_t port = address & 0xFF;
  uint8_t val  = value & 0xFF;
/*
  static uint32_t dbg2_t = 0;
  if (millis() - dbg2_t > 500 && (port == 0x88 || (port >= 0x8C && port <= 0x8F))) {
    dbg2_t = millis();
    Serial.printf("LATE IO port=%02X val=%02X (PC=%04X vec=%02X)\n", port, val, cpu.getPC(), ctc_vec_base);
  }*/


  // 1. D004-Koppel-RAM & Steuerung (Ports 0xF0..0xF4)
  if (port >= 0xF0 && port <= 0xF4 && d004.enabled) {
    d004.kcWriteIO(address & 0xFFFF, val);
    return;
  }

  // 2. GIDE-Ports (0x50..0x5F)
  if ((port & 0xF0) == 0x50) {
    if (isGIDEPortActive()) gide.writeIO(address & 0xFFFF, val);
    return;
  }

  // 3. M003 / M053 V.24-Ausgabe (0x08 = Kanal A Daten, 0x09 = Kanal B Daten, 0x0A/0x0B = Steuerwort)
  if (printer_enabled && (port & 0xF8) == 0x08) {
    if (port == 0x08 || port == 0x09) {
      printKC85Char(val);
    } else if (port == 0x0A || port == 0x0B) {
      uint8_t ch = port & 0x01;
      if (dart_reg_ptr[ch] == 0) {
        dart_reg_ptr[ch] = val & 0x07; // Bits 2..0 wählen nächstes Leseregister (RR0..RR7)
      } else {
        dart_reg_ptr[ch] = 0;          // Schreibregister WR1..WR7 beschrieben -> zurück auf RR0
      }
    }
    return;
  }

  // 4. M052 USB-PIO (Ports 0x2C..0x2F)
  if ((port & 0xFC) == 0x2C && m052.enabled) {
    m052.writeIO(port, val);
    return;
  }

  // 5. Modulschacht-Steuerung (Port 0x80)
  if (port == 0x80) {
    uint8_t slot = (address >> 8) & 0xFF;
    if (slot == 0) slot = cpu.readRegByte(Z80_B);
    //Serial.printf("MODUL WR slot=%02X val=%02X (PC=%04X)\n", slot, val, cpu.getPC());
    if (slot == 0xFC && d004.enabled) {
      d004.ctrl_byte = val;
      return;
    }

    // Zuerst eingesteckte Module in allen 6 Schächten (08, 0C, 10, 14, 18, 1C) bedienen
    for (int i = 0; i < 6; i++) {
      if (user_slots[i].slot_addr == slot && user_slots[i].id_byte != 0xFF) {
        user_slots[i].ctrl = val;
        return;
      }
    }

    // Fallback, wenn Schacht 08 oder 0C leer ist -> internes BASIC-ROM / 64K RAM8 schalten
    if (slot == 0x08) {
      if (val & 0x01) pio_a |= 0x80;
      else            pio_a &= ~0x80;
      return;
    }

    if (slot == 0x0C) {
      ram8_ctrl = val;
      return;
    }
    return;
  }

  // 6. Bildspeicher- & System-Schaltports (0x84, 0x86) mit Rasterstrahl-Sync
  if (port == 0x84) {
    if (val != io84 && cur_beam_y > last_rendered_y) {
      renderKC85Scanlines(last_rendered_y, cur_beam_y);
      last_rendered_y = cur_beam_y;
    }
    io84 = val;
    return;
  }

  if (port == 0x86) {
    if (val != io86 && cur_beam_y > last_rendered_y) {
      renderKC85Scanlines(last_rendered_y, cur_beam_y);
      last_rendered_y = cur_beam_y;
    }
    io86 = val;
    return;
  }

  // 7. System-PIO (0x88..0x8B) & CTC (0x8C..0x8F)
  if (port == 0x88) pio_a = val;
  if (port == 0x89) pio_b = val;

  if ((port & 0xFC) == 0x88) {
    pio_io(true, port, val);
    return;
  }
  if ((port & 0xFC) == 0x8C) {
    ctc_io(true, port, val);
    return;
  }
}

inline bool isSlotFree(int s) {
  if (s < 0 || s > 5) return false;
  if (user_slots[s].id_byte != 0xFF) return false; // Externes Modul steckt schon drin
  if (s == 0 && (pio_a & 0x80))      return false; // Schacht 08 durch aktives BASIC-ROM belegt!
  if (s == 1 && (ram8_ctrl & 0x01))  return false; // Schacht 0C durch aktives 64K RAM8 belegt!
  return true;
}

bool insertROMModule(const String & path, int slot_idx = -1, bool warmstart = false) {
  File f = SD.open(path.c_str(), FILE_READ);
  if (!f) return false;

  size_t fsize = f.size();
  if (fsize == 0) {
    f.close();
    return false;
  }
  // Maximal 256 KB (0x40000) pro Schacht zulassen
  if (fsize > 0x40000) fsize = 0x40000;

  // Freien Schacht suchen, falls slot_idx == -1 (mit isSlotFree -> schont aktives BASIC / RAM8!)
  int target = slot_idx;
  if (target < 0 || target > 5) {
    target = -1;
    // 1. Zuerst die 4 Aufsatz-Schächte (Index 2..5 = 0x10..0x1C) prüfen
    for (int i = 2; i < 6; i++) {
      if (isSlotFree(i)) {
        target = i;
        break;
      }
    }
    // 2. Nur wenn 10..1C voll sind, Basisgerät-Schächte (08, 0C) prüfen, sofern wirklich frei
    if (target < 0) {
      for (int i = 0; i < 2; i++) {
        if (isSlotFree(i)) {
          target = i;
          break;
        }
      }
    }
    if (target < 0) {
      f.close();
      showKC85OSD("FEHLER: KEIN FREIER SCHACHT!");
      return false;
    }
  }

  // Gesamten 256K-Puffer des Schachts sauber mit 0xFF (unbeschriebenes EPROM) füllen
  memset(user_slots[target].data, 0xFF, 0x40000);
  f.read(user_slots[target].data, fsize);
  f.close();

  String lower = path;
  lower.toLowerCase();

  // Passendes KC85-Strukturbyte & Modulgröße anhand der Dateigröße bestimmen
  if (lower.indexOf("typestar") >= 0 || lower.indexOf("m033") >= 0 || lower.indexOf("auto") >= 0) {
    user_slots[target].size    = 0x4000; // 16 KB (2x 8 KB)
    user_slots[target].id_byte = 0x01;   // Autostart-Kennung!

  } else if (fsize <= 0x2000) {
    // 8 KB ROM (z. B. M012 TEXOR, M026 FORTH, M027 DEV)
    user_slots[target].size    = 0x2000;
    user_slots[target].id_byte = 0xFB;

  } else if (fsize <= 0x4000) {
    // 16 KB ROM (z. B. M028)
    user_slots[target].size    = 0x4000;
    user_slots[target].id_byte = 0xF8;

  } else if (fsize == 0x8000 && (lower.indexOf("gide") >= 0 || lower.indexOf("m064") >= 0)) {
    user_slots[target].size    = 0x8000; // 32 KB (4 x 8 KB Bänke)
    user_slots[target].id_byte = 0xF9;   // GIDE-Modul Kennbyte F9!

  } else if (fsize == 0x8000 && (lower.indexOf("m052") >= 0 || lower.indexOf("usb") >= 0 || lower.indexOf("kcnet") >= 0)) {
    user_slots[target].size    = 0x8000;
    user_slots[target].id_byte = 0xFD; // M052 Strukturbyte!
    m052.begin(sd_ready);

  } else if (fsize <= 0x10000) {
    // 32 KB / 64 KB ROM (4 x 16K Bänke über Bits 3..2 -> wie M011-ROM-Layout 0xF6 bzw. 0x73)
    user_slots[target].size    = 0x10000;
    user_slots[target].id_byte = 0x73; // Segmentiertes ROM (Bits 7..6 = Basis, Bits 5..2 = Bank)

  } else {
    // 128 KB / 256 KB segmentiertes ROM (z. B. M048 mit bis zu 16 x 16K Bänken)
    user_slots[target].size    = 0x40000;
    user_slots[target].id_byte = 0x73;
  }

  user_slots[target].ctrl   = 0x00;
  user_slots[target].is_ram = false;

  // CAOS-Steuerbyte-Spiegel im IRM (0xB800 + Schachtadresse -> Offset 0x3800) zurücksetzen
  if (kc_irm) {
    kc_irm[0x3800 + user_slots[target].slot_addr] = 0x00;
  }

  char msg[40];
  snprintf(msg, sizeof(msg), "ROM SCHACHT %02X (%uK / ID:%02X)",
           user_slots[target].slot_addr,
           (unsigned)(user_slots[target].size / 1024),
           user_slots[target].id_byte);
  showKC85OSD(msg);

  if (warmstart) {
    kc_key_head = 0;
    kc_key_tail = 0;
    pio_a = 0x05;
    io86  = 0x80;
    cpu.reset();
    cpu.setPC(0xE000);

    // Autostart-Modul (ID 0x01, z. B. M033 TYPESTAR oder GIDE direkt auf C000 einblenden & starten)
    if (user_slots[target].id_byte == 0x01 || user_slots[target].id_byte == 0xF9) {
      user_slots[target].ctrl = 0xC1;
      if (kc_irm) kc_irm[0x3800 + user_slots[target].slot_addr] = 0xC1;
    }
  }
  return true;
}

// Durchsucht einen Speicherbereich nach KC-Menüpunkten (0x7F 0x7F "NAME" 0x01)
// und gibt bei einem oder mehreren Treffern eine Auswahl (oder startet direkt bei 1 Treffer)
uint16_t selectKC85MenuEntry(const uint8_t* buf, size_t len, uint16_t base_addr) {

  struct Entry {
    char name[16];
    uint16_t start_addr;
  };

  Entry entries[12];
  int count = 0;

  for (size_t i = 0; i + 6 < len && count < 12; i++) {
    if (buf[i] == 0x7F && buf[i + 1] == 0x7F) {
      size_t p = i + 2;
      int n = 0;
      while (p < len && n < 15 && buf[p] >= 0x20 && buf[p] <= 0x7E) {
        entries[count].name[n++] = (char)buf[p++];
      }
      entries[count].name[n] = '\0';
      if (n >= 2 && p < len && buf[p] == 0x01) {
        entries[count].start_addr = base_addr + p + 1;
        count++;
        i = p;
      }
    }
  }

  if (count == 0) return 0;
  if (count == 1) return entries[0].start_addr;

  int sel = 0;
  auto kb = PS2Controller.keyboard();
  while (true) {
    drawKC85MenuText(3, 5, "  PROGRAMM AUSWAEHLEN (0xC000)    ", 6, 0);
    for (int r = 0; r < count + 2; r++) {
      drawKC85MenuText(3, 6 + r, "                                  ", 7, 1);
    }

    for (int i = 0; i < count; i++) {
      char line[36];
      snprintf(line, sizeof(line), " %c %-16s (%04X)        ",
               (i == sel ? '>' : ' '), entries[i].name, entries[i].start_addr);
      drawKC85MenuText(3, 7 + i, line, (i == sel) ? 0 : 7, (i == sel) ? 7 : 1);
    }
    drawKC85MenuText(3, 7 + count + 1, " ENTER: STARTEN | ESC: ABBRUCH    ", 6, 9);

    while (kb->virtualKeyAvailable()) {
      bool down;
      auto vk = kb->getNextVirtualKey(&down);
      if (!down) continue;
      if (vk == fabgl::VK_UP && sel > 0) sel--;
      else if (vk == fabgl::VK_DOWN && sel + 1 < count) sel++;
      else if (vk == fabgl::VK_RETURN || vk == fabgl::VK_KP_ENTER) {
        renderKC85Screen();
        return entries[sel].start_addr;
      } else if (vk == fabgl::VK_ESCAPE) {
        renderKC85Screen();
        return 0;
      }
    }
    delay(15);
  }
  renderKC85Screen();
}


bool loadKCCProgram(const char* path) {
  File f = SD.open(path, FILE_READ);
  if (!f || f.size() <= 128) {
    if (f) f.close();
    return false;
  }

  uint8_t hdr[128];
  f.read(hdr, 128);

  uint8_t  arg_count = hdr[16];
  uint16_t aadr      = hdr[17] | (hdr[18] << 8);
  uint16_t eadr      = hdr[19] | (hdr[20] << 8);
  uint16_t sadr      = hdr[21] | (hdr[22] << 8);

  size_t payload_len = f.size() - 128;
  if (eadr > aadr && (size_t)(eadr - aadr) <= payload_len) {
    payload_len = eadr - aadr;
  }

  // 1. Sonderfall: Programme für 0xC000..0xDFFF
  if (aadr >= 0xC000 && aadr < 0xE000) {
    if ((uint32_t)aadr + payload_len > 0xE000) {
      payload_len = 0xE000 - aadr;
    }
    f.read(kc_ram + aadr, payload_len);
    f.close();

    uint16_t start_pc = (arg_count >= 3 && sadr >= 0xC000 && sadr < 0xE000)
                        ? sadr
                        : selectKC85MenuEntry(kc_ram + aadr, payload_len, aadr);

    kc_key_head = 0;
    kc_key_tail = 0;
    pio_a = 0x05;
    pio_b = 0x00;
    io84  = 0x08;
    c000_in_caos = false;

    if (start_pc != 0) {
      c000_ram_mode = true;
      io86 = 0x03;

      // Pixel-RAM löschen (0x00), Farb-RAM auf Weiß auf Blau (0x39) setzen!
      // Nur den sichtbaren Pixelbereich löschen (0xB700..0xBFFF Systemvariablen unangetastet lassen!)
      memset(kc_irm, 0x00, 0x2800);          // Bild 0 Pixel
      memset(kc_irm + 0x8000, 0x00, 0x2800); // Bild 1 Pixel
      renderKC85Screen();

      uint16_t sp = cpu.readRegWord(Z80_SP) - 2;
      cpu.writeRegWord(Z80_SP, sp);
      kc_ram[sp]     = 0x00;
      kc_ram[sp + 1] = 0xE0;
      cpu.setPC(start_pc);
    } else {
      c000_ram_mode = false;
      io86 = 0x80;
      cpu.reset();
      cpu.setPC(0xE000);
    }
    return true;
  }

  // 2. Normale KCC-Programme (0x0100 .. 0xBFFF) – exakt wie im Original!
  if ((uint32_t)aadr + payload_len > 0xE000) {
    payload_len = 0xE000 - aadr;
  }
  f.read(kc_ram + aadr, payload_len);
  f.close();

  c000_ram_mode = false;
  c000_in_caos = false;
  kc_key_head = 0;
  kc_key_tail = 0;
  pio_a = 0x05;
  pio_b = 0x00;
  io84  = 0x08;
  io86  = 0x80;
  cpu.reset();
  cpu.setPC(0xE000);
  return true;
}

bool loadSSS(const char* path) {
  File f = SD.open(path, FILE_READ);
  if (!f) return false;

  size_t fsize = f.size();
  if (fsize < 6 || fsize > 48000) {
    f.close();
    return false;
  }

  uint8_t* buf = (uint8_t*)ps_malloc(fsize);
  if (!buf) {
    f.close();
    return false;
  }
  f.read(buf, fsize);
  f.close();

  size_t data_offset = 0;
  size_t prog_len = fsize;

  // Fall 1: 128-Byte KCC/KCB-Header (Ladeadresse 0x0401 steht an Offset 17/18)
  if (fsize > 132 && (buf[17] | (buf[18] << 8)) == 0x0401) {
    uint16_t eadr = buf[19] | (buf[20] << 8);
    data_offset = 128;
    prog_len = (eadr > 0x0401 && (size_t)(eadr - 0x0401) <= fsize - 128)
               ? (eadr - 0x0401) : (fsize - 128);
  }
  // Fall 2: Klassisches KC-Kassetten-BASIC mit 3x 0xD3 Kennung (11 Byte Kopf + 2 Byte Länge)
  else if (fsize > 16 && buf[0] == 0xD3 && buf[1] == 0xD3 && buf[2] == 0xD3) {
    uint16_t len16 = buf[11] | (buf[12] << 8);
    data_offset = 13;
    prog_len = (len16 > 2 && len16 <= fsize - 13) ? len16 : (fsize - 13);
  }
  // Fall 3: 128-Byte Blockvorspann + 3x 0xD3 Kennung (ab Offset 128)
  else if (fsize > 144 && buf[128] == 0xD3 && buf[129] == 0xD3 && buf[130] == 0xD3) {
    uint16_t len16 = buf[139] | (buf[140] << 8);
    data_offset = 141;
    prog_len = (len16 > 2 && len16 <= fsize - 141) ? len16 : (fsize - 141);
  }
  // Fall 4: Rohes .SSS mit 2-Byte-Längenangabe am Anfang (wie dein saveSSS)
  else {
    uint16_t len16 = buf[0] | (buf[1] << 8);
    if (len16 >= 4 && len16 <= fsize - 2 && (fsize - 2 - len16) <= 128) {
      data_offset = 2;
      prog_len = len16;
    } else {
      // Fallback: Zeilennummer + Token-Suche ab Offset 0..16
      for (size_t off = 0; off <= 16 && off + 6 < fsize; off++) {
        uint16_t line_num = buf[off + 2] | (buf[off + 3] << 8);
        uint8_t  tok      = buf[off + 4];
        if (line_num > 0 && line_num < 65000 && tok >= 0x20) {
          data_offset = off;
          prog_len = fsize - off;
          break;
        }
      }
    }
  }

  uint16_t basic_start = 0x0401;
  if (basic_start + prog_len >= 0x7F00) {
    prog_len = 0x7F00 - basic_start;
  }

  kc_ram[0x0400] = 0x00;
  memcpy(kc_ram + basic_start, buf + data_offset, prog_len);
  free(buf);

  // BASIC-Zeilen sauber auf Basis 0x0401 neu verketten (Relink!)
  uint16_t ptr = basic_start;
  uint16_t limit = basic_start + prog_len;

  while (ptr + 4 < limit) {
    uint16_t old_next = kc_ram[ptr] | (kc_ram[ptr + 1] << 8);
    if (old_next == 0x0000) break;

    uint16_t scan = ptr + 4;
    while (scan < limit && kc_ram[scan] != 0x00) {
      scan++;
    }
    if (scan >= limit) break;

    uint16_t new_next = scan + 1;
    kc_ram[ptr]     = new_next & 0xFF;
    kc_ram[ptr + 1] = (new_next >> 8) & 0xFF;
    ptr = new_next;
  }

  uint16_t basic_end = ptr;
  kc_ram[basic_end]     = 0x00;
  kc_ram[basic_end + 1] = 0x00;

  // Programmstart (0x03D5) UND Variablenzeiger (0x03D7, 0x03D9, 0x03DB) setzen!
  kc_ram[0x03D5] = basic_start & 0xFF;
  kc_ram[0x03D6] = (basic_start >> 8) & 0xFF;

  uint16_t svar_start = basic_end + 2;
  uint16_t ptr_addrs[] = { 0x03D7, 0x03D9, 0x03DB };
  for (int i = 0; i < 3; i++) {
    uint16_t a = ptr_addrs[i];
    kc_ram[a]     = svar_start & 0xFF;
    kc_ram[a + 1] = (svar_start >> 8) & 0xFF;
  }

  // Am Ende von loadSSS() (oder in loadKC85File()):
  *(kc_ram + 0x03D5) = 0x01; // TXTTAB = 0x0401 (Programmstart)
  *(kc_ram + 0x03D6) = 0x04;

  *(kc_ram + 0x03E5) = 0xB4; // Sprung nach 0x300 dort steht Basic-Start
  *(kc_ram + 0x03E6) = 0x03;
  *(kc_ram + 0x03D5) = 0x00;

  return (basic_end > basic_start);
}


// Liest den nächsten 128-Byte-Nutzdatenblock aus KC85-Kassetten-Container
// Gibt true zurück, wenn ein Block gelesen wurde; is_last = true beim Abschlussblock (0xFF)
bool readNextTapeBlock(uint8_t* dest128, bool & is_last) {
  if (!tape_buf || tape_pos >= tape_size) return false;

  // Optionales Sync-Muster (0x10 / 0x00) vor dem Block überspringen
  while (tape_pos + 130 <= tape_size &&
         (*(tape_buf + tape_pos) == 0x10 || *(tape_buf + tape_pos) == 0x00) &&
         *(tape_buf + tape_pos + 1) == *(tape_buf + tape_pos)) {
    tape_pos++;
  }

  if (tape_pos + 129 > tape_size) return false;

  uint8_t blk_num = *(tape_buf + tape_pos);
  is_last = (blk_num == 0xFF);
  memcpy(dest128, tape_buf + tape_pos + 1, 128);

  // 1 Byte Blocknummer + 128 Byte Daten + 1 Byte Prüfsumme überspringen
  tape_pos += 130;
  if (tape_pos > tape_size) tape_pos = tape_size;
  return true;
}

// Lädt einen mehrteiligen Kassetten-Container (.SSS/.KCC mit Blockstruktur) und startet Teil 1
bool loadTapeContainer(const char* path) {
  File f = SD.open(path, FILE_READ);
  if (!f) return false;

  size_t fsize = f.size();
  if (fsize < 260) {
    f.close();
    return false;
  }

  if (tape_buf) {
    free(tape_buf);
    tape_buf = nullptr;
  }
  tape_buf = (uint8_t*)ps_malloc(fsize);
  if (!tape_buf) {
    f.close();
    return false;
  }

  f.read(tape_buf, fsize);
  f.close();
  tape_size = fsize;
  tape_pos  = 0;

  // Prüfen, ob ein 128-Byte-Kassetten-Vorspann ("Beschreibung>" o. Ä.) vor Block 1 steht:
  // Wenn Byte 0 != 0x01 und Byte 128 == 0x01 -> ersten 128-Byte-Vorspann überspringen
  if (*(tape_buf + 0) != 0x01 && *(tape_buf + 128) == 0x01) {
    tape_pos = 128;
  }

  // Block 1 lesen -> enthält den KCC-Header der ersten Datei (z. B. SERVICE.KCC)
  uint8_t hdr[128];
  bool is_last = false;
  if (!readNextTapeBlock(hdr, is_last)) return false;

  uint8_t  arg_count = *(hdr + 16);
  uint16_t aadr      = *(hdr + 17) | (*(hdr + 18) << 8);
  uint16_t eadr      = *(hdr + 19) | (*(hdr + 20) << 8);
  uint16_t sadr      = *(hdr + 21) | (*(hdr + 22) << 8);

  if (aadr < 0x0100 || eadr <= aadr || eadr > 0xC000) {
    return false;
  }

  // Alle weiteren Blöcke dieser ersten Teildatei in den KC-RAM kopieren
  uint16_t write_ptr = aadr;
  uint8_t  blk[128];
  while (!is_last && write_ptr < eadr) {
    if (!readNextTapeBlock(blk, is_last)) break;
    size_t chunk = (eadr - write_ptr >= 128) ? 128 : (eadr - write_ptr);
    memcpy(kc_ram + write_ptr, blk, chunk);
    write_ptr += 128;
  }

  /*Serial.printf("Container geladen: %s (Teil 1: 0x%04X..0x%04X, Start=0x%04X, Rest=%u Bytes)\n",
                path, aadr, eadr, sadr, (unsigned)(tape_size - tape_pos));*/

  if (arg_count >= 3 && sadr >= 0x0100 && sadr < 0xE000) {
    pio_a = 0x0B;
    io86  = 0xE3;
    cpu.setPC(sadr);
  }
  return true;
}

void loadKC85File(const String & path) {
  String lower = path;
  lower.toLowerCase();
  // User-ROM-Modul (.ROM) in freien Schacht (0x10..0x1C) laden
  if (lower.endsWith(".rom")) {
    insertROMModule(path, -1, true);
    return;
  }

  if (lower.endsWith(".txt")) {
    importKC85Text(path.c_str());
    return;
  }

  if (lower.endsWith(".kcb")) {
    if (loadSSS(path.c_str())) {
      if ((pio_a & 0x80) == 0) {
        const char* cmd = "BASIC\r\r";
        for (int i = 0; cmd[i]; i++) pushKC85Key(cmd[i]);
      }
    }
    return;
  }
  File f = SD.open(path.c_str(), FILE_READ);
  bool is_container = false;
  if (f) {
    if (f.size() > 384) {
      int b0 = f.read();
      f.seek(17);
      int b17 = f.read();
      f.seek(128);
      int b128 = f.read();
      int b129 = f.read();
      if ((b0 == 0x01 && b17 >= 2 && b17 <= 10) ||
          (b128 == 0x01 && b129 != 0x00 && b129 != -1)) {
        is_container = true;
      }
    }
    f.close();
  }
  if (is_container) {
    loadTapeContainer(path.c_str());
    return;
  }
  if (lower.endsWith(".sss")) {
    loadSSS(path.c_str());
  } else {
    loadKCCProgram(path.c_str());
  }
}

void loadKC85FileList(std::vector<String>& files) {
  files.clear();
  if (!sd_ready) return;

  File dir = SD.open("/KC85");
  if (!dir || !dir.isDirectory()) return;

  File entry = dir.openNextFile();
  while (entry) {
    if (!entry.isDirectory()) {
      String name = String(entry.name());
      int slash = name.lastIndexOf('/');
      if (slash >= 0) name = name.substring(slash + 1);

      String lower = name;
      lower.toLowerCase();
      if (!name.startsWith(".") &&
          (lower.endsWith(".kcc") || lower.endsWith(".sss") || lower.endsWith(".kcb") ||
           lower.endsWith(".txt"))) {
        files.push_back("/KC85/" + name);
      }
    }
    entry.close();
    entry = dir.openNextFile();
  }
  dir.close();

  // Alphabetisch sortieren (Groß-/Kleinschreibung ignorieren)
  std::sort(files.begin(), files.end(), [](const String & a, const String & b) {
    return strcasecmp(a.c_str(), b.c_str()) < 0;
  });
}


void drawKC85MenuText(int col_start, int row, const char* text, uint8_t fg, uint8_t bg) {
  if (row < 0 || row >= 39) return;
  const uint8_t* font = fabgl::FONT_6x8.data;
  int len = strlen(text);

  for (int glyph_y = 0; glyph_y < 8; glyph_y++) {
    int y = row * 8 + glyph_y;
    if (y >= 256) break;
    uint8_t* line = DisplayController.getScanline(y);

    for (int i = 0; i < len && (col_start + i) < 40; i++) {
      uint8_t bits = font[((uint8_t)text[i] << 3) + glyph_y];
      int dst = (col_start + i) * 4;
      for (int p = 0; p < 4; p++) {
        uint8_t c_left  = (bits & (0x80 >> (p * 2)))     ? fg : bg;
        uint8_t c_right = (bits & (0x80 >> (p * 2 + 1))) ? fg : bg;
        line[dst + p] = (c_left << 4) | c_right;
      }
    }
  }
}


String saveSSS(const String & customName) {
  if (!sd_ready) return "KEINE SD-KARTE!";

  uint16_t basic_start = 0x0401;
  uint16_t basic_end   = *(kc_ram + 0x03D7) | (*(kc_ram + 0x03D8) << 8);

  if (basic_end <= basic_start + 2 || basic_end >= 0x7F00) {
    return "KEIN BASIC-PROGRAMM!";
  }

  String clean = customName;
  clean.trim();
  clean.toUpperCase();
  if (clean.length() == 0) return "ABGEBROCHEN!";

  String fullPath = "/KC85/" + clean + ".SSS";
  uint16_t prog_len = basic_end - basic_start;
  if (SD.exists(fullPath.c_str())) SD.remove(fullPath.c_str());    //wenn Datei existiert, erst löschen

  File f = SD.open(fullPath.c_str(), FILE_WRITE);
  if (!f) return "SCHREIBFEHLER!";

  uint8_t hdr[2];
  *(hdr + 0) = prog_len & 0xFF;
  *(hdr + 1) = (prog_len >> 8) & 0xFF;
  f.write(hdr, 2);
  f.write(kc_ram + basic_start, prog_len);
  f.close();

  //Serial.printf("SSS gespeichert: %s (%u Bytes)\n", fullPath.c_str(), prog_len);
  return "GESPEICHERT: " + clean + ".SSS";
}


void selectROMForSlot(int target_slot) {
  if (!sd_ready || target_slot < 0 || target_slot > 5) return;

  drawKC85MenuText(2, 2, "   ROM-MODUL FUER SCHACHT WAEHLEN   ", 6, 0);
  for (int i = 0; i < 21; i++) {
    drawKC85MenuText(2, 3 + i, "                                    ", 7, 4);
  }
  drawKC85MenuText(2, 24, " LESE .ROM DATEIEN AUF SD-KARTE...  ", 0, 6);

  std::vector<String> roms;
  File dir = SD.open("/KC85/ROMS");
  if (dir && dir.isDirectory()) {
    File entry;
    while ((entry = dir.openNextFile())) {
      if (!entry.isDirectory()) {
        String name = String(entry.name());
        int slash = name.lastIndexOf('/');
        if (slash >= 0) name = name.substring(slash + 1);
        String lower = name;
        lower.toLowerCase();
        if (!name.startsWith(".") && lower.endsWith(".rom") &&
            !lower.startsWith("caos") && lower != "basic.rom") {
          roms.push_back("/KC85/ROMS/" + name);
        }
      }
      entry.close();
    }
    dir.close();
  }

  std::sort(roms.begin(), roms.end(), [](const String & a, const String & b) {
    return strcasecmp(a.c_str(), b.c_str()) < 0;
  });

  drawKC85MenuText(2, 24, " ENTER: EINSTECKEN | ESC: ZURUECK   ", 6, 0);

  int sel = 0;
  int scroll = 0;
  auto kb = PS2Controller.keyboard();
  bool done = false;

  while (!done) {
    for (int i = 0; i < 19; i++) {
      int idx = scroll + i;
      char line[38];
      memset(line, ' ', 37);
      line[36] = 0;
      if (roms.empty()) {
        if (i == 0) snprintf(line, sizeof(line), " Keine .ROM in /KC85/ROMS gefunden! ");
      } else if (idx < (int)roms.size()) {
        String disp = roms[idx].substring(11); // "/KC85/ROMS/" (11 Zeichen) abschneiden
        snprintf(line, sizeof(line), " %c %-32.32s ", (idx == sel ? '>' : ' '), disp.c_str());
      }
      bool active = (idx == sel && !roms.empty());
      drawKC85MenuText(2, 4 + i, line, active ? 0 : 7, active ? 7 : 4);
    }

    while (kb->virtualKeyAvailable()) {
      bool down;
      auto vk = kb->getNextVirtualKey(&down);
      if (!down) continue;
      if (vk == fabgl::VK_ESCAPE) {
        done = true;
      } else if (vk == fabgl::VK_UP && sel > 0) {
        sel--;
        if (sel < scroll) scroll = sel;
      } else if (vk == fabgl::VK_DOWN && sel + 1 < (int)roms.size()) {
        sel++;
        if (sel >= scroll + 19) scroll = sel - 18;
      } else if ((vk == fabgl::VK_RETURN || vk == fabgl::VK_KP_ENTER) && !roms.empty()) {
        if (user_slots[target_slot].id_byte == 0xEE) printer_enabled = false;
        if (target_slot == 5 && gide.enabled)        gide.enabled    = false;
        insertROMModule(roms[sel], target_slot, false); // Direkt in den gewählten Schacht!
        done = true;
      }
    }
    delay(15);
  }
}


void setM052Enabled(bool enable) {
  if (enable) {
    if (!sd_ready || !SD.exists("/KC85/ROMS/M052.ROM")) {
      m052.enabled = false;
      return;
    }
    // Prüfen, ob M052 (0xFD) schon in einem Schacht steckt
    int target = -1;
    for (int s = 0; s < 6; s++) {
      if (user_slots[s].id_byte == 0xFD) {
        target = s;
        break;
      }
    }
    // Falls noch nicht gesteckt: ersten wirklich freien Schacht suchen (10..1C bevorzugt, dann 08/0C)
    if (target < 0) {
      for (int s = 2; s < 6; s++) {
        if (isSlotFree(s)) {
          target = s;
          break;
        }
      }
    }
    if (target < 0) {
      for (int s = 0; s < 2; s++) {
        if (isSlotFree(s)) {
          target = s;
          break;
        }
      }
    }
    if (target >= 0) {
      insertROMModule("/KC85/ROMS/M052.ROM", target, false);
    } else {
      m052.enabled = false;
    }
  } else {
    m052.enabled = false;
    for (int s = 0; s < 6; s++) {
      if (user_slots[s].id_byte == 0xFD) {
        user_slots[s].id_byte = 0xFF;
        user_slots[s].size    = 0;
        user_slots[s].ctrl    = 0x00;
        user_slots[s].is_ram  = false;
        memset(user_slots[s].data, 0xFF, 0x40000);
        if (kc_irm) kc_irm[0x3800 + user_slots[s].slot_addr] = 0x00;
      }
    }
  }
}

bool saveKC85Config() {
  if (!sd_ready) return false;
  if (SD.exists("/KC85/CONFIG.INI")) SD.remove("/KC85/CONFIG.INI");

  File f = SD.open("/KC85/CONFIG.INI", FILE_WRITE);
  if (!f) return false;

  f.printf("BASIC=%d\n",   (pio_a & 0x80) ? 1 : 0);
  f.printf("RAM8=%d\n",    (ram8_ctrl & 0x01) ? 1 : 0);
  f.printf("SOUND=%d\n",   sound_enabled ? 1 : 0);
  f.printf("FLOPPY=%d\n",  d004.enabled ? 1 : 0);
  f.printf("GIDE=%d\n",    gide.enabled ? 1 : 0);
  f.printf("TURBO=%d\n",   turbo_mode ? 1 : 0);
  f.printf("PRINTER=%d\n", printer_enabled ? 1 : 0);
  f.printf("M052=%d\n",    m052.enabled ? 1 : 0);
  if (d004.disk_inserted[0] && d004.disk_path[0].length() > 0) {
    f.printf("DISKA=%s\n", d004.disk_path[0].c_str());
  }

  String  slot_rom[6];
  uint8_t slot_ctrl[6] = { 0 };

  // Alle 6 Schächte (08..1C) komplett sichern (RAM + ROM + Steuerbyte)
  for (int i = 0; i < 6; i++) {
    if (user_slots[i].id_byte != 0xFF) {
      f.printf("SLOT%d_CTRL=%02X\n", i, user_slots[i].ctrl);
      if (user_slots[i].id_byte != 0xEE && user_slots[i].id_byte != 0xFD) {
        f.printf("SLOT%d_ID=%02X\n", i, user_slots[i].id_byte);
        if (!user_slots[i].is_ram && user_slot_paths[i].length() > 0) {
          f.printf("SLOT%d_ROM=%s\n", i, user_slot_paths[i].c_str());
        }
      }
    }
  }
  f.close();

  return true;
}


void loadKC85Config() {
  if (!sd_ready || !SD.exists("/KC85/CONFIG.INI")) return;

  File f = SD.open("/KC85/CONFIG.INI", FILE_READ);
  if (!f) return;

  bool want_basic   = true;
  bool want_ram8    = false;
  bool want_floppy  = false;
  bool want_gide    = false;
  bool want_printer = false;
  bool want_m052    = false;
  String disk_a     = "";
  String  slot_rom[6];
  uint8_t slot_ctrl[6] = { 0 };

  while (f.available()) {
    String line = f.readStringUntil('\n');
    line.trim();
    if (line.length() == 0 || line.startsWith("#") || line.startsWith(";")) continue;

    int eq = line.indexOf('=');
    if (eq <= 0) continue;
    String key = line.substring(0, eq);
    String val = line.substring(eq + 1);
    key.trim();
    val.trim();

    if      (key == "BASIC")   want_basic    = (val.toInt() != 0);
    else if (key == "RAM8")    want_ram8     = (val.toInt() != 0);
    else if (key == "SOUND")   sound_enabled = (val.toInt() != 0);
    else if (key == "FLOPPY")  want_floppy   = (val.toInt() != 0);
    else if (key == "GIDE")    want_gide     = (val.toInt() != 0);
    else if (key == "TURBO")   turbo_mode    = (val.toInt() != 0);
    else if (key == "PRINTER") want_printer  = (val.toInt() != 0);
    else if (key == "M052")    want_m052     = (val.toInt() != 0);
    else if (key == "DISKA")   disk_a        = val;
    else if (key.startsWith("SLOT") && key.endsWith("_ID")) {
      int s = key.substring(4, 5).toInt();
      uint8_t id = (uint8_t)strtol(val.c_str(), nullptr, 16);
      if (s >= 0 && s < 6 && (id == 0xF4 || id == 0xF6 || id == 0x79)) {
        user_slots[s].id_byte = id;
        user_slots[s].size    = (id == 0xF4) ? 0x4000 : ((id == 0xF6) ? 0x10000 : 0x40000);
        user_slots[s].ctrl    = 0x00;
        user_slots[s].is_ram  = true;
        memset(user_slots[s].data, 0xE5, 0x40000);
      }
    } else if (key.startsWith("SLOT") && key.endsWith("_ROM")) {
      int s = key.substring(4, 5).toInt();
      if (s >= 0 && s < 6) slot_rom[s] = val;
    } else if (key.startsWith("SLOT") && key.endsWith("_CTRL")) {
      int s = key.substring(4, 5).toInt();
      if (s >= 0 && s < 6) slot_ctrl[s] = (uint8_t)strtol(val.c_str(), nullptr, 16);
    }
  }
  f.close();

  // Hardware-Zustände sauber anwenden
  if (want_basic) pio_a |= 0x80;
  else            pio_a &= ~0x80;
  ram8_ctrl = want_ram8 ? 0x03 : 0x00;

  if (disk_a.length() > 0 && SD.exists(disk_a.c_str())) {
    d004.mountDisk(0, disk_a.c_str());
  }
  if (want_floppy) {
    d004.enabled = (d004.rom_boot != nullptr);
    d004.reset();
  } else {
    d004.enabled     = false;
    d004.cpu_running = false;
  }

  setGIDEEnabled(want_gide);
  setM052Enabled(want_m052);

  if (want_printer) {
    int free_slot = -1;
    for (int s = 2; s < 6; s++) if (isSlotFree(s)) {
        free_slot = s;
        break;
      }
    if (free_slot < 0) for (int s = 0; s < 2; s++) if (isSlotFree(s)) {
          free_slot = s;
          break;
        }
    if (free_slot >= 0) {
      user_slots[free_slot].id_byte = 0xEE;
      user_slots[free_slot].size    = 0;
      user_slots[free_slot].ctrl    = 0x00;
      user_slots[free_slot].is_ram  = false;
      printer_enabled               = true;
      if (kc_irm) memcpy(kc_irm + 0x3A00, m003_v24_driver, sizeof(m003_v24_driver));
      if (kc_ram) memcpy(kc_ram + 0xBA00, m003_v24_driver, sizeof(m003_v24_driver));
    }
  }
  // Gespeicherte ROM-Module laden & alle Modul-Steuerbytes (SWITCH) aktivieren
  for (int i = 0; i < 6; i++) {
    if (slot_rom[i].length() > 0 && SD.exists(slot_rom[i].c_str())) {
      insertROMModule(slot_rom[i].c_str(), i, false);
    }
    if (user_slots[i].id_byte != 0xFF && slot_ctrl[i] != 0x00) {
      user_slots[i].ctrl = slot_ctrl[i];
      if (kc_irm) kc_irm[0x3800 + user_slots[i].slot_addr] = slot_ctrl[i];
      if (user_slots[i].is_ram && (slot_ctrl[i] & 0x01) && ((slot_ctrl[i] & 0xC0) == 0xC0 || slot_ctrl[i] == 0x3F)) {
        c000_ram_mode = true;
      }
    }
  }
}

void openKC85SystemMenu() {
  kc_tone0.enable(false);
  kc_tone1.enable(false);

  int sel = 0;
  const int ITEM_COUNT = 13; // 0..5: Schächte (08, 0C, 10, 14, 18, 1C) | 6..11: Hardware
  auto kb = PS2Controller.keyboard();
  bool done = false;
  bool needs_redraw = true;

  auto drawSystemMenuFrame = [&]() {
    drawKC85MenuText(2, 2, "   KC 85/4 SYSTEM & HARDWARE        ", 6, 0);
    for (int i = 0; i < 21; i++) {
      drawKC85MenuText(2, 3 + i, "                                    ", 7, 5);
    }
    drawKC85MenuText(2, 21, " 1=16K 6=64K 2=256K L=ROM DEL=LEER  ", 7, 3);
    drawKC85MenuText(2, 22, " ENTER: Umschalten | W:Save Config  ", 0, 10);
    drawKC85MenuText(2, 23, " R: Warmstart - Shift+R:Kaltstart   ", 0, 10);
    drawKC85MenuText(2, 24, " HOCH/RUNTER | ESC/F10: ZURUECK     ", 0, 10);
  };

  drawSystemMenuFrame();

  while (!done) {
    if (needs_redraw) {
      needs_redraw = false;

      for (int i = 0; i < ITEM_COUNT; i++) {
        char line[38];
        if (i < 6) {
          // Alle 6 Steckplätze: 08 (0), 0C (1), 10 (2), 14 (3), 18 (4), 1C (5)
          const char* typ = "LEER";
          if (user_slots[i].id_byte == 0xFF) {
            if (i == 0) typ = (pio_a & 0x80) ? "BASIC-ROM (AKTIV)" : "LEER (BASIC-ROM)";
            if (i == 1) typ = (ram8_ctrl & 0x01) ? "64K RAM8 (AKTIV)" : "LEER (64K RAM8)";
          } else if (user_slots[i].id_byte == 0xEE) typ = "M003 V24 (DRUCKER)";
          else if (user_slots[i].id_byte == 0xFB)   typ = "8K ROM-MODUL";
          else if (user_slots[i].id_byte == 0xF8)   typ = "16K ROM-MODUL";
          else if (user_slots[i].id_byte == 0x73)   typ = "256K ROM (M048)";
          else if (user_slots[i].id_byte == 0xF4)   typ = "16K RAM (M022)";
          else if (user_slots[i].id_byte == 0xF6)   typ = "64K RAM (M011)";
          else if (user_slots[i].id_byte == 0x77)   typ = "64K SEG-RAM";
          else if (user_slots[i].id_byte == 0x78)   typ = "128K RAM (M036)";
          else if (user_slots[i].id_byte == 0x79)   typ = "256K RAM (M032)";
          else if (user_slots[i].id_byte == 0x01)   typ = "AUTOSTART (M033)";
          else if (user_slots[i].id_byte == 0xF9)   typ = "GIDE-ROM (M064)";
          else if (user_slots[i].id_byte == 0xFD)   typ = "M052 USB";
          else if (user_slots[i].size > 0)          typ = "ROM-MODUL";

          snprintf(line, sizeof(line), " %c SCHACHT %02X: %-20s ",
                   (i == sel ? '>' : ' '), user_slots[i].slot_addr, typ);
        } else if (i == 6) {
          snprintf(line, sizeof(line), " %c SOUND:      %-20s ",
                   (i == sel ? '>' : ' '), sound_enabled ? "EIN (GPIO 25)" : "AUS (STUMM)");
        } else if (i == 7) {
          snprintf(line, sizeof(line), " %c FLOPPY:     %-20s ",
                   (i == sel ? '>' : ' '), d004.enabled ? "EIN" : "AUS");
        } else if (i == 8) {
          snprintf(line, sizeof(line), " %c GIDE-HD:    %-20s ",
                   (i == sel ? '>' : ' '), gide.enabled ? "EIN" : "AUS");
        } else if (i == 9) {
          snprintf(line, sizeof(line), " %c TAKT:       %-20s ",
                   (i == sel ? '>' : ' '), turbo_mode ? "4.00 MHz (TURBO)" : "1.77 MHz (ORIG.)");
        } else if (i == 10) {
          String dname = (d004.disk_inserted[0] && d004.disk_path[0].length() > 6)
                         ? d004.disk_path[0].substring(6) : "(LEER)";
          snprintf(line, sizeof(line), " %c DISK A:     %-20s ",
                   (i == sel ? '>' : ' '), dname.c_str());
        } else if (i == 11) {
          char prn_txt[22];
          if (printer_enabled) {
            uint8_t pslot = 0;
            for (int s = 0; s < 6; s++) {
              if (user_slots[s].id_byte == 0xEE) {
                pslot = user_slots[s].slot_addr;
                break;
              }
            }
            if (pslot) snprintf(prn_txt, sizeof(prn_txt), "M003 EIN (S:%02X)", pslot);
            else       snprintf(prn_txt, sizeof(prn_txt), "M003 EIN (SD+USB)");
          } else {
            snprintf(prn_txt, sizeof(prn_txt), "M003 V24 (AUS)");
          }
          snprintf(line, sizeof(line), " %c DRUCKER:    %-20s ",
                   (i == sel ? '>' : ' '), prn_txt);

        } else if (i == 12) {
          char usb_txt[22];
          if (m052.enabled) {
            uint8_t uslot = 0;
            for (int s = 0; s < 6; s++) {
              if (user_slots[s].id_byte == 0xFD) {
                uslot = user_slots[s].slot_addr;
                break;
              }
            }
            if (uslot) snprintf(usb_txt, sizeof(usb_txt), "EIN (S:%02X)", uslot);
            else       snprintf(usb_txt, sizeof(usb_txt), "USB AUS");
          } else {
            snprintf(usb_txt, sizeof(usb_txt), "USB AUS");
          }
          snprintf(line, sizeof(line), " %c M052 USB:   %-20s ",
                   (i == sel ? '>' : ' '), usb_txt);
        }

        // Zeilen 3..8 für Schächte (08..1C), Zeile 9 frei, Zeilen 10..15 für Hardware-Optionen
        int row_y = (i < 6) ? (3 + i) : (4 + i);
        drawKC85MenuText(2, row_y, line, (i == sel) ? 0 : 7, (i == sel) ? 7 : 5);
      }
    }

    while (kb->virtualKeyAvailable()) {
      bool down;
      auto vk = kb->getNextVirtualKey(&down);
      if (!down) continue;

      if (vk == fabgl::VK_ESCAPE || vk == fabgl::VK_F10) {
        done = true;
      } else if (vk == fabgl::VK_UP && sel > 0) {
        sel--;
        needs_redraw = true;
      } else if (vk == fabgl::VK_DOWN && sel < ITEM_COUNT - 1) {
        sel++;
        needs_redraw = true;
      }
      // Modul-Bestückung für ALLE 6 Schächte (08, 0C, 10, 14, 18, 1C -> sel = 0..5)
      else if (sel < 6 && (vk == fabgl::VK_1 || vk == fabgl::VK_KP_1)) {
        if (user_slots[sel].id_byte == 0xEE) printer_enabled = false;
        if (sel == 5 && gide.enabled)        gide.enabled    = false;
        user_slots[sel].id_byte = 0xF4;
        user_slots[sel].size    = 0x4000;
        user_slots[sel].ctrl    = 0x00;
        user_slots[sel].is_ram  = true;
        memset(user_slots[sel].data, 0xE5, 0x40000);
        needs_redraw = true;
      } else if (sel < 6 && (vk == fabgl::VK_6 || vk == fabgl::VK_KP_6)) {
        if (user_slots[sel].id_byte == 0xEE) printer_enabled = false;
        if (sel == 5 && gide.enabled)        gide.enabled    = false;
        user_slots[sel].id_byte = 0xF6;
        user_slots[sel].size    = 0x10000;
        user_slots[sel].ctrl    = 0x00;
        user_slots[sel].is_ram  = true;
        memset(user_slots[sel].data, 0xE5, 0x40000);
        needs_redraw = true;
      } else if (sel < 6 && (vk == fabgl::VK_2 || vk == fabgl::VK_KP_2)) {
        if (user_slots[sel].id_byte == 0xEE) printer_enabled = false;
        if (sel == 5 && gide.enabled)        gide.enabled    = false;
        user_slots[sel].id_byte = 0x79;
        user_slots[sel].size    = 0x40000;
        user_slots[sel].ctrl    = 0x00;
        user_slots[sel].is_ram  = true;
        memset(user_slots[sel].data, 0xE5, 0x40000);
        needs_redraw = true;
      } else if (sel < 6 && (vk == fabgl::VK_L || vk == fabgl::VK_l)) {
        selectROMForSlot(sel);
        drawSystemMenuFrame();
        needs_redraw = true;
      } else if (sel < 6 && (vk == fabgl::VK_DELETE || vk == fabgl::VK_BACKSPACE)) {
        if (user_slots[sel].id_byte == 0xEE) printer_enabled = false;
        if (sel == 5 && gide.enabled)        gide.enabled    = false;
        if (sel == 0 && user_slots[0].id_byte == 0xFF) pio_a &= ~0x80; // Internes BASIC ausschalten
        if (sel == 1 && user_slots[1].id_byte == 0xFF) ram8_ctrl = 0x00; // Internes RAM8 ausschalten
        user_slots[sel].id_byte = 0xFF;
        user_slots[sel].size    = 0;
        user_slots[sel].ctrl    = 0x00;
        user_slots[sel].is_ram  = false;
        memset(user_slots[sel].data, 0xFF, 0x40000);
        needs_redraw = true;
      }
      // Umschalten per ENTER oder SPACE
      else if (vk == fabgl::VK_RETURN || vk == fabgl::VK_KP_ENTER || vk == fabgl::VK_SPACE) {
        if (sel == 0 && user_slots[0].id_byte == 0xFF) {
          pio_a ^= 0x80;
          needs_redraw = true;
        } else if (sel == 1 && user_slots[1].id_byte == 0xFF) {
          ram8_ctrl = (ram8_ctrl & 0x01) ? 0x00 : 0x03;
          needs_redraw = true;
        } else if (sel == 6) {
          sound_enabled = !sound_enabled;
          if (!sound_enabled) {
            kc_tone0.enable(false);
            kc_tone1.enable(false);
          }
          needs_redraw = true;
        } else if (sel == 7) {
          if (d004.enabled) {
            d004.flushSector();
            d004.enabled     = false;
            d004.cpu_running = false;
            d004.ctrl_byte   = 0x00;
            d004.latch_f4    = 0x00;
          } else {
            d004.enabled = (d004.rom_boot != nullptr);
            d004.reset();
          }
          needs_redraw = true;
        } else if (sel == 8) {
          if (!gide.enabled) {
            drawKC85MenuText(2, 22, " BITTE WARTEN: GIDE EINBINDEN..     ", 7, 2);
          }
          setGIDEEnabled(!gide.enabled);
          drawKC85MenuText(2, 22, " ENTER: Umschalten | W:Save Config  ", 0, 10);
          needs_redraw = true;
        } else if (sel == 9) {
          turbo_mode = !turbo_mode;
          needs_redraw = true;
        } else if (sel == 10) {
          selectD004DiskImage();
          drawSystemMenuFrame();
          needs_redraw = true;
        } else if (sel == 11) {
          printer_enabled = !printer_enabled;
          if (printer_enabled) {
            int free_slot = -1;
            // 1. Zuerst freie Aufsatz-Schächte 10..1C (Index 2..5) suchen
            for (int s = 2; s < 6; s++) {
              if (isSlotFree(s)) {
                free_slot = s;
                break;
              }
            }
            // 2. Schacht 08 (0) oder 0C (1) nur nehmen, wenn dort weder Modul noch BASIC/RAM8 aktiv ist!
            if (free_slot < 0) {
              for (int s = 0; s < 2; s++) {
                if (isSlotFree(s)) {
                  free_slot = s;
                  break;
                }
              }
            }

            if (free_slot >= 0) {
              user_slots[free_slot].id_byte = 0xEE;
              user_slots[free_slot].size    = 0;
              user_slots[free_slot].ctrl    = 0x00;
              user_slots[free_slot].is_ram  = false;
              if (kc_irm) memcpy(kc_irm + 0x3A00, m003_v24_driver, sizeof(m003_v24_driver));
              if (kc_ram) memcpy(kc_ram + 0xBA00, m003_v24_driver, sizeof(m003_v24_driver));
            } else {
              printer_enabled = false;
              drawKC85MenuText(2, 22, " FEHLER: KEIN FREIER SCHACHT!       ", 7, 2);
              delay(1200);
              drawKC85MenuText(2, 22, " ENTER: Umschalten | W:Save Config  ", 0, 10);
            }
          } else {
            for (int s = 0; s < 6; s++) {
              if (user_slots[s].id_byte == 0xEE) {
                user_slots[s].id_byte = 0xFF;
                user_slots[s].ctrl    = 0x00;
              }
            }
          }
          needs_redraw = true;
        } else if (sel == 12) {
          if (!m052.enabled) {
            setM052Enabled(true);
            if (!m052.enabled) {
              drawKC85MenuText(2, 22, " FEHLER: M052.ROM / KEIN FREI SLOT! ", 7, 2);
              delay(1200);
              drawKC85MenuText(2, 22, " ENTER: Umschalten | W:Save Config  ", 0, 10);
            }
          } else {
            setM052Enabled(false);
          }
          needs_redraw = true;
        }
      }
      // Warmstart (R) oder Kaltstart (SHIFT+R)
      else if (vk == fabgl::VK_r || vk == fabgl::VK_R) {
        if (kb->isVKDown(fabgl::VK_LSHIFT) || kb->isVKDown(fabgl::VK_RSHIFT)) {
          memset(kc_ram, 0, 65536);
          memset(kc_irm, 0, 65536);
          for (int i = 0; i < 6; i++) user_slots[i].ctrl = 0x00;
          clearAllUserSlots();
          printer_enabled = false;
          gide.enabled    = false;
          ram8_ctrl       = 0x00;
          z80pio_init(&pio);
          pio.port[Z80PIO_PORT_A].output = 0x05;
          z80ctc_init(&ctc);
          ctc2_irq_enabled = true;
          for (int vec = 0x0000; vec <= 0x0038; vec += 8) * (kc_ram + vec) = 0xC9;
          *(kc_ram + 0x0028) = 0xC3;
          *(kc_ram + 0x0029) = 0x03;
          *(kc_ram + 0x002A) = 0xF0;
        }
        c000_ram_mode = false;
        c000_in_caos  = false;
        pio_a = 0x05;
        io86  = 0x80;
        cpu.reset();
        cpu.setPC(0xE000);
        done = true;
      } else if (vk == fabgl::VK_W || vk == fabgl::VK_w) {
        if (saveKC85Config()) {
          drawKC85MenuText(2, 22, " CONFIG.INI GESPEICHERT!            ", 7, 4);
        } else {
          drawKC85MenuText(2, 22, " FEHLER BEIM SPEICHERN!             ", 7, 2);
        }
        delay(1000);
        drawKC85MenuText(2, 22, " ENTER: Umschalten | W:Save Config  ", 0, 10);
        needs_redraw = true;
      }
    }
    delay(15);
  }
  renderKC85Screen();
}


void openKC85SDMenu() {
  kc_tone0.enable(false);
  kc_tone1.enable(false);

  int sel    = 0;
  int scroll = 0;
  const int VISIBLE_ROWS = 18; // Zeilen 4..21
  auto kb = PS2Controller.keyboard();
  bool done = false;
  bool needs_redraw = true;
  String statusMsg = " ENTER:LADEN | S:SSS | T:TXT-EXPORT ";

  // 1. Menürahmen + Wartehinweis SOFORT zeichnen, bevor die SD-Karte gelesen wird
  drawKC85MenuText(2, 2, "   KC 85/4 SD-KARTE (/KC85)         ", 6, 0);
  drawKC85MenuText(2, 3, " HOCH/RUNTER | BILD-AUF/AB | ESC    ", 0, 10);
  for (int i = 0; i < VISIBLE_ROWS; i++) {
    drawKC85MenuText(2, 4 + i, "                                    ", 7, 5);
  }
  drawKC85MenuText(2, 22, "                                    ", 7, 5);
  drawKC85MenuText(2, 23, "                                    ", 7, 5);
  drawKC85MenuText(2, 24, " BITTE WARTEN: LESE SD-KARTE...     ", 7, 2);

  // 2. Jetzt erst das Verzeichnis von der SD-Karte einlesen
  std::vector<String> files;
  loadKC85FileList(files);

  while (!done) {
    if (needs_redraw) {
      needs_redraw = false;

      if (files.empty()) {
        drawKC85MenuText(2, 6, "  KEINE DATEIEN IN /KC85 GEFUNDEN!  ", 7, 2);
      } else {
        for (int i = 0; i < VISIBLE_ROWS; i++) {
          int idx = scroll + i;
          char line[38];
          if (idx < (int)files.size()) {
            String disp = files[idx];
            if (disp.startsWith("/KC85/")) disp = disp.substring(6);
            snprintf(line, sizeof(line), " %c %-32.32s ", (idx == sel ? '>' : ' '), disp.c_str());
          } else {
            snprintf(line, sizeof(line), "                                    ");
          }
          drawKC85MenuText(2, 4 + i, line, (idx == sel) ? 0 : 7, (idx == sel) ? 7 : 5);
        }
      }

      // Positionsanzeige + Statuszeile
      char posLine[38];
      if (!files.empty()) {
        snprintf(posLine, sizeof(posLine), " DATEI %03d/%03d                      ", sel + 1, (int)files.size());
      } else {
        snprintf(posLine, sizeof(posLine), " DATEI 000/000                      ");
      }
      drawKC85MenuText(2, 23, posLine, 6, 5);

      char stLine[38];
      snprintf(stLine, sizeof(stLine), "%-36.36s", statusMsg.c_str());
      drawKC85MenuText(2, 24, stLine, 0, 10);
    }

    while (kb->virtualKeyAvailable()) {
      bool down;
      auto vk = kb->getNextVirtualKey(&down);
      if (!down) continue;

      if (vk == fabgl::VK_ESCAPE || vk == fabgl::VK_F12) {
        done = true;
      } else if (vk == fabgl::VK_UP && sel > 0) {
        sel--;
        if (sel < scroll) scroll = sel;
        needs_redraw = true;
      } else if (vk == fabgl::VK_DOWN && sel < (int)files.size() - 1) {
        sel++;
        if (sel >= scroll + VISIBLE_ROWS) scroll = sel - VISIBLE_ROWS + 1;
        needs_redraw = true;
      } else if (vk == fabgl::VK_PAGEUP && !files.empty()) {
        sel -= VISIBLE_ROWS;
        if (sel < 0) sel = 0;
        scroll -= VISIBLE_ROWS;
        if (scroll < 0) scroll = 0;
        if (sel < scroll) scroll = sel;
        needs_redraw = true;
      } else if (vk == fabgl::VK_PAGEDOWN && !files.empty()) {
        sel += VISIBLE_ROWS;
        if (sel >= (int)files.size()) sel = (int)files.size() - 1;
        scroll += VISIBLE_ROWS;
        int max_scroll = (int)files.size() - VISIBLE_ROWS;
        if (max_scroll < 0) max_scroll = 0;
        if (scroll > max_scroll) scroll = max_scroll;
        if (sel >= scroll + VISIBLE_ROWS) scroll = sel - VISIBLE_ROWS + 1;
        needs_redraw = true;
      } else if ((vk == fabgl::VK_RETURN || vk == fabgl::VK_KP_ENTER) && !files.empty()) {
        loadKC85File(files[sel]);
        done = true;
      } else if (vk == fabgl::VK_S || vk == fabgl::VK_s) {
        String inputName = "";
        bool typing = true;
        bool confirmed = false;

        while (typing) {
          char prompt[40];
          snprintf(prompt, sizeof(prompt), " NAME: %-12s.SSS (ENTER/ESC)  ", (inputName + "_").c_str());
          drawKC85MenuText(2, 24, prompt, 0, 7);

          while (kb->virtualKeyAvailable()) {
            bool kdown;
            auto kv = kb->getNextVirtualKey(&kdown);
            if (!kdown) continue;

            if (kv == fabgl::VK_ESCAPE) {
              typing = false;
            } else if (kv == fabgl::VK_RETURN || kv == fabgl::VK_KP_ENTER) {
              confirmed = (inputName.length() > 0);
              typing = false;
            } else if (kv == fabgl::VK_BACKSPACE && inputName.length() > 0) {
              inputName.remove(inputName.length() - 1);
            } else if (inputName.length() < 12) {
              int ascii = kb->virtualKeyToASCII(kv);
              char ch = (char)ascii;
              if (ch >= 'a' && ch <= 'z') ch -= 32;
              if ((ch >= 'A' && ch <= 'Z') || (ch >= '0' && ch <= '9') || ch == '_' || ch == '-') {
                inputName += ch;
              }
            }
          }
          delay(15);
        }

        if (confirmed) {
          drawKC85MenuText(2, 24, " BITTE WARTEN: SPEICHERE DATEI...   ", 7, 2);
          statusMsg = " " + saveSSS(inputName);
          files.clear();
          loadKC85FileList(files);
          if (sel >= (int)files.size()) sel = max(0, (int)files.size() - 1);
        } else {
          statusMsg = " SPEICHERN ABGEBROCHEN               ";
        }
        needs_redraw = true;
      } else if (vk == fabgl::VK_T || vk == fabgl::VK_t) {
        String inputName = "";
        bool typing = true;
        bool confirmed = false;

        while (typing) {
          char prompt[40];
          snprintf(prompt, sizeof(prompt), " TEXT: %-12s.TXT (ENTER/ESC)  ", (inputName + "_").c_str());
          drawKC85MenuText(2, 24, prompt, 0, 7);

          while (kb->virtualKeyAvailable()) {
            bool kdown;
            auto kv = kb->getNextVirtualKey(&kdown);
            if (!kdown) continue;

            if (kv == fabgl::VK_ESCAPE) {
              typing = false;
            } else if (kv == fabgl::VK_RETURN || kv == fabgl::VK_KP_ENTER) {
              confirmed = (inputName.length() > 0);
              typing = false;
            } else if (kv == fabgl::VK_BACKSPACE && inputName.length() > 0) {
              inputName.remove(inputName.length() - 1);
            } else if (inputName.length() < 12) {
              int ascii = kb->virtualKeyToASCII(kv);
              char ch = (char)ascii;
              if (ch >= 'a' && ch <= 'z') ch -= 32;
              if ((ch >= 'A' && ch <= 'Z') || (ch >= '0' && ch <= '9') || ch == '_' || ch == '-') {
                inputName += ch;
              }
            }
          }
          delay(15);
        }

        if (confirmed) {
          drawKC85MenuText(2, 24, " BITTE WARTEN: EXPORTIERE TEXT...   ", 7, 2);
          statusMsg = " " + exportKC85Text(inputName);
          files.clear();
          loadKC85FileList(files);
          if (sel >= (int)files.size()) sel = max(0, (int)files.size() - 1);
        } else {
          statusMsg = " EXPORT ABGEBROCHEN                  ";
        }
        needs_redraw = true;
      }
    }
    delay(15);
  }
  renderKC85Screen();
}


void openKC85HexMonitor() {
  kc_tone0.enable(false);
  kc_tone1.enable(false);

  static uint16_t base_addr = 0x0000;
  static bool view_d004 = false;
  if (!d004.enabled) view_d004 = false;

  int cursor_offset = 0; // 0..127 (16 Zeilen * 8 Bytes)
  bool edit_mode = false;
  int edit_nibble = 0;   // 0 = High-Nibble, 1 = Low-Nibble
  bool goto_mode = false;
  String gotoInput = "";

  auto kb = PS2Controller.keyboard();
  bool done = false;

  auto hexVal = [](char c) -> int {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    return -1;
  };

  auto memRead = [&](uint16_t a) -> uint8_t {
    if (view_d004 && d004.enabled && d004.ram) {
      return d004.ram[a];
    }
    return readByte(nullptr, a);
  };

  auto memWrite = [&](uint16_t a, uint8_t v) {
    if (view_d004 && d004.enabled && d004.ram) {
      d004.ram[a] = v;
      return;
    }
    writeByte(nullptr, a, v);
  };

  while (!done) {
    // 1. Kopfzeile (Zeile 3, 36 Zeichen)
    char header[38];
    if (view_d004 && d004.enabled) {
      snprintf(header, sizeof(header), " D004-MON | F4:%02X RUN:%d | D:KC85       ",
               d004.latch_f4, d004.cpu_running ? 1 : 0);
    } else {
      snprintf(header, sizeof(header), "KC85-MON | P:%02X 84:%02X 86:%02X | D:D004",
               pio_a, io84, io86);
    }
    drawKC85MenuText(2, 3, header, 6, 0);

    // 2. 16 Speicherzeilen à 8 Bytes (Zeilen 4..19, exakt 36 Zeichen: AAAA + 24 Hex + 8 ASCII)
    for (int row = 0; row < 16; row++) {
      uint16_t row_addr = base_addr + (row * 8);
      int cur_row = cursor_offset / 8;
      int cur_col = cursor_offset % 8;
      bool is_cur_row = (row == cur_row);

      char hex_part[26];
      char ascii_part[10];
      int pos = 0;

      for (int col = 0; col < 8; col++) {
        uint8_t val = memRead(row_addr + col);
        ascii_part[col] = (val >= 0x20 && val <= 0x7E) ? (char)val : '.';

        if (is_cur_row && col == cur_col) {
          char mark = edit_mode ? '*' : '>';
          pos += snprintf(hex_part + pos, sizeof(hex_part) - pos, "%c%02X", mark, val);
        } else {
          pos += snprintf(hex_part + pos, sizeof(hex_part) - pos, " %02X", val);
        }
      }
      ascii_part[8] = '\0';

      char line[38];
      snprintf(line, sizeof(line), "%04X%-24s%-8s", row_addr, hex_part, ascii_part);
      drawKC85MenuText(2, 4 + row, line, is_cur_row ? 0 : 7, is_cur_row ? 7 : 2);
    }

    // 3. Z80 CPU-Register live anzeigen (KC85/4 oder D004-CPU, Zeilen 20 & 21, je 36 Zeichen)
    fabgl::Z80& active_cpu = (view_d004 && d004.enabled) ? d004.cpu : cpu;
    char reg1[38];
    char reg2[38];
    snprintf(reg1, sizeof(reg1), " PC:%04X SP:%04X AF:%04X BC:%04X    ",
             active_cpu.getPC(),
             active_cpu.readRegWord(Z80_SP),
             active_cpu.readRegWord(Z80_AF),
             active_cpu.readRegWord(Z80_BC));
    snprintf(reg2, sizeof(reg2), " DE:%04X HL:%04X IX:%04X IY:%04X    ",
             active_cpu.readRegWord(Z80_DE),
             active_cpu.readRegWord(Z80_HL),
             active_cpu.readRegWord(Z80_IX),
             active_cpu.readRegWord(Z80_IY));
    drawKC85MenuText(2, 20, reg1, 4, 10);
    drawKC85MenuText(2, 21, reg2, 4, 10);

    // 4. Info- & Eingabezeilen (Zeilen 22..23)
    uint16_t cur_addr = base_addr + cursor_offset;
    uint8_t cur_val = memRead(cur_addr);

    if (goto_mode) {
      char prompt[38];
      snprintf(prompt, sizeof(prompt), " GOTO HEX: %-4s_ (ENTER / ESC)     ", gotoInput.c_str());
      drawKC85MenuText(2, 22, prompt, 0, 7);
      drawKC85MenuText(2, 23, "                                    ", 7, 1);
    } else if (edit_mode) {
      char info[38];
      snprintf(info, sizeof(info), " EDIT %04X (Nibble %d/2): 0-9 / A-F  ", cur_addr, edit_nibble + 1);
      drawKC85MenuText(2, 22, info, 0, 7);
      drawKC85MenuText(2, 23, " PFEILE: Bewegen | ESC/E: Edit Ende ", 7, 1);
    } else {
      char info[38];
      snprintf(info, sizeof(info), " ADR:%04X HEX:%02X DEZ:%-3d | G:Goto   ", cur_addr, cur_val, cur_val);
      drawKC85MenuText(2, 22, info, 6, 0);
      drawKC85MenuText(2, 23, " E:Edit | D:KC/D004 | F9/ESC:Zurueck", 7, 0);
    }

    // Fußzeile (Zeile 24)
    drawKC85MenuText(2, 24, " F9 / ESC: ZURUECK ZUM KC85         ", 0, 3);

    // 5. Tastatur abfragen
    while (kb->virtualKeyAvailable()) {
      bool down;
      auto vk = kb->getNextVirtualKey(&down);
      if (!down) continue;

      if (goto_mode) {
        if (vk == fabgl::VK_ESCAPE) {
          goto_mode = false;
        } else if (vk == fabgl::VK_BACKSPACE && gotoInput.length() > 0) {
          gotoInput.remove(gotoInput.length() - 1);
        } else if ((vk == fabgl::VK_RETURN || vk == fabgl::VK_KP_ENTER) && gotoInput.length() > 0) {
          base_addr = (uint16_t)strtol(gotoInput.c_str(), nullptr, 16) & 0xFFF8;
          cursor_offset = 0;
          goto_mode = false;
        } else if (gotoInput.length() < 4) {
          int ascii = kb->virtualKeyToASCII(vk);
          if (ascii > 0 && hexVal((char)ascii) >= 0) {
            gotoInput += (char)toupper((char)ascii);
          }
        }
        continue;
      }

      if (vk == fabgl::VK_F9 || (vk == fabgl::VK_ESCAPE && !edit_mode)) {
        done = true;
      } else if (vk == fabgl::VK_ESCAPE && edit_mode) {
        edit_mode = false;
      } else if (vk == fabgl::VK_LEFT) {
        edit_nibble = 0;
        if (cursor_offset > 0) cursor_offset--;
        else base_addr -= 8;
      } else if (vk == fabgl::VK_RIGHT) {
        edit_nibble = 0;
        if (cursor_offset < 127) cursor_offset++;
        else base_addr += 8;
      } else if (vk == fabgl::VK_UP) {
        edit_nibble = 0;
        if (cursor_offset >= 8) cursor_offset -= 8;
        else base_addr -= 8;
      } else if (vk == fabgl::VK_DOWN) {
        edit_nibble = 0;
        if (cursor_offset < 120) cursor_offset += 8;
        else base_addr += 8;
      } else if (vk == fabgl::VK_PAGEUP) {
        edit_nibble = 0;
        base_addr -= 128;
      } else if (vk == fabgl::VK_PAGEDOWN) {
        edit_nibble = 0;
        base_addr += 128;
      } else {
        int ascii = kb->virtualKeyToASCII(vk);


        if (!edit_mode && (ascii == 'g' || ascii == 'G')) {
          goto_mode = true;
          gotoInput = "";
        } else if (ascii == 'e' || ascii == 'E') {
          edit_mode = !edit_mode;
          edit_nibble = 0;

        } else if (!edit_mode && (ascii == 'd' || ascii == 'D')) {
          if (d004.enabled) {
            view_d004 = !view_d004;
            edit_nibble = 0;
          }
        } else if (edit_mode && ascii > 0 && hexVal((char)ascii) >= 0) {
          int hv = hexVal((char)ascii);
          uint16_t addr = base_addr + cursor_offset;
          uint8_t cur = memRead(addr);
          if (edit_nibble == 0) {
            cur = (hv << 4) | (cur & 0x0F);
            memWrite(addr, cur);
            edit_nibble = 1;
          } else {
            cur = (cur & 0xF0) | hv;
            memWrite(addr, cur);
            edit_nibble = 0;
            if (cursor_offset < 127) cursor_offset++;
            else base_addr += 8;
          }
        }
      }
    }

    delay(15);
  }

  renderKC85Screen();
}

// Hilfsfunktion: Berechnet für ein aktives Modul Basisadresse, Fenstergröße und Bank-Offset
inline bool resolveUserSlot(const KC85UserSlot & slot, uint16_t addr, uint32_t& phys_offset) {
  if (slot.id_byte == 0xFF || !(slot.ctrl & 0x01) || !slot.data) return false;

  uint16_t mod_base = 0;
  uint32_t win_size = 0x4000; // Standard: 16 KB Fenster
  uint32_t bank     = 0;

  switch (slot.id_byte) {
    /*case 0x01: // Autostart-ROM (z. B. M033 TYPESTAR: 2x 8K Blöcke, Layout AA0SxxxM)
      mod_base = (uint16_t)(slot.ctrl & 0xC0) << 8;
      win_size = 0x2000; // 8 KB Fenster
      bank = ((slot.ctrl >> 4) | (slot.ctrl >> 2)) & 0x01;
      break;*/

    case 0x01: // Autostart-ROM (M033 TYPESTAR: 2x 8 KB Bänke, Layout AA0SxxxM)
      mod_base = (uint16_t)(slot.ctrl & 0xC0) << 8;
      win_size = 0x2000; // 8 KB Fenster
      bank     = ((slot.ctrl >> 4) | (slot.ctrl >> 3)) & 0x01;
      break;

    case 0xFB: // 8K ROM (M012, M026, M027) -> Bits 7..5 = Basisadresse
      mod_base = (uint16_t)(slot.ctrl & 0xE0) << 8;
      win_size = 0x2000;
      break;

    case 0xF8: // 16K ROM (M028) -> Bits 7..6 = Basisadresse
    case 0xF4: // 16K RAM (M022) -> Bits 7..6 = Basisadresse
      mod_base = (uint16_t)(slot.ctrl & 0xC0) << 8;
      win_size = 0x4000;
      break;

    case 0xF9: // 32K GIDE-Modul-ROM (AAxxxPWM)
      mod_base = (uint16_t)(slot.ctrl & 0xC0) << 8;
      win_size = 0x2000;
      bank     = (slot.ctrl >> 3) & 0x03;
      phys_offset = (bank * 0x2000UL) + ((uint32_t)addr - (uint32_t)mod_base);
      return (addr >= mod_base && addr < (uint32_t)mod_base + win_size && phys_offset < slot.size);
      break;

    case 0xFD:
      mod_base = (uint16_t)(slot.ctrl & 0xC0) << 8;
      win_size = 0x2000;
      bank     = (slot.ctrl >> 3) & 0x03;
      phys_offset = (bank * 0x2000UL) + ((uint32_t)addr - (uint32_t)mod_base);
      return (addr >= mod_base && addr < (uint32_t)mod_base + win_size && phys_offset < slot.size);
      break;

    case 0xF6: // 64K RAM (M011): Bits 7..6 = Bank (0..3), 0x3F blendet Bank 2 auf C000..FFFF ein
      bank = (slot.ctrl >> 6) & 0x03;
      if (slot.ctrl == 0x7F || slot.ctrl == 0xBF || slot.ctrl == 0xFF) {
        mod_base = 0x4000;
      } else if (slot.ctrl == 0x3F) {
        mod_base = 0xC000;
        bank     = 2;
      } else {
        mod_base = (uint16_t)((slot.ctrl >> 4) & 0x03) << 14;
      }
      break;


    case 0x77: // 64K segmented RAM (M032.1) -> Bit 7 = 4000h/8000h, Bits 3..2 = Bank (0..3)
      mod_base = (slot.ctrl & 0x80) ? 0x8000 : 0x4000;
      bank     = (slot.ctrl >> 2) & 0x03;
      break;

    case 0x78: // 128K segmented RAM (M036) -> Bit 7 = 4000h/8000h, Bits 4..2 = Bank (0..7)
      mod_base = (slot.ctrl & 0x80) ? 0x8000 : 0x4000;
      bank     = (slot.ctrl >> 2) & 0x07;
      break;

    case 0x79: // 256K segmented RAM (M032) -> Bit 7 = 4000h/8000h, Bits 5..2 = Bank (0..15)
      mod_base = (slot.ctrl & 0x80) ? 0x8000 : 0x4000;
      bank     = (slot.ctrl >> 2) & 0x0F;
      break;

    case 0x73: // 256K segmented ROM (M048) -> Bits 7..6 = Basis, Bits 5..2 = Bank (0..15)
      mod_base = (uint16_t)(slot.ctrl & 0xC0) << 8;
      bank     = (slot.ctrl >> 2) & 0x0F;
      break;

    default:   // Fallback für sonstige 8K/16K Module
      win_size = (slot.size >= 0x4000) ? 0x4000 : 0x2000;
      mod_base = (win_size == 0x4000)
                 ? ((uint16_t)(slot.ctrl & 0xC0) << 8)
                 : ((uint16_t)(slot.ctrl & 0xE0) << 8);
      break;
  }

  uint32_t base32 = (uint32_t)mod_base;
  uint32_t end32  = base32 + win_size;
  if ((uint32_t)addr < base32 || (uint32_t)addr >= end32) return false;

  phys_offset = (bank * 0x4000UL) + ((uint32_t)addr - base32);
  if (phys_offset >= slot.size) return false;
  return true;
}


void KC85_reset() {
  cpu.setCallbacks(nullptr, readByte, writeByte, readWord, writeWord, readIO, writeIO);
  memset(kc_ram, 0, 65536);
  memset(kc_irm, 0, 65536);
  pio_a = 0x05; // CAOS E000 + IRM einblenden
  io86  = 0x80; // CAOS C000 einblenden
  io84 = 0x08; // Bit 3 = 1 -> Standard-Farbmodus (kein HIRES!)
  c000_ram_mode = false;
  c000_in_caos = false;
  z80pio_init(&pio);
  pio.port[Z80PIO_PORT_A].output = 0x05; // Synchron mit pio_a halten
  z80ctc_init(&ctc);
  ctc2_irq_enabled = true;
  for (int vec = 0x0000; vec <= 0x0038; vec += 8) {
    *(kc_ram + vec) = 0xC9; // RET
  }
  // RST 28H (0x0028) ist der offizielle CAOS-Systemaufruf (PV1 -> 0xF003)
  *(kc_ram + 0x0028) = 0xC3;
  *(kc_ram + 0x0029) = 0x03;
  *(kc_ram + 0x002A) = 0xF0;
  clearAllUserSlots();
  cpu.reset();
  cpu.setPC(0xE000);
}

void setGIDEEnabled(bool enable) {
  if (enable) {
    if (gide.begin(sd_ready, "/KC85/HD0.IMG", "/KC85/HD0.IMG")) {
      if (sd_ready && SD.exists("/KC85/ROMS/GIDE.ROM")) {
        insertROMModule("/KC85/ROMS/GIDE.ROM", 5, false); // Index 5 = Schacht 0x1C!
      }
    } else {
      gide.enabled = false;
    }
  } else {
    gide.enabled = false;
    if (user_slots[5].id_byte == 0xF9) {
      user_slots[5].id_byte = 0xFF;
      user_slots[5].size    = 0;
      user_slots[5].ctrl    = 0x00;
      user_slots[5].is_ram  = false;
      if (kc_irm) kc_irm[0x3800 + user_slots[5].slot_addr] = 0x00;
    }
  }
}

void selectD004DiskImage() {
  if (!sd_ready) return;

  drawKC85MenuText(2, 2, "   D004 DISKETTE AUSWAEHLEN         ", 6, 0);
  for (int i = 0; i < 21; i++) {
    drawKC85MenuText(2, 3 + i, "                                    ", 7, 4);
  }
  drawKC85MenuText(2, 24, " LESE VERZEICHNIS /KC85 ...         ", 0, 6);

  std::vector<String> disks;
  File dir = SD.open("/KC85");
  if (dir && dir.isDirectory()) {
    File entry;
    while ((entry = dir.openNextFile())) {
      if (!entry.isDirectory()) {
        String name = String(entry.name());
        int slash = name.lastIndexOf('/');
        if (slash >= 0) name = name.substring(slash + 1);
        String lower = name;
        lower.toLowerCase();
        if (!name.startsWith(".") && !lower.startsWith("hd") &&
            (lower.endsWith(".img") || lower.endsWith(".dsk"))) {
          disks.push_back("/KC85/" + name);
        }
      }
      entry.close();
    }
    dir.close();
  }

  std::sort(disks.begin(), disks.end(), [](const String & a, const String & b) {
    return strcasecmp(a.c_str(), b.c_str()) < 0;
  });

  drawKC85MenuText(2, 24, " ENTER: EINLEGEN | ESC: ZURUECK     ", 6, 0);

  int sel = 0;
  int scroll = 0;
  auto kb = PS2Controller.keyboard();
  bool done = false;

  while (!done) {
    for (int i = 0; i < 19; i++) {
      int idx = scroll + i;
      char line[38];
      memset(line, ' ', 37);
      line[36] = 0;
      if (disks.empty()) {
        if (i == 0) snprintf(line, sizeof(line), " Keine .IMG/.DSK in /KC85 gefunden! ");
      } else if (idx < (int)disks.size()) {
        String disp = disks[idx].substring(6); // "/KC85/" abschneiden
        snprintf(line, sizeof(line), " %c %-32s ", (idx == sel ? '>' : ' '), disp.c_str());
      }
      bool active = (idx == sel && !disks.empty());
      drawKC85MenuText(2, 4 + i, line, active ? 0 : 7, active ? 7 : 4);
    }

    while (kb->virtualKeyAvailable()) {
      bool down;
      auto vk = kb->getNextVirtualKey(&down);
      if (!down) continue;
      if (vk == fabgl::VK_ESCAPE) {
        done = true;
      } else if (vk == fabgl::VK_UP && sel > 0) {
        sel--;
        if (sel < scroll) scroll = sel;
      } else if (vk == fabgl::VK_DOWN && sel + 1 < (int)disks.size()) {
        sel++;
        if (sel >= scroll + 19) scroll = sel - 18;
      } else if ((vk == fabgl::VK_RETURN || vk == fabgl::VK_KP_ENTER) && !disks.empty()) {
        drawKC85MenuText(2, 24, " BITTE WARTEN: DISK WIRD GELADEN... ", 0, 6);
        bool ok = d004.mountDisk(0, disks[sel].c_str());
        if (!ok) {
          drawKC85MenuText(2, 24, " FEHLER: FORMAT NICHT ERKANNT!      ", 7, 2);
          delay(1200);
        }
        done = true;
      }
    }
    delay(15);
  }
}

//########################################################## App-Starter laden #####################################################################################################
void zurueckZumStarter() {

  //  otadata-Partition suchen
  const esp_partition_t *find_partition = esp_partition_find_first(
      ESP_PARTITION_TYPE_DATA, ESP_PARTITION_SUBTYPE_DATA_OTA, NULL);
  if (find_partition != NULL) {
    esp_partition_erase_range(find_partition, 0, find_partition->size);
  }
  // Hardware-Neustart
  delay(500);
  esp_restart();
}


void setup() {
  Serial.begin(57600);

  // 1. PSRAM für KC-Speicher und ROMs reservieren (ps_calloc nullt bereits!)
  kc_ram     = (uint8_t*)ps_calloc(1, 65536);
  kc_irm     = (uint8_t*)ps_calloc(1, 65536);

  // 64 KB pro Modul-Schacht im PSRAM für M011 / 64K-RAM / 256K):
  for (int i = 0; i < 6; i++) {
    user_slots[i].data = (uint8_t*)ps_calloc(1, 0x40000); // 256 KB pro Schacht
  }
  kc_ram8 = (uint8_t*)ps_calloc(1, 0x10000);
  if (kc_ram8) {
    memset(kc_ram8, 0xE5, 0x10000);
  }
  memset(kc_ram, 0, 65536);
  memset(kc_irm, 0, 65536); // Beseitigt die senkrechten Streifen im unbeschriebenen PSRAM!

  // 2. SD-Karte auf Olimex-Pins starten & ROMs laden
  sdSPI.begin(SD_SCK_PIN, SD_MISO_PIN, SD_MOSI_PIN, SD_CS_PIN);
  if (SD.begin(SD_CS_PIN, sdSPI)) {
    sd_ready = true;
  }
  system_ready = true;

  // 3. PS/2 Tastatur & VGA16 initialisieren
  PS2Controller.begin(PS2Preset::KeyboardPort0);
  PS2Controller.keyboard() -> setLayout(&fabgl::GermanLayout);

  DisplayController.begin();
  DisplayController.setResolution(VGA_400x300_60Hz, 320, 256);

  DisplayController.moveScreen(16, 0);   //Korrektur, falls das Bild nicht mittig ist
  setupKCPalette();
  initKC85RenderLUT();

  // 2-Kanal-Tongenerator auf GPIO 25 starten
  SoundGenerator.attach(&kc_tone0);
  SoundGenerator.attach(&kc_tone1);
  kc_tone0.setVolume(70);
  kc_tone1.setVolume(70);
  kc_tone0.enable(false);
  kc_tone1.enable(false);
  SoundGenerator.play(true);

  if (d004.begin(sd_ready)) {
    d004.mountDisk(0, "/KC85/MICRODOS.IMG");
    d004.enabled     = false;
    d004.cpu_running = false;
    d004.ctrl_byte   = 0x00;
    d004.latch_f4    = 0x00;
  }

  setGIDEEnabled(false);
  KC85_reset();
  loadKC85Config(); // Lädt gespeicherte Konfiguration aus /KC85/CONFIG.INI!
}


void loop() {
  if (!system_ready) {
    delay(100);
    return;
  }

  auto kb = PS2Controller.keyboard();
  static bool enter_locked = false;

  // 1. PS/2-Tastatur & Funktionstasten abfragen
  while (kb->virtualKeyAvailable()) {
    bool down;
    auto vk = kb->getNextVirtualKey(&down);
    if (!down) continue;

    if (vk == fabgl::VK_F7) {                                       // Freier Heap live im OSD & Serial
      uint32_t free_heap = ESP.getFreeHeap();
      uint32_t max_block = ESP.getMaxAllocHeap();
      char heap_msg[40];
      snprintf(heap_msg, sizeof(heap_msg), "HEAP:%uK MAX:%uK", free_heap / 1024, max_block / 1024);
      showKC85OSD(heap_msg, 2500);
      Serial.printf("Heap frei: %u Bytes (%.1f KB) | Max. Block: %u Bytes | Min. frei: %u Bytes\n",
                    free_heap, free_heap / 1024.0f, max_block, ESP.getMinFreeHeap());
      continue;
    }

    if (vk == fabgl::VK_F8 || vk == fabgl::VK_PRINTSCREEN) {
      String snap = saveKC85Screenshot();
      showKC85OSD(("SCREENSHOT: " + snap).c_str());
      continue;
    }

    if (vk == fabgl::VK_F9) {
      openKC85HexMonitor();
      continue;
    }

    if (vk == fabgl::VK_F10) {
      openKC85SystemMenu();
      continue;
    }

    if (vk == fabgl::VK_F11) {            // Warmstart + Shift+F11 Kaltstart
      if (kb->isVKDown(fabgl::VK_LSHIFT) || kb->isVKDown(fabgl::VK_RSHIFT)) {
        memset(kc_ram, 0, 65536);
        memset(kc_irm, 0, 65536);
        for (int i = 0; i < 6; i++) user_slots[i].ctrl = 0x00;
        clearAllUserSlots();
        z80pio_init(&pio);
        pio.port[Z80PIO_PORT_A].output = 0x05;
        z80ctc_init(&ctc);
        ctc2_irq_enabled = true;
        for (int vec = 0x0000; vec <= 0x0038; vec += 8) * (kc_ram + vec) = 0xC9;
        *(kc_ram + 0x0028) = 0xC3;
        *(kc_ram + 0x0029) = 0x03;
        *(kc_ram + 0x002A) = 0xF0;
        printer_enabled = false;
        gide.enabled    = false;
        m052.enabled    = false;
        loadKC85Config(); // Lädt gespeicherte Konfiguration aus /KC85/CONFIG.INI!
      }
      c000_ram_mode = false;
      c000_in_caos  = false;
      pio_a = 0x05;
      io86  = 0x80;
      cpu.reset();
      cpu.setPC(0xE000);
      continue;
    }

    if (vk == fabgl::VK_F12) {            // Programm laden / Shift+F12 Starter
      if (kb->isVKDown(fabgl::VK_LSHIFT) || kb->isVKDown(fabgl::VK_RSHIFT)) {
        zurueckZumStarter();
      } else {
        openKC85SDMenu();
      }
      continue;
    }

    // CAPS LOCK (links neben A) schaltet dauerhaft zwischen GROSS und klein um
    if (vk == fabgl::VK_CAPSLOCK) {
      kc_shift_lock = !kc_shift_lock;
      showKC85OSD(kc_shift_lock ? "CAPS LOCK: AUS" : "CAPS LOCK: EIN");
      continue;
    }

    // Spiel-Steuertasten (Pfeile + Space) laufen exklusiv über die Echtzeit-Abfrage unten
    if (vk == fabgl::VK_LEFT || vk == fabgl::VK_RIGHT ||
        vk == fabgl::VK_UP   || vk == fabgl::VK_DOWN  ||
        vk == fabgl::VK_SPACE) {
      continue;
    }

    uint8_t kc_char = 0;
    if (vk == fabgl::VK_RETURN || vk == fabgl::VK_KP_ENTER) {
      if (enter_locked) continue;
      enter_locked = true;
      kc_char = 0x0D;
    }
    else if (vk == fabgl::VK_BACKSPACE) {
      kc_char = ((pio_a & 0x01) && !d004.enabled) ? 0x01 : 0x7F;
    }
    else if (vk == fabgl::VK_HOME)   kc_char = 0x10;
    else if (vk == fabgl::VK_DELETE) kc_char = 0x1F;
    else if (vk == fabgl::VK_INSERT) kc_char = 0x1A;
    else if (vk == fabgl::VK_ESCAPE) {
      if (kb->isVKDown(fabgl::VK_LSHIFT) || kb->isVKDown(fabgl::VK_RSHIFT)) {
        kc_char = 0x13; // Taste STOP
      } else {
        kc_char = 0x03; // BRK
      }
    }
    else if (vk == fabgl::VK_F1)     kc_char = 0xF1;
    else if (vk == fabgl::VK_F2)     kc_char = 0xF2;
    else if (vk == fabgl::VK_F3)     kc_char = 0xF3;
    else {
      int ascii = kb->virtualKeyToASCII(vk);
      if (ascii >= 0x20 && ascii <= 0x7E) {
        bool is_shift = (kb->isVKDown(fabgl::VK_LSHIFT) || kb->isVKDown(fabgl::VK_RSHIFT)) ^ !kc_shift_lock;
        kc_char = (uint8_t)ascii;
        if (kc_char >= 'a' && kc_char <= 'z' && !is_shift) kc_char -= 32;
        else if (kc_char >= 'A' && kc_char <= 'Z' && is_shift) kc_char += 32;
      }
    }

    if (kc_char != 0) {
      pushKC85Key(kc_char);
    }
  }

  // 2. Driftfreie 50-Hz-Taktung (1,77 MHz = 35.350 Zyklen pro 20-ms-Frame)
  static uint32_t last_us    = micros();
  static int      cycle_debt = 0;

  uint32_t now_us = micros();
  if ((uint32_t)(now_us - last_us) >= 20000) {
    last_us += 20000;
    if ((uint32_t)(now_us - last_us) > 60000) last_us = now_us;

    if (!kb->isVKDown(fabgl::VK_RETURN) && !kb->isVKDown(fabgl::VK_KP_ENTER)) {
      enter_locked = false;
    }

    int target_cycles = turbo_mode ? 90000 : 35350;
    int cycles        = cycle_debt;

    // --- ECHTZEIT-TASTATUR + CAOS AUTOREPEAT-ZÄHLER (0xB7E0) ---
    uint16_t cur_ix  = cpu.readRegWord(Z80_IX);
    uint16_t ix_base = (cur_ix == 0x0040 || cur_ix == 0x01F0) ? cur_ix : ((pio_a & 0x01) ? 0x01F0 : 0x0040);
    uint16_t key_st  = ix_base + 0x08;
    uint16_t key_ch  = ix_base + 0x0D;

    uint8_t held_game_key = 0;
    if      (kb->isVKDown(fabgl::VK_LEFT))  held_game_key = 0x08;
    else if (kb->isVKDown(fabgl::VK_RIGHT)) held_game_key = 0x09;
    else if (kb->isVKDown(fabgl::VK_DOWN))  held_game_key = 0x0A;
    else if (kb->isVKDown(fabgl::VK_UP))    held_game_key = 0x0B;
    else if (kb->isVKDown(fabgl::VK_SPACE)) held_game_key = 0x20;

    if (kb->isVKDown(fabgl::VK_LSHIFT) || kb->isVKDown(fabgl::VK_RSHIFT)) {
      kc_ram[key_st] |= 0x10;
    } else {
      kc_ram[key_st] &= ~0x10;
    }

    static uint8_t prev_held_key = 0;
    static uint8_t hold_ticks    = 0;
    if (kc_key_head != kc_key_tail) {
      static uint8_t key_hold_guard = 0;
      if ((kc_ram[key_st] & 0x01) == 0 || ++key_hold_guard >= 15) {
        uint8_t k = kc_key_buf[kc_key_tail];
        kc_key_tail = (kc_key_tail + 1) & 0x0F;

        kc_ram[key_ch] = k;
        kc_ram[key_st] |= 0x01;
        if (kc_irm) {
          kc_irm[0x37FD] = k;
          kc_irm[0x37F8] |= 0x01;
        }
        key_hold_guard = 0;
        prev_held_key  = 0;
        hold_ticks     = 0;
      }
    } else if (held_game_key != 0) {
      if (held_game_key != prev_held_key) {
        prev_held_key = held_game_key;
        hold_ticks    = 0;
        kc_ram[key_ch] = held_game_key;
        kc_ram[key_st] |= 0x01;
        if (kc_irm) {
          kc_irm[0x37FD] = held_game_key;
          kc_irm[0x37F8] |= 0x01;
        }
      } else {
        if (hold_ticks < 255) hold_ticks++;
        // Ab Frame 2 (40 ms) sofort flüssig wiederholen (ideal für Boulder Dash & Actionspiele)
        if (hold_ticks >= 15) {
          kc_ram[key_ch] = held_game_key;
          kc_ram[key_st] |= 0x01;
          if (kc_irm) {
            kc_irm[0x37FD] = held_game_key;
            kc_irm[0x37F8] |= 0x01;
          }
        }
      }
    } else {
      prev_held_key = 0;
      hold_ticks    = 0;
    }

    while (cycles < target_cycles) {
      if (tape_buf && tape_pos < tape_size && (cpu.getPC() == 0x0028 || cpu.getPC() == 0xF003)) {//if (tape_buf && tape_pos < tape_size && cpu.getPC() == 0x0028) {
        uint16_t sp     = cpu.readRegWord(Z80_SP);
        uint16_t ret_pc = *(kc_ram + sp) | (*(kc_ram + sp + 1) << 8);
        uint8_t  up_num = readByte(nullptr, ret_pc);

        if (up_num == 0x04 || up_num == 0x05) {
          uint8_t blk[128];
          bool is_last = false;
          uint16_t dest = *(kc_ram + 0x01F2) | (*(kc_ram + 0x01F3) << 8);
          if (dest >= 0x0100 && dest <= 0xBF80 && readNextTapeBlock(blk, is_last)) {
            for (int b = 0; b < 128; b++) {
              *(kc_ram + dest + b) = *(blk + b);
            }
            uint16_t next_dest = dest + 128;
            *(kc_ram + 0x01F2) = next_dest & 0xFF;
            *(kc_ram + 0x01F3) = (next_dest >> 8) & 0xFF;
            uint16_t af = cpu.readRegWord(Z80_AF);
            cpu.writeRegWord(Z80_AF, af & ~0x0001);

            *(kc_ram + sp)     = (ret_pc + 1) & 0xFF;
            *(kc_ram + sp + 1) = ((ret_pc + 1) >> 8) & 0xFF;
            cpu.setPC(0x0000);
          }
        }
      }

      bool has_c000_mod = c000_ram_mode;
      for (int i = 0; i < 6; i++) {
        if (user_slots[i].id_byte == 0x01 && (user_slots[i].ctrl & 0x01)) {
          has_c000_mod = true;
          break;
        }
      }

      if (has_c000_mod) {
        uint16_t pc = cpu.getPC();
        if (!c000_in_caos && (pc == 0x0028 || pc == 0xF003)) {
          uint16_t sp = cpu.readRegWord(Z80_SP);
          uint16_t ret_pc = kc_ram[sp] | (kc_ram[sp + 1] << 8);
          c000_return_pc = (pc == 0x0028) ? (ret_pc + 1) : ret_pc;
          c000_in_caos = true;
        } else if (c000_in_caos && (pc == c000_return_pc || (pc >= 0xC000 && pc < 0xE000 && !(io86 & 0x80)))) {
          c000_in_caos = false;
        }
      }

      static int d004_batch = 0;

      int step_c = cpu.step();
      cycles += step_c;

      // Verlustfreie CTC-Timer-Interrupts für Kanal 0, 1 und 3 (einzeln nacheinander über else if)
      static uint32_t ctc0_acc = 0;
      static uint32_t ctc1_acc = 0;
      static uint32_t ctc3_acc = 0;

      if (ctc0_irq_enabled && ctc0_period_cycles >= 150) ctc0_acc += step_c;
      else ctc0_acc = 0;

      if (ctc1_irq_enabled && ctc1_period_cycles >= 150) ctc1_acc += step_c;
      else ctc1_acc = 0;

      if (ctc3_irq_enabled && !ctc3_is_counter && ctc3_period_cycles >= 150) ctc3_acc += step_c;
      else ctc3_acc = 0;

      /*if (cpu.getIFF1()) {
        if (ctc0_irq_enabled && ctc0_period_cycles >= 150 && ctc0_acc >= ctc0_period_cycles) {
          ctc0_acc -= ctc0_period_cycles;
          cpu.IRQ(ctc_vec_base);          // Kanal 0 = Basis + 0
        } else if (ctc1_irq_enabled && ctc1_period_cycles >= 150 && ctc1_acc >= ctc1_period_cycles) {
          ctc1_acc -= ctc1_period_cycles;
          cpu.IRQ(ctc_vec_base + 2);      // Kanal 1 = Basis + 2
        } else if (ctc3_irq_enabled && !ctc3_is_counter && ctc3_period_cycles >= 150 && ctc3_acc >= ctc3_period_cycles) {
          ctc3_acc -= ctc3_period_cycles;
          cpu.IRQ(ctc_vec_base + 6);      // Kanal 3 = Basis + 6
        }
        }*/

      uint16_t cur_pc = cpu.getPC();
      bool safe_for_irq = cpu.getIFF1() && (cur_pc > 0) && (readByte(nullptr, cur_pc - 1) != 0xFB);

      if (safe_for_irq) {
        if (ctc0_irq_enabled && ctc0_period_cycles >= 150 && ctc0_acc >= ctc0_period_cycles) {
          ctc0_acc -= ctc0_period_cycles;
          cpu.IRQ(ctc_vec_base);          // Kanal 0 = Basis + 0
        } else if (ctc1_irq_enabled && ctc1_period_cycles >= 150 && ctc1_acc >= ctc1_period_cycles) {
          ctc1_acc -= ctc1_period_cycles;
          cpu.IRQ(ctc_vec_base + 2);      // Kanal 1 = Basis + 2
        } else if (ctc3_irq_enabled && !ctc3_is_counter && ctc3_period_cycles >= 150 && ctc3_acc >= ctc3_period_cycles) {
          ctc3_acc -= ctc3_period_cycles;
          cpu.IRQ(ctc_vec_base + 6);      // Kanal 3 = Basis + 6
        }
      }

      d004_batch += step_c;
      if (d004_batch >= 256 || cycles >= target_cycles) {
        d004.stepCycles((d004_batch * 9) >> 2);
        d004_batch = 0;
      }
    }
    cycle_debt = cycles - target_cycles;
    // Kaskadierter 50-Hz-Counter auf CTC Kanal 3 (falls Counter-Modus aktiv)
    if (cpu.getIFF1() && ctc3_irq_enabled && ctc3_is_counter) {
      if (ctc3_counter > 1) {
        ctc3_counter--;
      } else {
        ctc3_counter = ctc3_tc;
        cpu.IRQ(ctc_vec_base + 6);
      }
    }
    // 1. Regulärer 50-Hz-System-Tick (BI) an CTC Kanal 2
    if (cpu.getIFF1() && ctc2_irq_enabled) {
      uint8_t vec = ctc_vec_base + 4;
      if ((pio_a & 0x01) && vec == 0xEC && !d004.enabled) {
        if (ctc.chn[2].control & 0x40) {
          if (ctc.chn[2].down_counter > 1) {
            ctc.chn[2].down_counter--;
          } else {
            ctc.chn[2].down_counter = ctc.chn[2].constant;
            cpu.IRQ(vec);
          }
        } else {
          ctc.chn[2].down_counter = ctc.chn[2].constant;
          cpu.IRQ(vec);
        }
      } else if (!d004.enabled) {
        static uint8_t cpm_blink_div = 0;
        if (++cpm_blink_div >= 10) {
          cpm_blink_div = 0;
          cpu.IRQ(vec);
        }
      } else {
        static uint8_t dos_irq_div = 0;
        if (++dos_irq_div >= 10) {
          dos_irq_div = 0;
          cpu.IRQ(vec);
        }
      }
    }
    if (sound_ticks_left > 0) {
      sound_ticks_left--;
      if (sound_ticks_left == 0 && !sound_infinite) {
        kc_tone0.enable(false);
        kc_tone1.enable(false);
      }
    }
    uint32_t now_snd = millis();
    if (tone0_min_until > 0 && now_snd >= tone0_min_until) { // && last_freq0 > 8000) {
      tone0_min_until = 0;
      kc_tone0.enable(false);
      last_freq0 = 0;
    }
    if (tone1_min_until > 0 && now_snd >= tone1_min_until) { // && last_freq1 > 8000) {
      tone1_min_until = 0;
      kc_tone1.enable(false);
      last_freq1 = 0;
    }
    renderKC85Screen();
  }
}
