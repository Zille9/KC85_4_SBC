/////////////////////////////////////////////////////////////////////////////////////
//                                                                                 //
//              Emulator des DDR-Kleincomputers KC85/4  V2.0                       //
//              Video 400x300 über FabGl mit 16 Vorder-und 8 Hintergrundfarben     //
//              aktiver Bereich: 320x256Pixel                                      //
//              100% - Originalgeschwindigkeit, Soundausgabe GPIO25                //
//              für TTGO VGA32, Olimex-SBC                                         //
//              48kB Ram (Vollausbau mit 2 Ram-Moduen)                             //
//              ROM-Basic, SD-Kartenanbindung (F12-load und  F11-save)             //
//              Modulemulation (10, 14, 18, 1C) mit F4                             //
//              Turbomodus An/Aus - F5 (Normal/2fach)                              //
//              ESP32-Reset     - F6                                               //
//              Sound ON/OFF    - F8                                               //
//              Speichermonitor - F9                                               //
//              F10-Warmstart Shift+F10-KC85-Hardwarereset                         //
//              Laden von KCC, SSS, ROM - Dateien                                  //
//              D004-Floppy-Emulation mit Microdos-Diskette (J FC)                 //
//              ROM-Module über SD-Karte, RAM-Module Auswahl 16KB, 64KB 256KB      //
//                                                                                 //
//              programmiert von @Zille9 11/2026                                   //
//                                                                                 //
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

KC85D004 d004;
// Peripherie-Instanzen 1x PIO & 1x CTC
z80pio_t pio;
z80ctc_t ctc;
// Oben bei deinen globalen Sound-Variablen definieren:
static bool     ctc2_irq_enabled = true;
static uint32_t ctc2_period_us   = 20000; // Standard: 50 Hz = 20.000 µs (CAOS)
static bool     ctc2_reset_acc   = false;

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


fabgl::VGA16Controller DisplayController;
fabgl::PS2Controller   PS2Controller;
fabgl::Keyboard        Keyboard;
fabgl::Z80             cpu;
// FabGL 2-Kanal-Soundgenerator (GPIO 25 = DAC1 auf Olimex ESP32-SBC-FabGL)
fabgl::SoundGenerator          SoundGenerator(16384, GPIO_NUM_25, fabgl::SoundGenMethod::DAC);
fabgl::SquareWaveformGenerator kc_tone0;
fabgl::SquareWaveformGenerator kc_tone1;
static bool sound_enabled = true;
static int  sound_ticks_left = 0;
static bool sound_infinite   = false;
static uint32_t sound_stop_us = 0; // Zeitstempel in µs, wann ein kurzer Effekt-Ton endet (0 = inaktiv)

class KC85PioSound : public fabgl::WaveformGenerator {
  public:
    volatile int8_t level = 0;
    void setFrequency(int value) override {}
    int getSample() override {
      return level;
    }
};

KC85PioSound kc_pio_sound;

// KC85/4 Speicher im PSRAM
uint8_t* kc_ram     = nullptr; // 64 KB Arbeitsspeicher
uint8_t* kc_irm     = nullptr; // 64 KB Videospeicher (4 Bänke à 16 KB)
const uint8_t* rom_caos_e = caos42e_rom;
const uint8_t* rom_caos_c = caos42c_rom;
const uint8_t* rom_basic  = basic_rom;
//uint8_t* rom_caos_e = nullptr; // 8 KB (E000-FFFF)
//uint8_t* rom_caos_c = nullptr; // 4 KB (C000-DFFF)
//uint8_t* rom_basic  = nullptr; // 8 KB (C000-DFFF)

// KC85/4 Schalt-Register
uint8_t pio_a = 0x05; // Reset-Default: CAOS E000 + IRM aktiv
uint8_t pio_b = 0x00;
uint8_t io84  = 0x00; // Bildspeicher-Steuerung (Pixel/Farbe, Bild 0/1)
uint8_t io86 = 0x00; // RAM8 & CAOS C000-ROM Steuerung
bool     c000_ram_mode  = false;
bool     c000_in_caos   = false;
uint16_t c000_return_pc = 0;
static int irm_wait_cycles = 0;


struct KC85UserSlot {
  uint8_t  slot_addr;  // 0x10, 0x14, 0x18, 0x1C
  uint8_t* data;       // 64 KB Puffer im PSRAM (reicht für 8K/16K ROM sowie 16K/64K RAM)
  uint32_t size;       // 0x2000 (8K), 0x4000 (16K) oder 0x10000 (64K)
  uint8_t  id_byte;    // 0xFB=8K ROM, 0xF8=16K ROM, 0xF4=16K RAM, 0xF6=64K RAM, 0xFF=leer
  uint8_t  ctrl;       // Bit 0=aktiv, Bit 1=Write-Enable, Bits 2..3=Bank (64K), Bits 5..7=Basisadresse
  bool     is_ram;     // beschreibbar?
};

KC85UserSlot user_slots[4] = {
  { 0x10, nullptr, 0, 0xFF, 0x00 },
  { 0x14, nullptr, 0, 0xFF, 0x00 },
  { 0x18, nullptr, 0, 0xFF, 0x00 },
  { 0x1C, nullptr, 0, 0xFF, 0x00 }
};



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


void clearAllUserSlots() {
  for (int i = 0; i < 4; i++) {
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

void showKC85OSD(const char* msg, int duration_ms = 1500) {
  snprintf(osd_text, sizeof(osd_text), " %-36s ", msg);
  osd_frames = duration_ms / 20; // 20 ms pro Frame (50 Hz)
}


void renderKC85Screen() {
  uint32_t frame_base = (io84 & 0x01) ? 0x8000 : 0x0000;
  uint8_t* pixel_ram  = kc_irm + frame_base;
  uint8_t* color_ram  = kc_irm + frame_base + 0x4000;

  static uint8_t blink_cnt = 0;
  blink_cnt++;
  bool blink_phase = (blink_cnt & 0x20) != 0;
  bool hires_mode  = ((io84 & 0x08) == 0);
  const uint8_t hires_vga[4] = { 0, 2, 5, 7 };

  // 1. OSD zuerst zeichnen (falls aktiv), danach KC-Bild erst ab Zeile 8!
  int start_y = 0;
  if (osd_frames > 0) {
    osd_frames--;
    start_y = 8;
    const uint8_t* font = fabgl::FONT_8x8.data;
    int len = strlen(osd_text);

    for (int glyph_y = 0; glyph_y < 8; glyph_y++) {
      uint32_t* line32 = (uint32_t*)DisplayController.getScanline(glyph_y);
      for (int i = 0; i < len && i < 40; i++) {
        uint8_t  bits   = font[((uint8_t)osd_text[i] << 3) + glyph_y];
        uint32_t mask32 = px8_mask[bits];
        line32[i] = 0x66666666UL & ~mask32;
      }
      last_screen_hash[glyph_y] = 0xFFFF; // Zeile 0..7 nach OSD-Ende zwingend neu zeichnen
    }
  }

  // 2. KC85-Bildspeicher rendern
  for (int y = start_y; y < 256; y++) {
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
        //if ((color & 0x80) && blink_phase) fg = bg;
        if ((color & 0x80) && !(io84 & 0x10) && blink_phase) {
          fg = bg;
        }
        uint32_t fg32   = (uint32_t)((fg << 4) | fg) * 0x01010101UL;
        uint32_t bg32   = (uint32_t)((bg << 4) | bg) * 0x01010101UL;
        uint32_t mask32 = px8_mask[pixels];

        scanline32[col] = (fg32 & mask32) | (bg32 & ~mask32);
      }
    }
  }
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
      // Bit 7 (oder Bit 7 ^ Bit 5 je nach KC-Routine) steuert den 1-Bit-Lautsprecher!
      kc_pio_sound.level = (data & 0x80) ? 55 : -55;
    }
  } else {
    pins |= Z80_RD;
  }

  pins = z80pio_tick(&pio, pins);

  if (!is_write) {
    if (port == 0x88) return pio_a;
    if (port == 0x89) return pio_b;
  }
  return Z80_GET_DATA(pins);
}



uint8_t ctc_io(bool is_write, uint8_t port, uint8_t data) {
  static bool     expect_tc[4] = { false, false, false, false };
  static uint16_t prescaler[4] = { 16, 16, 16, 16 };
  static bool     ch2_tone_timer = false;
  static bool     ch2_is_counter = false;

  uint64_t pins = Z80CTC_CE | Z80_IORQ;
  if (port & 0x01) pins |= Z80CTC_CS0;
  if (port & 0x02) pins |= Z80CTC_CS1;

  if (is_write) {
    pins |= Z80_WR;
    Z80_SET_DATA(pins, data);

    uint8_t ch = port & 0x03;
    if (expect_tc[ch]) {
      expect_tc[ch] = false;
      uint32_t tc = (data == 0) ? 256 : data;

      if (ch == 2 && ch2_tone_timer) {
        ch2_tone_timer = false;
        if (ch2_is_counter) {
          // Normaler 50-Hz-CAOS-Ton (z. B. BEEP / Runterzählen)
          if (data == 0) {
            sound_infinite   = true;
            sound_ticks_left = 0;
          } else {
            sound_infinite   = false;
            sound_ticks_left = data;
          }
        } else {
          // Schneller Spiel-Effekt (Timer-Mode): Ablaufzeit direkt in Mikrosekunden setzen!
          sound_infinite   = false;
          sound_ticks_left = 0;
          uint32_t step_us = (tc * prescaler[2] * 1000000ULL) / 1773447UL;
          if (step_us < 1000) step_us = 1000; // 1 ms pro Tonhöhenschritt (statt 20 ms!)
          sound_stop_us = micros() + step_us;
        }
      } else if (ch == 0 || ch == 1) {
        uint32_t freq = 1773447UL / (2UL * prescaler[ch] * tc);
        if (ch == 0) {
          if (sound_enabled && freq >= 20 && freq <= 14000) {
            kc_tone0.setFrequency(freq);
            kc_tone0.enable(true);
          } else {
            kc_tone0.enable(false);
          }
        } else {
          if (sound_enabled && freq >= 20 && freq <= 14000) {
            kc_tone1.setFrequency(freq);
            kc_tone1.enable(true);
          } else {
            kc_tone1.enable(false);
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
        ch2_is_counter = ((data & 0x40) != 0);
        ch2_tone_timer = ((data & 0x04) != 0);
        if (data == 0x03) {
          sound_ticks_left = 0;
          sound_infinite   = false;
          kc_tone0.enable(false);
          kc_tone1.enable(false);
        }
      }

      if ((data & 0x02) && !(data & 0x04)) {
        if (ch == 0) kc_tone0.enable(false);
        if (ch == 1) kc_tone1.enable(false);
      }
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

  // 2. Wenn CAOS aktiv läuft (PC >= E000 bei aktivem CAOS-E oder während RST 28H), hat CAOS-C Vorrang
  bool cpu_in_caos = ((cpu.getPC() >= 0xE000) && (pio_a & 0x01)) || c000_in_caos;
  if (addr >= 0xC000 && addr < 0xE000 && cpu_in_caos && (io86 & 0x80)) {
    return rom_caos_c[(addr - 0xC000) & 0x0FFF];
  }

  // 3. Aktive Autostart-Module (ID 0x01, z. B. M033 TYPESTAR) auf C000-DFFF
  if (addr >= 0xC000 && addr < 0xE000) {
    for (int i = 0; i < 4; i++) {
      if (user_slots[i].id_byte == 0x01 && (user_slots[i].ctrl & 0x01)) {
        uint32_t phys_offset = 0;
        if (resolveUserSlot(user_slots[i], addr, phys_offset)) {
          return user_slots[i].data[phys_offset];
        }
      }
    }
  }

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
    return kc_ram[addr];
  }

  // 8. Externe Modulschächte (0x10 -> 0x14 -> 0x18 -> 0x1C)
  for (int i = 0; i < 4; i++) {
    uint32_t phys_offset = 0;
    if (resolveUserSlot(user_slots[i], addr, phys_offset)) {
      return user_slots[i].data[phys_offset];
    }
  }

  // 9. Internes RAM4 & RAM8 (4000-BFFF, wenn kein Modul dort aktiv ist)
  if (addr < 0xC000) {
    return kc_ram[addr];
  }

  // 10. Internes RAM-C (C000-DFFF, wenn io86 Bit 0 = 1 und kein Modul dort liegt)
  if (addr >= 0xC000 && addr < 0xE000 && ((io86 & 0x01) || (io86 & 0x40))) {
    return kc_ram[addr];
  }
  /*if (addr >= 0xC000 && addr < 0xE000 && (io86 & 0x01)) {
    return kc_ram[addr];
  }*/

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
    kc_ram[addr] = val;
    return;
  }

  // 3. Beschreibbare externe RAM-Module (überlagern RAM4 4000-7FFF & RAM8 8000-BFFF)
  for (int i = 0; i < 4; i++) {
    if (user_slots[i].is_ram && (user_slots[i].ctrl & 0x03) == 0x03) {
      uint32_t phys_offset = 0;
      if (resolveUserSlot(user_slots[i], addr, phys_offset)) {
        user_slots[i].data[phys_offset] = val;
        return;
      }
    }
  }

  // 4. Internes RAM4 & RAM8 (4000-BFFF, wenn IRM aus und kein RAM-Modul dort aktiv)
  if (addr < 0xC000) {
    kc_ram[addr] = val;
    return;
  }

  // 5. Internes RAM-C (C000-DFFF, wenn io86 Bit 0 + Bit 1 freigegeben)
  if (addr >= 0xC000 && addr < 0xE000 && (((io86 & 0x03) == 0x03) || (io86 & 0x20))) {
    kc_ram[addr] = val;
    return;
  }

/*  if (addr >= 0xC000 && addr < 0xE000 && (io86 & 0x03) == 0x03) {
    kc_ram[addr] = val;
    return;
  }*/
}


int readWord(void* context, int address) {
  return readByte(context, address) | (readByte(context, address + 1) << 8);
}

void writeWord(void* context, int address, int value) {
  writeByte(context, address, value & 0xFF);
  writeByte(context, address + 1, (value >> 8) & 0xFF);
}

// --- ANGEPASSTE I/O-CALLBACKS FÜR fabgl::Z80 ---
int readIO(void* context, int address) {
  uint8_t port = address & 0xFF;


  if (port >= 0xF0 && port <= 0xF4 && d004.enabled) {
    return d004.kcReadIO(address & 0xFFFF);
  }
  /*if (port >= 0xF0 && port <= 0xF4 && d004.enabled) {
    uint8_t slot = (address >> 8) & 0xFF;
    if (slot == 0) slot = cpu.readRegByte(Z80_B);
    return d004.kcReadIO(((uint16_t)slot << 8) | port);

    }*/

  if (port == 0x80) {
    uint8_t slot = (address >> 8) & 0xFF;
    if (slot == 0) slot = cpu.readRegByte(Z80_B);
    if (slot == 0xFC && d004.enabled) return 0xA7; // D004-Kennbyte!

    if (slot == 0x08) return 0xFC; // Strukturbyte internes BASIC-ROM
    if (slot == 0x0C) return 0xF4; // Strukturbyte internes RAM8 (16K)
    for (int i = 0; i < 4; i++) {
      if (user_slots[i].slot_addr == slot) {
        return user_slots[i].id_byte;
      }
    }
    return 0xFF;
  }

  if (port == 0x88) return pio_a;
  if ((port & 0xFC) == 0x88) return pio_io(false, port, 0);
  if ((port & 0xFC) == 0x8C) return ctc_io(false, port, 0);
  return 0xFF;
}

void writeIO(void* context, int address, int value) {
  uint8_t port = address & 0xFF;
  uint8_t val  = value & 0xFF;

  if (port >= 0xF0 && port <= 0xF4 && d004.enabled) {
    d004.kcWriteIO(address & 0xFFFF, val);
    return;
  }

  /*  if (port >= 0xF0 && port <= 0xF4 && d004.enabled) {
      uint8_t slot = (address >> 8) & 0xFF;
      if (slot == 0) slot = cpu.readRegByte(Z80_B);
      d004.kcWriteIO(((uint16_t)slot << 8) | port, val);
      return;
    }*/


  if (port == 0x80) {
    uint8_t slot = (address >> 8) & 0xFF;
    if (slot == 0) slot = cpu.readRegByte(Z80_B);
    if (slot == 0xFC && d004.enabled) {
      d004.ctrl_byte = val;
      return;
    }
    // Interner Schacht 08: BASIC-ROM (Bit 0 steuert PIO A Bit 7)
    if (slot == 0x08) {
      if (val & 0x01) pio_a |= 0x80;
      else            pio_a &= ~0x80;
      return;
    }

    // Interner Schacht 0C: RAM8 (Steuerbyte steuert io86 Bits 0..6, CAOS-C Bit 7 bleibt erhalten)
    if (slot == 0x0C) {
      io86 = (io86 & 0x80) | (val & 0x7F);
      return;
    }

    // Externe Modulschächte 10, 14, 18, 1C
    for (int i = 0; i < 4; i++) {
      if (user_slots[i].slot_addr == slot && user_slots[i].id_byte != 0xFF) {
        user_slots[i].ctrl = val;
        return;
      }
    }
    return;
  }

  if (port == 0x84) {
    io84 = val;
    return;
  }
  if (port == 0x86) {
    io86 = val;
    return;
  }

  if (port == 0x88) {
    pio_a = val;
  }

  // PIO: Ports 0x88 - 0x8B
  if ((port & 0xFC) == 0x88) {
    pio_io(true, port, val);
    return;
  }
  // CTC: Ports 0x8C - 0x8F
  if ((port & 0xFC) == 0x8C) {
    ctc_io(true, port, val);
    return;
  }
}

bool insertROMModule(const String& path, int slot_idx = -1, bool warmstart = false) {
  File f = SD.open(path.c_str(), FILE_READ);
  if (!f) return false;

  size_t fsize = f.size();
  if (fsize == 0) {
    f.close();
    return false;
  }
  // Maximal 256 KB (0x40000) pro Schacht zulassen
  if (fsize > 0x40000) fsize = 0x40000;

  // Freien Schacht suchen, falls slot_idx == -1
  int target = slot_idx;
  if (target < 0 || target > 3) {
    target = 0;
    for (int i = 0; i < 4; i++) {
      if (user_slots[i].id_byte == 0xFF) {
        target = i;
        break;
      }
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

    // Autostart-Modul (ID 0x01, z. B. M033 TYPESTAR) direkt auf C000 einblenden & starten
    if (user_slots[target].id_byte == 0x01) {
      user_slots[target].ctrl = 0xC1;
      if (kc_irm) kc_irm[0x3800 + user_slots[target].slot_addr] = 0xC1;
      // Optional: Wenn CAOS beim Reset Schacht 08 prüft, übernimmt SWITCH/Autostart ab hier
    }
  }
  return true;
}

/*
// Lädt eine rohe ROM-Datei (z. B. 8192 Bytes) aus /KC85/
bool loadROM(const char* filename, uint8_t* dest, size_t size) {
  if (!sd_ready) return false;

  String fullPath = String("/KC85/") + filename;
  File f = SD.open(fullPath.c_str(), FILE_READ);
  if (!f) {
    Serial.printf("FEHLER: %s nicht gefunden!\n", fullPath.c_str());
    return false;
  }

  size_t r = f.read(dest, size);
  f.close();
  Serial.printf("ROM geladen: %s (%d Bytes)\n", fullPath.c_str(), r);
  return r == size;
}
*/
// Lädt eine .KCC-Datei (überspringt 128-Byte-Header) aus /KC85/
bool loadKCC(const char* filename, uint8_t* dest, size_t maxSize) {
  if (!sd_ready) return false;

  String fullPath = String("/KC85/") + filename;
  File f = SD.open(fullPath.c_str(), FILE_READ);
  if (!f) {
    Serial.printf("FEHLER: %s nicht gefunden!\n", fullPath.c_str());
    return false;
  }

  f.seek(128); // 128-Byte KCC-Header überspringen
  size_t r = f.read(dest, maxSize);
  f.close();
  Serial.printf("KCC geladen: %s (%d Bytes)\n", fullPath.c_str(), r);
  return r > 0;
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
      // Echte KC-Menüköpfe enden mit 0x01 (nicht 0x00 wie interne Treibernamen!)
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
    // 1. Komplette Box mit solidem blauen Hintergrund über das SD-Menü zeichnen!
    drawKC85MenuText(3, 5, "  PROGRAMM AUSWAEHLEN (0xC000)    ", 6, 0);
    for (int r = 0; r < count + 2; r++) {
      drawKC85MenuText(3, 6 + r, "                                  ", 7, 1);
    }

    // 2. Einträge kompakt untereinander zeichnen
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

  // 1. Sonderfall: Programme für 0xC000..0xDFFF (z. B. DEVELOPM.KCC)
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
  if ((uint32_t)aadr + payload_len > 0xC000) {
    payload_len = 0xC000 - aadr;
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


// Liest den nächsten 128-Byte-Nutzdatenblock aus einem KC85-Kassetten-Container
// Gibt true zurück, wenn ein Block gelesen wurde; is_last = true beim Abschlussblock (0xFF)
bool readNextTapeBlock(uint8_t* dest128, bool& is_last) {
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

  Serial.printf("Container geladen: %s (Teil 1: 0x%04X..0x%04X, Start=0x%04X, Rest=%u Bytes)\n",
                path, aadr, eadr, sadr, (unsigned)(tape_size - tape_pos));

  if (arg_count >= 3 && sadr >= 0x0100 && sadr < 0xE000) {
    pio_a = 0x0B;
    io86  = 0xE3;
    cpu.setPC(sadr);
  }
  return true;
}

void loadKC85File(const String& path) {
  String lower = path;
  lower.toLowerCase();
  // User-ROM-Modul (.ROM) in freien Schacht (0x10..0x1C) laden
  if (lower.endsWith(".rom")) {
    insertROMModule(path, -1, true);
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
          (lower.endsWith(".kcc") || lower.endsWith(".sss") || lower.endsWith(".kcb") || lower.endsWith(".rom")) && !lower.startsWith("caos") && lower != "basic.rom") {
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
  const uint8_t* font = fabgl::FONT_8x8.data;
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


String saveSSS(const String& customName) {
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

  Serial.printf("SSS gespeichert: %s (%u Bytes)\n", fullPath.c_str(), prog_len);
  return "GESPEICHERT: " + clean + ".SSS";
}


void openKC85SDMenu() {

  kc_tone0.enable(false);
  kc_tone1.enable(false);


  // 1. Menü-Rahmen & Ladehinweis SOFORT zeichnen, bevor die SD-Karte gelesen wird
  drawKC85MenuText(2, 3, "   KC 85/4 SD-KARTE (/KC85)         ", 6, 0);
  for (int i = 0; i < 20; i++) {
    drawKC85MenuText(2, 4 + i, "                                    ", 7, 4);
  }
  drawKC85MenuText(2, 24, " LESE VERZEICHNIS /KC85 ...         ", 6, 4);


  std::vector<String> files;
  loadKC85FileList(files);

  int sel = 0;
  int scroll = 0;
  auto kb = PS2Controller.keyboard();
  bool done = false;
  String statusMsg = " HOCH/RUNTER | ENTER:LADEN | F11:SAVE";

  while (!done) {
    drawKC85MenuText(3, 3, "   KC 85/4 SD-KARTE (/KC85)         ", 6, 0);
    for (int i = 0; i < 20; i++) {
      int idx = scroll + i;
      char line[38];
      memset(line, ' ', 37);
      line[36] = 0;
      if (!sd_ready) {
        if (i == 0) snprintf(line, sizeof(line), " Keine SD-Karte erkannt!            ");
      } else if (files.empty()) {
        if (i == 0) snprintf(line, sizeof(line), " Keine .KCC/.SSS in /KC85           ");
      } else if (idx < (int)files.size()) {
        String disp = files[idx].substring(6); // "/KC85/" abschneiden
        snprintf(line, sizeof(line), " %c %-32s ", (idx == sel ? '>' : ' '), disp.c_str());
      }
      bool active = (idx == sel && !files.empty());
      drawKC85MenuText(3, 4 + i, line, active ? 0 : 7, active ? 7 : 4);
    }

    char footer[38];
    snprintf(footer, sizeof(footer), "%-36s", statusMsg.c_str());
    drawKC85MenuText(2, 24, footer, 6, 0);

    while (kb->virtualKeyAvailable()) {
      bool down;
      auto vk = kb->getNextVirtualKey(&down);
      if (!down) continue;
      if (vk == fabgl::VK_ESCAPE || vk == fabgl::VK_F12) {
        done = true;
      } else if (vk == fabgl::VK_UP && sel > 0) {
        sel--;
        if (sel < scroll) scroll = sel;
      } else if (vk == fabgl::VK_DOWN && sel + 1 < (int)files.size()) {
        sel++;
        if (sel >= scroll + 20) scroll = sel - 19;
      } else if ((vk == fabgl::VK_RETURN || vk == fabgl::VK_KP_ENTER) && !files.empty()) {
        loadKC85File(files[sel]);
        done = true;
      } else if (vk == fabgl::VK_F11) {
        String inputName = "";
        bool typing = true;
        bool confirmed = false;

        while (typing) {
          char prompt[40];
          snprintf(prompt, sizeof(prompt), " NAME: %-12s.SSS (ENTER/ESC)  ", (inputName + "_").c_str());
          drawKC85MenuText(2, 24, prompt, 0, 7); // Schwarz auf Weiß hervorgehoben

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
          statusMsg = " " + saveSSS(inputName);
          loadKC85FileList(files); // Liste direkt neu laden & sortieren
        } else {
          statusMsg = " SPEICHERN ABGEBROCHEN               ";
        }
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
inline bool resolveUserSlot(const KC85UserSlot& slot, uint16_t addr, uint32_t& phys_offset) {
  if (slot.id_byte == 0xFF || !(slot.ctrl & 0x01) || !slot.data) return false;

  uint16_t mod_base = 0;
  uint32_t win_size = 0x4000; // Standard: 16 KB Fenster
  uint32_t bank     = 0;

  switch (slot.id_byte) {
    case 0x01: // Autostart-ROM (z. B. M033 TYPESTAR: 2x 8K Blöcke, Layout AA0SxxxM)
      mod_base = (uint16_t)(slot.ctrl & 0xC0) << 8;
      win_size = 0x2000; // 8 KB Fenster
      bank = ((slot.ctrl >> 4) | (slot.ctrl >> 2)) & 0x01; //bank     = ((slot.ctrl >> 4) ^ (slot.ctrl >> 2)) & 0x01; // Bit 4 oder 2 schaltet zwischen Bank 0 und Bank 1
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

    case 0xF6: // 64K RAM (M011) -> Bits 7..6 = Basis, Bits 3..2 = Bank (0..3)
      mod_base = (uint16_t)(slot.ctrl & 0xC0) << 8;
      bank     = (slot.ctrl >> 2) & 0x03;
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

  if (addr < mod_base || addr >= (uint32_t)mod_base + win_size) return false;

  phys_offset = (bank * 0x4000UL) + (addr - mod_base);
  if (phys_offset >= slot.size) return false;
  return true;
}


void openKC85SlotManager() {
  kc_tone0.enable(false);
  kc_tone1.enable(false);

  int sel = 0;
  auto kb = PS2Controller.keyboard();
  bool done = false;
  bool needs_redraw = true;

  // 1. Rahmen & Hintergrund NUR EINMAL beim Öffnen zeichnen
  drawKC85MenuText(2, 3, "   KC 85/4 MODULSCHAECHTE           ", 6, 0);
  for (int i = 0; i < 20; i++) {
    drawKC85MenuText(2, 4 + i, "                                    ", 7, 1);
  }
  drawKC85MenuText(2, 16, " 1: 16K  RAM (M022) | 6: 64K (M011)  ", 6, 1);
  drawKC85MenuText(2, 18, " 2: 256K RAM (M032)                  ", 6, 1);
  drawKC85MenuText(2, 23, " DEL/ENTF: Modul auswerfen          ", 0, 10);
  drawKC85MenuText(2, 24, " HOCH/RUNTER | ESC/F4: ZURUECK      ", 0, 10);

  while (!done) {
    // 2. neu zeichnen, wenn sich Auswahl oder Belegung geändert hat
    if (needs_redraw) {
      needs_redraw = false;
      for (int i = 0; i < 4; i++) {
        const char* typ = "LEER";
        if      (user_slots[i].id_byte == 0xFB) typ = "8K ROM-MODUL";
        else if (user_slots[i].id_byte == 0xF8) typ = "16K ROM-MODUL";
        else if (user_slots[i].id_byte == 0x73) typ = "256K ROM (M048)";
        else if (user_slots[i].id_byte == 0xF4) typ = "16K RAM (M022)";
        else if (user_slots[i].id_byte == 0xF6) typ = "64K RAM (M011)";
        else if (user_slots[i].id_byte == 0x77) typ = "64K SEG-RAM";
        else if (user_slots[i].id_byte == 0x78) typ = "128K RAM (M036)";
        else if (user_slots[i].id_byte == 0x79) typ = "256K RAM (M032)";
        else if (user_slots[i].id_byte == 0x01) typ = "AUTOSTART (M033)";

        char line[38];
        snprintf(line, sizeof(line), " %c SCHACHT %02X: %-20s ",
                 (i == sel ? '>' : ' '), user_slots[i].slot_addr, typ);
        drawKC85MenuText(2, 6 + i * 2, line, (i == sel) ? 0 : 7, (i == sel) ? 7 : 1);
      }
    }

    while (kb->virtualKeyAvailable()) {
      bool down;
      auto vk = kb->getNextVirtualKey(&down);
      if (!down) continue;

      if (vk == fabgl::VK_ESCAPE || vk == fabgl::VK_F4) {
        done = true;
      } else if (vk == fabgl::VK_UP && sel > 0) {
        sel--;
        needs_redraw = true;
      } else if (vk == fabgl::VK_DOWN && sel < 3) {
        sel++;
        needs_redraw = true;
      } else if (vk == fabgl::VK_1 || vk == fabgl::VK_KP_1) {
        // 16K RAM-Modul (M022, Strukturbyte 0xF4) einstecken
        user_slots[sel].id_byte = 0xF4;
        user_slots[sel].size    = 0x4000;
        user_slots[sel].ctrl    = 0x00;
        user_slots[sel].is_ram  = true;
        memset(user_slots[sel].data, 0x00, 0x40000);
        showKC85OSD("16K RAM-MODUL (M022) EINGESTECKT");
        needs_redraw = true;
      } else if (vk == fabgl::VK_2 || vk == fabgl::VK_KP_2) {
        // 256K segmented RAM-Modul (M032, Strukturbyte 0x79) einstecken
        user_slots[sel].id_byte = 0x79;
        user_slots[sel].size    = 0x40000;
        user_slots[sel].ctrl    = 0x00;
        user_slots[sel].is_ram  = true;
        memset(user_slots[sel].data, 0x00, 0x40000);
        showKC85OSD("256K RAM-MODUL (M032) EINGESTECKT");
        needs_redraw = true;
      } else if (vk == fabgl::VK_6 || vk == fabgl::VK_KP_6) {
        // 64K RAM-Modul (M011, Strukturbyte 0xF6) einstecken
        user_slots[sel].id_byte = 0xF6;
        user_slots[sel].size    = 0x10000;
        user_slots[sel].ctrl    = 0x00;
        user_slots[sel].is_ram  = true;
        memset(user_slots[sel].data, 0x00, 0x40000);
        showKC85OSD("64K RAM-MODUL (M011) EINGESTECKT");
        needs_redraw = true;
      } else if (vk == fabgl::VK_DELETE || vk == fabgl::VK_BACKSPACE) {
        user_slots[sel].id_byte = 0xFF;
        user_slots[sel].size    = 0;
        user_slots[sel].ctrl    = 0x00;
        user_slots[sel].is_ram  = false;
        memset(user_slots[sel].data, 0xFF, 0x10000);
        showKC85OSD("MODUL AUSGEWORFEN");
        needs_redraw = true;
      }
    }
    delay(15);
  }
  renderKC85Screen();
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

void setup() {
  Serial.begin(57600);

  // 1. PSRAM für KC-Speicher und ROMs reservieren (ps_calloc nullt bereits!)
  kc_ram     = (uint8_t*)ps_calloc(1, 65536);
  kc_irm     = (uint8_t*)ps_calloc(1, 65536);
  //rom_caos_e = (uint8_t*)heap_caps_calloc(1, 0x2000, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  //rom_caos_c = (uint8_t*)heap_caps_calloc(1, 0x1000, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  //rom_basic  = (uint8_t*)heap_caps_calloc(1, 0x2000, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
  //rom_caos_e = (uint8_t*)ps_calloc(1, 0x2000); // 8 KB (E000 - FFFF)
  //rom_caos_c = (uint8_t*)ps_calloc(1, 0x2000); // 8 KB (C000 - DFFF)
  //rom_basic  = (uint8_t*)ps_calloc(1, 0x2000); // 8 KB (C000 - DFFF)

  // 64 KB pro Modul-Schacht im PSRAM für M011 / 64K-RAM / 256K):
  for (int i = 0; i < 4; i++) {
    user_slots[i].data = (uint8_t*)ps_calloc(1, 0x40000); // 256 KB pro Schacht
  }

  memset(kc_ram, 0, 65536);
  memset(kc_irm, 0, 65536); // Beseitigt die senkrechten Streifen im unbeschriebenen PSRAM!

  // 2. SD-Karte auf Olimex-Pins starten & ROMs laden
  sdSPI.begin(SD_SCK_PIN, SD_MISO_PIN, SD_MOSI_PIN, SD_CS_PIN);
  if (SD.begin(SD_CS_PIN, sdSPI)) {
    sd_ready = true;
  }
  system_ready = true;
  
  /*
  sdSPI.begin(SD_SCK_PIN, SD_MISO_PIN, SD_MOSI_PIN, SD_CS_PIN);
  if (SD.begin(SD_CS_PIN, sdSPI)) {
    sd_ready = true;
    //bool okE = loadROM("CAOS48E.ROM", rom_caos_e, 0x2000);
    bool okE = loadROM("CAOS42E.ROM", rom_caos_e, 0x2000);

    //bool okC = loadROM("CAOS48C.ROM", rom_caos_c, 0x2000);
    bool okC = loadROM("CAOS42C.ROM", rom_caos_c, 0x1000);
    bool okb = loadROM("BASIC.ROM",   rom_basic , 0x2000);
    system_ready = (okE && okC);
  }*/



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
  SoundGenerator.attach(&kc_pio_sound);
  kc_pio_sound.enable(true);
  kc_tone0.setVolume(45);
  kc_tone1.setVolume(45);
  kc_tone0.enable(false);
  kc_tone1.enable(false);
  SoundGenerator.play(true);

  if (d004.begin(sd_ready)) {
    bool okA = d004.mountDisk(0, "/KC85/WORK.IMG");
    //bool okB = d004.mountDisk(1, "/KC85/WORK.IMG"); // optionales zweites Diskimage für B: - noch nicht funktionsfähig
    //f (okA && okB) {
    //  showKC85OSD("D004: A: + B: BEREIT");
    //} else
    if (okA) {
      showKC85OSD("D004: A: BEREIT");
    } else {
      showKC85OSD("D004: KEINE DISK");
    }
  }

  // 4. FabGL Z80 Callbacks setzen & starten
  KC85_reset();

}




void loop() {
  if (!system_ready) {
    delay(100);
    return;
  }
  static bool turbo_mode = false;
  auto kb = PS2Controller.keyboard();
  static uint8_t last_held_key = 0;
  static int     hold_frames   = 0;
  // 1. PS/2-Tastatur & Funktionstasten abfragen
  while (kb->virtualKeyAvailable()) {
    bool down;
    auto vk = kb->getNextVirtualKey(&down);
    if (!down) continue;

    if (vk == fabgl::VK_F4) {
      openKC85SlotManager();
      continue;
    }

    if (vk == fabgl::VK_F5) {
      turbo_mode = !turbo_mode;
      showKC85OSD(turbo_mode ? "SPEED: TURBO (4,5 MHz)" : "SPEED: ORIGINAL (1,77 MHz)");
      continue;
    }

    if (vk == fabgl::VK_F6) {  //Vollständiger ESP32-Reset
      ESP.restart();
      continue;
    }

    if (vk == fabgl::VK_F8) {
      sound_enabled = !sound_enabled;
      if (!sound_enabled) {
        kc_tone0.enable(false);
        kc_tone1.enable(false);
      }
      showKC85OSD(sound_enabled ? "SOUND: EIN (GPIO 25)" : "SOUND: STUMM");
      continue;
    }

    if (vk == fabgl::VK_F9) {
      openKC85HexMonitor();
      continue;
    }

    if (vk == fabgl::VK_F10) {
      if (kb->isVKDown(fabgl::VK_LSHIFT) || kb->isVKDown(fabgl::VK_RSHIFT)) {
        // Hard-Reset (Kaltstart) OHNE die eingesteckten Module auszuwerfen!
        memset(kc_ram, 0, 65536);
        memset(kc_irm, 0, 65536);
        for (int i = 0; i < 4; i++) user_slots[i].ctrl = 0x00;
        clearAllUserSlots();
        z80pio_init(&pio);
        pio.port[Z80PIO_PORT_A].output = 0x05;
        z80ctc_init(&ctc);
        for (int vec = 0x0000; vec <= 0x0038; vec += 8) * (kc_ram + vec) = 0xC9;
        *(kc_ram + 0x0028) = 0xC3; *(kc_ram + 0x0029) = 0x03; *(kc_ram + 0x002A) = 0xF0;
      }
      c000_ram_mode = false;
      c000_in_caos = false;
      pio_a = 0x05;
      io86  = 0x80;
      cpu.reset();
      cpu.setPC(0xE000);
      continue;
    }

    if (vk == fabgl::VK_F12) {
      openKC85SDMenu();
      continue;
    }

    // 1. CAPS LOCK (links neben A) schaltet dauerhaft zwischen GROSS und klein um
    if (vk == fabgl::VK_CAPSLOCK) {
      kc_shift_lock = !kc_shift_lock;
      showKC85OSD(kc_shift_lock ? "CAPS LOCK: GROSS" : "CAPS LOCK: KLEIN");
      continue;
    }

    uint8_t kc_char = 0;
    if (vk == fabgl::VK_RETURN || vk == fabgl::VK_KP_ENTER) kc_char = 0x0D;
    else if (vk == fabgl::VK_BACKSPACE) kc_char = 0x01;
    else if (vk == fabgl::VK_LEFT)   kc_char = 0x08;
    else if (vk == fabgl::VK_HOME)   kc_char = 0x10;
    else if (vk == fabgl::VK_DELETE) kc_char = 0x1F;
    else if (vk == fabgl::VK_INSERT) kc_char = 0x1A;
    
    else if (vk == fabgl::VK_ESCAPE) {
      if (kb->isVKDown(fabgl::VK_LSHIFT) || kb->isVKDown(fabgl::VK_RSHIFT)) {
        kc_char = 0x13;   //Taste STOP
      }
      else kc_char = 0x03;  //BRK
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
      if (kc_char == 0x20 || (kc_char >= 0x08 && kc_char <= 0x0B)) {
        last_held_key = kc_char;
        hold_frames   = 1;
      }
    }
  }

  // 2. Driftfreie 50-Hz-Taktung (1,75 MHz)
  static uint32_t last_us = micros();
  static int cycle_debt = 0;

  uint32_t now_us = micros();
  if ((uint32_t)(now_us - last_us) >= 20000) {
    last_us += 20000;
    if ((uint32_t)(now_us - last_us) > 60000) last_us = now_us;

    int target_cycles = turbo_mode ? 90000 : 36250;
    int cycles = cycle_debt;

    uint32_t ctc2_period_cycles = (ctc2_period_us * 1773447ULL) / 1000000ULL;
    if (ctc2_period_cycles < 200) ctc2_period_cycles = 200;
    static uint32_t ctc2_cycle_acc = 0;

    if (ctc2_reset_acc) {
      ctc2_cycle_acc = 0;
      ctc2_reset_acc = false;
    }

    // --- ECHTZEIT-TASTATUR MIT ORIGINALEM KC85-REPEAT-TIMING ---

    uint8_t held_game_key = 0;
    if      (kb->isVKDown(fabgl::VK_LEFT))  held_game_key = 0x08;
    else if (kb->isVKDown(fabgl::VK_RIGHT)) held_game_key = 0x09;
    else if (kb->isVKDown(fabgl::VK_DOWN))  held_game_key = 0x0A;
    else if (kb->isVKDown(fabgl::VK_UP))    held_game_key = 0x0B;
    else if (kb->isVKDown(fabgl::VK_SPACE)) held_game_key = 0x20;
    // Shift-Status direkt in 0x01F8 Bit 4 spiegeln
    if (kb->isVKDown(fabgl::VK_LSHIFT) || kb->isVKDown(fabgl::VK_RSHIFT)) {
      kc_ram[0x01F8] |= 0x10;
    } else {
      kc_ram[0x01F8] &= ~0x10;
    }

    if (kc_key_head != kc_key_tail) {
      // 1. Normale Tipptasten aus dem Ringpuffer
      kc_ram[0x01FD] = kc_key_buf[kc_key_tail];
      kc_ram[0x01F8] |= 0x01;
      kc_key_tail = (kc_key_tail + 1) & 0x0F;
    } else if (held_game_key != 0) {
      // 2. Gehaltene Spiel-/Cursortaste:
      if (held_game_key != last_held_key) {
        last_held_key = held_game_key;
        hold_frames   = 1;
        kc_ram[0x01FD] = held_game_key;
        kc_ram[0x01F8] |= 0x01;
      } else {
        hold_frames++;
        if (hold_frames >= 13 && (hold_frames % 2 == 0)) {
          kc_ram[0x01FD] = held_game_key;
          kc_ram[0x01F8] |= 0x01;
        } else {
          kc_ram[0x01FD] = 0;
          kc_ram[0x01F8] &= ~0x01;
        }
      }
    } else {
      // 3. Taste losgelassen -> sofort zurücksetzen
      last_held_key = 0;
      hold_frames   = 0;
      if (kc_ram[0x01FD] == 0x08 || kc_ram[0x01FD] == 0x09 ||
          kc_ram[0x01FD] == 0x0A || kc_ram[0x01FD] == 0x0B || kc_ram[0x01FD] == 0x20) {
        kc_ram[0x01FD] = 0;
        kc_ram[0x01F8] &= ~0x01;
      }
    }

    while (cycles < target_cycles) {

      if (sound_stop_us != 0 && (int32_t)(micros() - sound_stop_us) >= 0) {
        sound_stop_us = 0;
        kc_tone0.enable(false);
        kc_tone1.enable(false);
      }

      // Kassetten-Nachlade-Hook für mehrteilige Programme (RST 28H mit UP 0x04 = ISRO / 0x05 = MBIN)
      if (tape_buf && tape_pos < tape_size && cpu.getPC() == 0x0028) {
        uint16_t sp      = cpu.readRegWord(Z80_SP);
        uint16_t ret_pc  = *(kc_ram + sp) | (*(kc_ram + sp + 1) << 8);
        uint8_t  up_num  = readByte(nullptr, ret_pc);

        if (up_num == 0x04 || up_num == 0x05) {
          uint8_t blk[128];
          bool is_last = false;
          // Zieladresse im CAOS-Kassettenpuffer (0x01F2/0x01F3 = IX+2/3)
          uint16_t dest = *(kc_ram + 0x01F2) | (*(kc_ram + 0x01F3) << 8);
          if (dest >= 0x0100 && dest <= 0xBF80 && readNextTapeBlock(blk, is_last)) {
            for (int b = 0; b < 128; b++) {
              *(kc_ram + dest + b) = *(blk + b);
            }
            uint16_t next_dest = dest + 128;
            *(kc_ram + 0x01F2) = next_dest & 0xFF;
            *(kc_ram + 0x01F3) = (next_dest >> 8) & 0xFF;
            uint16_t af = cpu.readRegWord(Z80_AF);
            cpu.writeRegWord(Z80_AF, af & ~0x0001); // Carry = 0 (OK)

            *(kc_ram + sp)     = (ret_pc + 1) & 0xFF;
            *(kc_ram + sp + 1) = ((ret_pc + 1) >> 8) & 0xFF;
            cpu.setPC(0x0000);
          }
        }
      }

      // Automatischer Bankswitch für 0xC000-Programme & Autostart-ROMs (z. B. TYPESTAR)
      bool has_c000_mod = c000_ram_mode;
      for (int i = 0; i < 4; i++) {
        if (user_slots[i].id_byte == 0x01 && (user_slots[i].ctrl & 0x01)) {
          has_c000_mod = true;
          break;
        }
      }

      if (has_c000_mod) {
        uint16_t pc = cpu.getPC();
        if (!c000_in_caos && (pc == 0x0028 || pc == 0xF003)) {
          // Modul/Programm ruft CAOS auf -> Rücksprungadresse merken & CAOS-C einschalten!
          uint16_t sp = cpu.readRegWord(Z80_SP);
          uint16_t ret_pc = kc_ram[sp] | (kc_ram[sp + 1] << 8);
          c000_return_pc = (pc == 0x0028) ? (ret_pc + 1) : ret_pc;
          c000_in_caos = true;
        } else if (c000_in_caos && pc == c000_return_pc) {
          // Rücksprung ins Programm/Modul -> Modul/RAM wieder einblenden!
          c000_in_caos = false;
        }
      }

      //int step_c = cpu.step();
      //cycles += step_c;
      //d004.stepCycles((step_c * 8) >> 2); // D004 läuft mit 4 MHz parallel!
      static int d004_batch = 0;

      int step_c = cpu.step();
      cycles += step_c;
      d004_batch += step_c;
      if (d004_batch >= 256 || cycles >= target_cycles) {
        d004.stepCycles((d004_batch * 9) >> 2);
        d004_batch = 0;
      }

    }

    cycle_debt = cycles - target_cycles;


    // 1. Regulärer 50-Hz-System-Tick (nur wenn CTC2-Interrupts aktiv sind)
    bool ctc2_irq_en = ((ctc.chn[2].control & 0x80) != 0);
    if (cpu.getIFF1() && ctc2_irq_en) {
      cpu.IRQ(ctc.chn[2].int_vector ? ctc.chn[2].int_vector : 0xEC);
    }
    bool shift_held = kb->isVKDown(fabgl::VK_LSHIFT) || kb->isVKDown(fabgl::VK_RSHIFT);
    if (shift_held) {
      *(kc_ram + 0x01F8) |= 0x10;
    } else {
      *(kc_ram + 0x01F8) &= ~0x10;
    }
    // Tondauer herunterzählen (50 Ticks = 1 Sekunde) und nach Ablauf abschalten
    if (sound_ticks_left > 0) {
      sound_ticks_left--;
      if (sound_ticks_left == 0 && !sound_infinite) {
        kc_tone0.enable(false);
        kc_tone1.enable(false);
      }
    }
    renderKC85Screen();

    // fps anzeigen---------------------------------
/*    static uint32_t dbg_ms = 0;
    static uint32_t dbg_frames = 0;
    static uint32_t dbg_kc_irq = 0;
    dbg_frames++;
    if (cpu.getIFF1() && ctc2_irq_en) dbg_kc_irq++;

    uint32_t now_ms = millis();
    if (now_ms - dbg_ms >= 1000) {
      Serial.printf("fps=%lu kc_irq=%lu io84=%02X\n",
                    (unsigned long)dbg_frames,
                    (unsigned long)dbg_kc_irq,
                    io84);
      dbg_frames = 0;
      dbg_kc_irq = 0;
      dbg_ms = now_ms;
    }*/
    // fps anzeigen---------------------------------


  }
}
