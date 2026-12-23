#pragma once
#include <Arduino.h>
#include <SD.h>
#include "fabgl.h"
#include "emudevs/Z80.h"
#include "z80ctc.h"
#include "kc85_roms.h"
#include "GIDE.h"
extern KC85GIDE gide;

#ifndef Z80_IORQ
#define Z80_IORQ (1ULL << 26)
#define Z80_RD   (1ULL << 27)
#define Z80_WR   (1ULL << 28)
#define Z80_SET_DATA(p, d) { p = ((p & ~0xFF0000ULL) | (((uint64_t)(d) & 0xFF) << 16)); }
#define Z80_GET_DATA(p)    ((uint8_t)((p >> 16) & 0xFF))
#endif

#define CHIPS_IMPL
#include "upd765.h"

class KC85D004 {
  public:
    bool enabled       = false; // Ist D004-Systembus aktiv?
    uint8_t ctrl_byte  = 0x00;  // Schacht 0xFC Steuerbyte: Bit 0=ROM, Bit 2=Kopplung, Bit 5=E000/C000
    uint8_t latch_f4   = 0x00;  // KC-Port 0xF4: Bit 0=Run, Bit 1=NMI, Bit 2=Reset
    uint8_t d004_f4_latch = 0x00; // Ausgangsport 0xF4 der D004-CPU
    bool d004_ready_ff = false; // Flipflop: D004 meldet "Bereit / Daten im Koppel-RAM"
    bool cpu_running   = false; // Läuft die D004-Z80-CPU?

    const uint8_t* rom_boot = D004_rom; // 8 KB D004-ROM (KC-Seite)

    uint8_t* ram          = nullptr; // 64 KB D004-RAM (0x0000..0xFBFF dRAM + 0xFC00..0xFFFF Koppel-RAM)
    uint8_t* koppel_ram   = nullptr; // Zeiger auf ram + 0xFC00 (1 KB gemeinsames Koppel-RAM)
    uint8_t* d008_ramdisk = nullptr; // Optionales 1 MB D008-RAM-Floppy (wird erst bei Nutzung im PSRAM angelegt)
    uint8_t  d008_rameb   = 0x00;    // Port 0x10: Bit 0 = Ein/Aus, Bits 7..1 = 16-KB-Ebene
    uint8_t  d008_clk     = 0x01;    // Port 0x12 / 0x11: Takt-Rückmeldung

    fabgl::Z80 cpu;
    z80ctc_t   ctc;
    upd765_t   fdc;

    int      selected_drive   = -1; // -1 = keins, 0 = A:, 1 = B:
    File     disk_file[2];
    bool     disk_inserted[2] = { false, false };
    int      cur_track[2]     = { 0, 0 };
    int      cur_side[2]      = { 0, 0 };
    int      cur_sector[2]    = { 1, 1 };
    int      sec_size_code[2] = { 3, 3 };   // 3 = 1024 Bytes (800 KB), 1 = 256 Bytes (320 KB)
    int      secs_per_trk[2]  = { 5, 5 };   // 5 Sektoren/Spur (800 KB) oder 16 (320 KB)
    uint8_t  sec_buf[1024];
    int      sec_pos          = 0;
    int      sec_len          = 1024;
    bool     sec_dirty        = false;
    int      active_drive     = 0;
    int      active_side      = 0;
    int      active_track     = 0;
    int      active_sector    = 1;

    uint8_t  select_latch     = 0x00; // Port 0xF6 (Drive Select / Motor / Side)
    bool     fdc_irq          = false;
    uint32_t idx_counter      = 0;

    String   disk_path[2];
    uint32_t disk_size[2]        = { 0, 0 };
    uint32_t disk_base_offset[2] = { 0, 0 };

    // --- FDC Callbacks ---
    static int cbSeekTrack(int drive, int track, void* ud) {
      KC85D004* self = (KC85D004*)ud;
      if (self->selected_drive >= 0 && self->selected_drive <= 1) {
        drive = self->selected_drive;
      }
      if (drive < 0 || drive > 1 || !self->disk_inserted[drive]) {
        return UPD765_RESULT_NOT_READY;
      }
      if (track < 0) track = 0;
      if (track > 79) track = 79;
      self->cur_track[drive] = track;
      self->fdc_irq = true;
      return UPD765_RESULT_SUCCESS;
    }

    static int cbSeekSector(int drive, int side, upd765_sectorinfo_t* info, void* ud) {
      KC85D004* self = (KC85D004*)ud;
      if (self->selected_drive >= 0 && self->selected_drive <= 1) {
        drive = self->selected_drive;
      }
      if (drive < 0 || drive > 1 || !self->disk_inserted[drive] || !self->disk_file[drive]) {
        return UPD765_RESULT_NOT_READY;
      }
      self->flushSector();
      self->fdc_irq = false;

      self->active_drive    = drive;
      self->active_side     = side & 1;
      self->active_track    = info->c;
      self->active_sector   = info->r;
      self->cur_side[drive] = side & 1;

      int sec_bytes = 128 << (info->n & 0x07);
      if (sec_bytes > 1024) sec_bytes = 1024;
      int spt = (sec_bytes == 256) ? 16 : ((sec_bytes == 512) ? 9 : 5);
      self->sec_size_code[drive] = info->n;
      self->secs_per_trk[drive]  = spt;

      int r = info->r;
      if (r < 1 || r > spt) return UPD765_RESULT_NOT_FOUND;

      uint32_t lba    = ((uint32_t)(info->c * 2 + (side & 1)) * (uint32_t)spt) + (uint32_t)(r - 1);
      uint32_t offset = self->disk_base_offset[drive] + (lba * (uint32_t)sec_bytes);
      if (offset + (uint32_t)sec_bytes > self->disk_size[drive]) {
        return UPD765_RESULT_NOT_FOUND;
      }
      self->disk_file[drive].seek(offset);
      if (self->disk_file[drive].read(self->sec_buf, sec_bytes) != (size_t)sec_bytes) {
        return UPD765_RESULT_NOT_FOUND;
      }
      self->sec_len   = sec_bytes;
      self->sec_pos   = 0;
      self->sec_dirty = false;
      info->physical_track = self->cur_track[drive];
      return UPD765_RESULT_SUCCESS;
    }

    static int cbRead(int drive, int side, void* ud, uint8_t* out_data) {
      KC85D004* self = (KC85D004*)ud;
      if (self->selected_drive >= 0 && self->selected_drive <= 1) {
        drive = self->selected_drive;
      }
      if (drive < 0 || drive > 1 || !self->disk_inserted[drive]) return UPD765_RESULT_NOT_READY;

      if (self->sec_pos >= self->sec_len) {
        self->fdc.sector_info.r++;
        if (self->fdc.sector_info.r > self->fdc.fifo[6]) {
          if (self->fdc.fifo[0] & 0x80) {
            self->fdc.sector_info.r = 1;
            if ((self->fdc.sector_info.h & 1) == 0) {
              self->fdc.sector_info.h = 1;
              self->fdc.st[0] |= 0x04;
            } else {
              self->fdc.sector_info.h = 0;
              self->fdc.sector_info.c++;
              self->cur_track[drive] = self->fdc.sector_info.c;
              self->fdc.st[0] &= ~0x04;
            }
          } else {
            self->fdc_irq = true;
            return UPD765_RESULT_END_OF_SECTOR;
          }
        }
        int next_side = self->fdc.sector_info.h & 1;
        int res = cbSeekSector(drive, next_side, &self->fdc.sector_info, ud);
        if (res != UPD765_RESULT_SUCCESS) {
          self->fdc_irq = true;
          return res;
        }
      }

      *out_data = self->sec_buf[self->sec_pos++];

      if (self->sec_pos >= self->sec_len && self->fdc.sector_info.r >= self->fdc.fifo[6]) {
        bool mt_more = ((self->fdc.fifo[0] & 0x80) != 0) && ((self->fdc.sector_info.h & 1) == 0);
        if (!mt_more) {
          self->fdc_irq = true;
          upd765_tc(&self->fdc);
        }
      }
      return UPD765_RESULT_SUCCESS;
    }

    static int cbWrite(int drive, int side, void* ud, uint8_t data) {
      KC85D004* self = (KC85D004*)ud;
      if (self->selected_drive >= 0 && self->selected_drive <= 1) {
        drive = self->selected_drive;
      }
      if (drive < 0 || drive > 1 || !self->disk_inserted[drive]) return UPD765_RESULT_NOT_READY;

      if (self->sec_pos >= self->sec_len) {
        self->flushSector();
        self->fdc.sector_info.r++;
        if (self->fdc.sector_info.r > self->fdc.fifo[6]) {
          if (self->fdc.fifo[0] & 0x80) {
            self->fdc.sector_info.r = 1;
            if ((self->fdc.sector_info.h & 1) == 0) {
              self->fdc.sector_info.h = 1;
              self->fdc.st[0] |= 0x04;
            } else {
              self->fdc.sector_info.h = 0;
              self->fdc.sector_info.c++;
              self->cur_track[drive] = self->fdc.sector_info.c;
              self->fdc.st[0] &= ~0x04;
            }
          } else {
            self->fdc_irq = true;
            return UPD765_RESULT_END_OF_SECTOR;
          }
        }
        int next_side = self->fdc.sector_info.h & 1;
        int res = cbSeekSector(drive, next_side, &self->fdc.sector_info, ud);
        if (res != UPD765_RESULT_SUCCESS) {
          self->fdc_irq = true;
          return res;
        }
      }

      self->sec_buf[self->sec_pos++] = data;
      self->sec_dirty = true;

      bool mt_more = ((self->fdc.fifo[0] & 0x80) != 0) && ((self->fdc.sector_info.h & 1) == 0);
      if (self->sec_pos >= self->sec_len && self->fdc.sector_info.r >= self->fdc.fifo[6] && !mt_more) {
        self->flushSector();
        self->fdc_irq = true;
        upd765_tc(&self->fdc);
      }
      return UPD765_RESULT_SUCCESS;
    }

    static int cbTrackInfo(int drive, int side, void* ud, upd765_sectorinfo_t* out_info) {
      KC85D004* self = (KC85D004*)ud;
      if (self->selected_drive >= 0 && self->selected_drive <= 1) {
        drive = self->selected_drive;
      }
      if (drive < 0 || drive > 1 || !self->disk_inserted[drive]) return UPD765_RESULT_NOT_READY;
      out_info->physical_track = self->cur_track[drive];
      out_info->c   = self->cur_track[drive];
      out_info->h   = side & 1;
      out_info->r   = 1;
      out_info->n   = self->sec_size_code[drive];
      out_info->st1 = 0;
      out_info->st2 = 0;
      return UPD765_RESULT_SUCCESS;
    }

    static void cbDriveInfo(int drive, void* ud, upd765_driveinfo_t* out_info) {
      KC85D004* self = (KC85D004*)ud;
      if (self->selected_drive >= 0 && self->selected_drive <= 1) {
        drive = self->selected_drive;
      }
      memset(out_info, 0, sizeof(upd765_driveinfo_t));
      if (drive >= 0 && drive <= 1 && self->disk_inserted[drive]) {
        out_info->physical_track = self->cur_track[drive];
        out_info->sides          = 2;
        out_info->head           = self->cur_side[drive];
        out_info->ready          = true;
      }
    }

    void flushSector() {
      if (sec_dirty && active_drive >= 0 && active_drive <= 1 && disk_inserted[active_drive]) {
        int spt = secs_per_trk[active_drive];
        uint32_t lba = ((uint32_t)(active_track * 2 + active_side) * (uint32_t)spt)
                       + (uint32_t)(active_sector - 1);
        uint32_t offset = disk_base_offset[active_drive] + (lba * (uint32_t)sec_len);
        if (offset + (uint32_t)sec_len <= disk_size[active_drive]) {
          if (disk_file[active_drive]) disk_file[active_drive].close();
          File wf = SD.open(disk_path[active_drive].c_str(), "r+");
          if (wf) {
            wf.seek(offset);
            wf.write(sec_buf, sec_len);
            wf.close();
          }
          disk_file[active_drive] = SD.open(disk_path[active_drive].c_str(), FILE_READ);
        }
        sec_dirty = false;
      }
    }
    // --- D004-Z80 Speicher- & I/O-Callbacks ---
    static int d004ReadByte(void* ctx, int addr) {
      KC85D004* s = (KC85D004*)ctx;
      uint16_t a = addr & 0xFFFF;
      if ((s->d008_rameb & 0x01) && s->d008_ramdisk && a >= 0x8000 && a < 0xC000) {
        uint8_t bank = (s->d008_rameb >> 1) & 0x3F;
        return s->d008_ramdisk[((uint32_t)bank << 14) + (a - 0x8000)];
      }
      return s->ram[a];
    }
    static void d004WriteByte(void* ctx, int addr, int val) {
      KC85D004* s = (KC85D004*)ctx;
      uint16_t a = addr & 0xFFFF;
      uint8_t  v = val & 0xFF;
      if ((s->d008_rameb & 0x01) && s->d008_ramdisk && a >= 0x8000 && a < 0xC000) {
        uint8_t bank = (s->d008_rameb >> 1) & 0x3F;
        s->d008_ramdisk[((uint32_t)bank << 14) + (a - 0x8000)] = v;
        return;
      }
      s->ram[a] = v;
    }
    static int d004ReadWord(void* ctx, int addr) {
      KC85D004* s = (KC85D004*)ctx;
      uint16_t a = addr & 0xFFFF;
      return s->ram[a] | (s->ram[(uint16_t)(a + 1)] << 8);
    }
    static void d004WriteWord(void* ctx, int addr, int val) {
      KC85D004* s = (KC85D004*)ctx;
      uint16_t a = addr & 0xFFFF;
      s->ram[a] = val & 0xFF;
      s->ram[(uint16_t)(a + 1)] = (val >> 8) & 0xFF;
    }
    static int d004ReadIO(void* ctx, int address) {
      KC85D004* s = (KC85D004*)ctx;
      uint8_t port = address & 0xFF;
      // GIDE-Ports (0x00..0x0F auf D004-Bus)
      if ((port & 0xF0) == 0x00) {
        return gide.enabled ? gide.readIO(address & 0xFFFF) : 0x00;
      }
      // D008 V1.0 / V2.0 Ports (0x10..0x17)
      if (port == 0x10) return s->d008_rameb;
      if (port == 0x11) return s->d008_clk & 0x03;
      if (port >= 0x12 && port <= 0x17) return 0x00;
      // 0xF0: FDC Status | 0xF1: FDC Data
      if (port == 0xF0 || port == 0xF1) {
        uint64_t pins = UPD765_CS | UPD765_RD;
        if (port & 0x01) pins |= UPD765_A0;
        pins = upd765_iorq(&s->fdc, pins);
        if (port == 0xF1) s->fdc_irq = false;
        return UPD765_GET_DATA(pins);
      }
      // 0xF2 / 0xF3: DAK-FDC (Pseudodisk-DMA-Lesen)
      if (port == 0xF2 || port == 0xF3) {
        uint64_t pins = UPD765_CS | UPD765_A0 | UPD765_RD;
        pins = upd765_iorq(&s->fdc, pins);
        s->fdc_irq = false;
        return UPD765_GET_DATA(pins);
      }
      // 0xF4: Input-Gate (Bit 7=DRQ, Bit 6=INT, Bit 5=RDY, Bit 4=IDX)
      if (port == 0xF4) {
        uint8_t st = 0xDF;
        int d = (s->selected_drive >= 0 && s->selected_drive <= 1) ? s->selected_drive : (s->fdc.fifo[1] & 0x03);
        if (d >= 0 && d < 2 && s->disk_inserted[d]) {
          st |= 0x20;
          if (((++s->idx_counter) & 0x1F) == 0) st &= ~0x10;
        }
        if (s->fdc.phase == UPD765_PHASE_EXEC) st &= ~0x80;
        if (s->fdc_irq || s->fdc.phase == UPD765_PHASE_RESULT) st &= ~0x40;
        return st;
      }
      // 0xF8: TC-FDC (Terminal Count beim Lesen auslösen)
      if (port == 0xF8) {
        s->flushSector();
        upd765_tc(&s->fdc);
        s->fdc_irq = true;
        return 0xFF;
      }
      // 0xFC..0xFF: D004-CTC
      if ((port & 0xFC) == 0xFC) {
        uint64_t pins = Z80CTC_CE | Z80_IORQ;
        if (port & 0x01) pins |= Z80CTC_CS0;
        if (port & 0x02) pins |= Z80CTC_CS1;
        pins |= Z80_RD;
        pins = z80ctc_tick(&s->ctc, pins);
        return Z80_GET_DATA(pins);
      }
      return 0xFF;
    }
    static void d004WriteIO(void* ctx, int address, int value) {
      KC85D004* s = (KC85D004*)ctx;
      uint8_t val  = value & 0xFF;
      uint8_t port = address & 0xFF;
      // GIDE-Ports (0x00..0x0F auf D004-Bus)
      if ((port & 0xF0) == 0x00) {
        if (gide.enabled) gide.writeIO(address & 0xFFFF, val);
        return;
      }
      // D008 RAM-Floppy (wird nur im PSRAM angelegt, wenn tatsächlich eingeschaltet)
      if (port == 0x10) {
        if ((val & 0x01) && !s->d008_ramdisk) {
          s->d008_ramdisk = (uint8_t*)ps_calloc(64, 0x4000);
        }
        s->d008_rameb = val;
        return;
      }
      if (port == 0x11 || port == 0x12) {
        s->d008_clk = val;
        return;
      }
      if (port >= 0x13 && port <= 0x17) return;
      // 0xF0 / 0xF1: FDC Command/Data
      if (port == 0xF0 || port == 0xF1) {
        uint64_t pins = UPD765_CS | UPD765_WR;
        if (port & 0x01) pins |= UPD765_A0;
        UPD765_SET_DATA(pins, val);
        upd765_iorq(&s->fdc, pins);
        return;
      }
      // 0xF2 / 0xF3: DAK-FDC (Pseudodisk-DMA-Schreiben)
      if (port == 0xF2 || port == 0xF3) {
        uint64_t pins = UPD765_CS | UPD765_A0 | UPD765_WR;
        UPD765_SET_DATA(pins, val);
        upd765_iorq(&s->fdc, pins);
        return;
      }
      if (port == 0xF4) {
        uint8_t prev = s->d004_f4_latch;
        s->d004_f4_latch = val;
        if (!(prev & 0x01) && (val & 0x01)) s->d004_ready_ff = true;
        if (val & 0x02)                      s->d004_ready_ff = false;
        return;
      }
      if (port == 0xF6 || port == 0xF7) {
        s->flushSector();
        s->select_latch   = val;
        s->selected_drive = -1;
        for (int i = 0; i < 4; i++) {
          if (val & (1 << i)) {
            s->selected_drive = i;
            break;
          }
        }
        return;
      }
      // 0xF8: TC-FDC (Terminal Count)
      if (port == 0xF8) {
        s->flushSector();
        upd765_tc(&s->fdc);
        s->fdc_irq = true;
        return;
      }
      // 0xFC..0xFF: D004-CTC
      if ((port & 0xFC) == 0xFC) {
        uint64_t pins = Z80CTC_CE | Z80_IORQ;
        if (port & 0x01) pins |= Z80CTC_CS0;
        if (port & 0x02) pins |= Z80CTC_CS1;
        pins |= Z80_WR;
        Z80_SET_DATA(pins, val);
        z80ctc_tick(&s->ctc, pins);
        return;
      }
    }
    bool begin(bool sd_ok) {
      if (!ram) ram = (uint8_t*)ps_calloc(1, 0x10000);
      if (!ram) return false;
      d008_rameb = 0x00;
      koppel_ram = ram + 0xFC00;
      enabled = (rom_boot != nullptr);
      upd765_desc_t desc = {};
      desc.seektrack_cb  = cbSeekTrack;
      desc.seeksector_cb = cbSeekSector;
      desc.read_cb       = cbRead;
      desc.write_cb      = cbWrite;
      desc.trackinfo_cb  = cbTrackInfo;
      desc.driveinfo_cb  = cbDriveInfo;
      desc.user_data     = this;
      upd765_init(&fdc, &desc);
      z80ctc_init(&ctc);
      cpu.setCallbacks(this, d004ReadByte, d004WriteByte, d004ReadWord, d004WriteWord, d004ReadIO, d004WriteIO);
      reset();
      return enabled;
    }
    void reset() {
      ctrl_byte   = 0x00;
      latch_f4    = 0x00;
      cpu_running = false;
      fdc_irq     = false;
      upd765_reset(&fdc);
      z80ctc_init(&ctc);
      cpu.reset();
    }
    bool mountDisk(int drive, const char* path) {
      if (drive < 0 || drive > 1) return false;
      flushSector();
      if (disk_file[drive]) disk_file[drive].close();
      disk_inserted[drive] = false;
      File f = SD.open(path, FILE_READ);
      if (!f) return false;
      size_t fsize = f.size();
      if (fsize < 163840) {
        f.close();
        return false;
      }
      uint8_t sig0[4] = { 0 };
      f.seek(0x0000);
      f.read(sig0, 4);
      uint32_t base_off = 0x0000;
      if (!(sig0[0] == 'S' && sig0[1] == 'Y' && sig0[2] == 'S' && sig0[3] == 'L')) {
        if ((fsize % 1024UL) == 0x0100) base_off = 0x0100;
        else if ((fsize % 1024UL) >= 0x0400 || fsize == 820224UL) base_off = 0x0400;
      }
      f.seek(base_off);
      disk_file[drive]        = f;
      disk_path[drive]        = String(path);
      disk_size[drive]        = fsize;
      disk_base_offset[drive] = base_off;
      disk_inserted[drive]    = true;
      cur_track[drive]        = 0;
      cur_side[drive]         = 0;
      return true;
    }
    // --- KC85-Buszugriffe (Speicher & Ports 0xF0..0xF4) ---
    bool kcReadMem(uint16_t addr, uint8_t& out_val) {
      if (!enabled || !(ctrl_byte & 0x01)) return false;
      uint16_t rom_base = (ctrl_byte & 0x20) ? 0xE000 : 0xC000;
      if (addr >= rom_base && addr < (uint32_t)rom_base + 0x2000) {
        out_val = rom_boot[addr - rom_base];
        return true;
      }
      return false;
    }
    uint8_t kcReadIO(uint16_t full_addr) {
      uint8_t port = full_addr & 0xFF;
      uint8_t hi   = (full_addr >> 8) & 0xFF;
      if (!enabled) return 0xFF;
      if (port == 0xF4) {
        uint8_t st = (latch_f4 & 0x3E) | (cpu_running ? 0x01 : 0x00);
        if (d004_ready_ff) st |= 0x80;
        return st;
      }
      if (!(ctrl_byte & 0x04)) return 0xFF;
      if (port >= 0xF0 && port <= 0xF3) {
        uint16_t offset = ((uint16_t)(port - 0xF0) << 8) | hi;
        return koppel_ram[offset];
      }
      return 0xFF;
    }
    void kcWriteIO(uint16_t full_addr, uint8_t val) {
      uint8_t port = full_addr & 0xFF;
      uint8_t hi   = (full_addr >> 8) & 0xFF;
      if (!enabled) return;
      if (port == 0xF4) {
        uint8_t prev = latch_f4;
        latch_f4 = val;
        if (!(prev & 0x01) && (val & 0x01)) {
          cpu.reset();
          cpu.setPC(0xFC00);
          cpu_running = true;
        }
        if (!(prev & 0x02) && (val & 0x02)) {
          cpu.NMI();
        }
        return;
      }
      if (!(ctrl_byte & 0x04)) return;
      if (port >= 0xF0 && port <= 0xF3) {
        uint16_t offset = ((uint16_t)(port - 0xF0) << 8) | hi;
        koppel_ram[offset] = val;
        return;
      }
    }
    // --- D004-CPU-Schritte ausführen (4 MHz) ---
    int stepCycles(int d004_target_cycles) {
      if (!enabled || !cpu_running) return 0;
      static int  ctc3_cycles     = 0;
      static bool ctc_irq_pending = false;
      bool ch3_timer_irq = ((ctc.chn[3].control & 0xC0) == 0x80);
      int c = 0;
      while (c < d004_target_cycles) {
        uint16_t pc = cpu.getPC();
        if (ram[pc] == 0xED && ram[(uint16_t)(pc + 1)] == 0x4D) {
          ctc_irq_pending = false;
        }
        int sc = cpu.step();
        c += sc;
        if (ch3_timer_irq) {
          ctc3_cycles += sc;
          if (ctc3_cycles >= 65536) {
            ctc3_cycles -= 65536;
            if (!ctc_irq_pending && cpu.getIFF1()) {
              ctc_irq_pending = true;
              cpu.IRQ(ctc.chn[3].int_vector);
            }
          }
        } else {
          ctc3_cycles     = 0;
          ctc_irq_pending = false;
        }
      }
      return c;
    }
};
