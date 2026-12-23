#pragma once
#include <Arduino.h>
#include <SD.h>

class KC85GIDE {
  public:
    bool enabled = false;

    struct Drive {
      File     file;
      String   path;
      uint32_t offset        = 0;
      uint32_t total_sectors = 0;
      uint16_t cyls          = 560;
      uint8_t  heads         = 6;
      uint8_t  secs          = 26;
      bool     present       = false;
    } drv[2];

    struct VirtFile {
      String   sd_path;
      uint32_t size;
      uint16_t start_block;
      uint16_t block_count;
    };

    struct PendingWriteSec {
      uint16_t blk;
      uint32_t blkOff;
      uint8_t  data[512];
      bool     used;
    };

    struct VirtPart {
      bool             active    = false;
      String           base_dir;
      uint32_t         base_lba  = 0;
      uint32_t         end_lba   = 0;
      uint8_t*         dir       = nullptr; // 16 KB (512 Einträge à 32 Byte) im PSRAM
      VirtFile*        files     = nullptr; // Bis zu 128 Dateien
      int              file_cnt  = 0;
      PendingWriteSec* pending   = nullptr; // 256 Sektoren Schreibpuffer im PSRAM
    } vpart[2];

    uint8_t  reg_err    = 0x00;
    uint8_t  reg_scnt   = 0x00;
    uint8_t  reg_snum   = 0x00;
    uint16_t reg_cyl    = 0x0000;
    uint8_t  reg_sdh    = 0x00;
    uint8_t  reg_stat   = 0x50; // STATUS_SEEK_COMPLETE | STATUS_DRIVE_READY
    bool     reset_flag = false;

    uint8_t  sec_buf[512];
    int      buf_pos    = 512;
    bool     write_op   = false;
    uint32_t cur_lba    = 0;

    // RTC7242X Echtzeituhr
    uint8_t  rtc_regs[16]  = { 5, 2, 3, 2, 5, 1, 1, 2, 1, 1, 6, 2, 4, 0, 0, 0x04 };
    uint32_t rtc_base_sec  = 0;
    uint32_t rtc_set_ms    = 0;

    void addFolderEntries(VirtPart& vp, const char* folderPath, uint8_t userNum, uint16_t& nextBlock, int& dirIdx) {
      File dir = SD.open(folderPath);
      if (!dir || !dir.isDirectory()) return;

      File entry;
      while ((entry = dir.openNextFile()) && vp.file_cnt < 128 && dirIdx < 500) {
        if (entry.isDirectory()) {
          entry.close();
          continue;
        }
        String rawName = String(entry.name());
        int slash = rawName.lastIndexOf('/');
        if (slash >= 0) rawName = rawName.substring(slash + 1);

        if (rawName.startsWith(".")) {
          entry.close();
          continue;
        }

        uint32_t fsize = entry.size();
        String   fpath = String(folderPath) + "/" + rawName;
        entry.close();

        String upperName = rawName;
        upperName.toUpperCase();

        char name8[8], ext3[3];
        memset(name8, ' ', 8);
        memset(ext3,  ' ', 3);
        int dot = upperName.lastIndexOf('.');
        String base = (dot >= 0) ? upperName.substring(0, dot) : upperName;
        String ext  = (dot >= 0) ? upperName.substring(dot + 1) : "";
        for (int i = 0; i < 8 && i < (int)base.length(); i++) {
          char ch = base[i];
          name8[i] = (ch >= 0x21 && ch <= 0x7E) ? ch : '_';
        }
        for (int i = 0; i < 3 && i < (int)ext.length(); i++) {
          char ch = ext[i];
          ext3[i] = (ch >= 0x21 && ch <= 0x7E) ? ch : '_';
        }

        uint16_t blocks = (fsize == 0) ? 1 : (uint16_t)((fsize + 8191UL) / 8192UL);
        if (nextBlock + blocks > 2700) break;

        VirtFile& vf   = vp.files[vp.file_cnt++];
        vf.sd_path     = fpath;
        vf.size        = fsize;
        vf.start_block = nextBlock;
        vf.block_count = blocks;

        uint32_t remRecords = (fsize == 0) ? 1 : ((fsize + 127UL) / 128UL);
        uint16_t curBlk     = nextBlock;
        uint16_t remBlks    = blocks;
        uint8_t  extent     = 0;

        while (remBlks > 0 && dirIdx < 512) {
          uint8_t* de = vp.dir + (dirIdx * 32);
          memset(de, 0, 32);
          de[0] = userNum & 0x0F;
          memcpy(de + 1, name8, 8);
          memcpy(de + 9, ext3,  3);

          uint8_t  extBlks = (remBlks > 8) ? 8 : (uint8_t)remBlks;
          uint32_t extRecs = (remRecords > 512) ? 512 : remRecords;

          uint8_t logExts = (uint8_t)((extRecs + 127UL) / 128UL);
          uint8_t curEx   = extent + (logExts > 0 ? logExts - 1 : 0);
          de[12] = curEx & 0x1F;
          de[14] = (curEx >> 5) & 0x3F;
          uint8_t lastRc = (uint8_t)(extRecs - ((logExts > 0 ? logExts - 1 : 0) * 128UL));
          de[15] = (extRecs == 0) ? 0 : lastRc;

          for (int b = 0; b < extBlks; b++) {
            de[16 + b * 2]     = (curBlk + b) & 0xFF;
            de[16 + b * 2 + 1] = ((curBlk + b) >> 8) & 0xFF;
          }

          curBlk     += extBlks;
          remBlks    -= extBlks;
          remRecords  = (remRecords > extRecs) ? (remRecords - extRecs) : 0;
          extent     += 4;
          dirIdx++;
        }
        nextBlock += blocks;
      }
      dir.close();
    }

    bool mountVirtualPartition(int pIdx, const char* baseDir, uint32_t baseLba, uint32_t endLba) {
      if (pIdx < 0 || pIdx > 1) return false;
      VirtPart& vp = vpart[pIdx];

      if (!SD.exists(baseDir)) SD.mkdir(baseDir);
      if (!vp.dir)     vp.dir     = (uint8_t*)ps_malloc(16384);
      if (!vp.files)   vp.files   = new VirtFile[128];
      if (!vp.pending) vp.pending = (PendingWriteSec*)ps_calloc(256, sizeof(PendingWriteSec));
      if (!vp.dir || !vp.files || !vp.pending) return false;

      memset(vp.dir, 0xE5, 16384);
      memset(vp.pending, 0, 256 * sizeof(PendingWriteSec));
      vp.base_dir = String(baseDir);
      vp.base_lba = baseLba;
      vp.end_lba  = endLba;
      vp.file_cnt = 0;

      uint16_t nextBlock = 8; // Blöcke 0..7 = 64 KB Directory
      int      dirIdx    = 0;

      addFolderEntries(vp, baseDir, 0, nextBlock, dirIdx);
      for (int u = 1; u <= 15; u++) {
        char sub[48];
        snprintf(sub, sizeof(sub), "%s/%d", baseDir, u);
        addFolderEntries(vp, sub, (uint8_t)u, nextBlock, dirIdx);
      }

      vp.active = true;
      //Serial.printf("GIDE Virt-Part %c: (%s): %d Dateien\n", (pIdx == 0 ? 'C' : 'D'), baseDir, vp.file_cnt);
      return true;
    }

    VirtPart* findVirtPart(int d, uint32_t lba) {
      if (d != 0) return nullptr;
      for (int i = 0; i < 2; i++) {
        if (vpart[i].active && vpart[i].dir && lba >= vpart[i].base_lba && lba < vpart[i].end_lba) {
          return &vpart[i];
        }
      }
      return nullptr;
    }

    void loadSectorToBuf(int d, uint32_t lba) {
      cur_lba = lba;
      memset(sec_buf, 0xE5, 512);

      VirtPart* vp = findVirtPart(d, lba);
      if (vp) {
        if (lba < vp->base_lba + 32UL) {
          memcpy(sec_buf, vp->dir + ((lba - vp->base_lba) * 512UL), 512);
        } else if (lba >= vp->base_lba + 128UL) {
          uint32_t relSec = lba - vp->base_lba;
          uint16_t blk    = relSec / 16;
          uint32_t blkOff = (relSec % 16) * 512UL;

          for (int i = 0; i < vp->file_cnt; i++) {
            const VirtFile& vf = vp->files[i];
            if (blk >= vf.start_block && blk < (vf.start_block + vf.block_count)) {
              uint32_t filePos = ((uint32_t)(blk - vf.start_block) * 8192UL) + blkOff;
              memset(sec_buf, 0x1A, 512);
              if (filePos < vf.size) {
                File f = SD.open(vf.sd_path.c_str(), FILE_READ);
                if (f) {
                  f.seek(filePos);
                  size_t toRead = min((uint32_t)512, vf.size - filePos);
                  f.read(sec_buf, toRead);
                  f.close();
                }
              }
              break;
            }
          }
        }
        buf_pos  = 0;
        reg_stat = 0x58;
        return;
      }

      if (drv[d].present && drv[d].file && cur_lba < drv[d].total_sectors) {
        drv[d].file.seek(drv[d].offset + (cur_lba * 512UL));
        drv[d].file.read(sec_buf, 512);
      }
      buf_pos  = 0;
      reg_stat = 0x58;
    }

    void syncVirtDirSector(VirtPart& vp, uint32_t dirOff, const uint8_t* newSec) {
      auto extractCpmPath = [&](const uint8_t* de, char* outPath, size_t maxLen) {
        char fn[16];
        int p = 0;
        for (int i = 1; i <= 8 && (de[i] & 0x7F) != ' '; i++) fn[p++] = (char)(de[i] & 0x7F);
        if ((de[9] & 0x7F) != ' ') {
          fn[p++] = '.';
          for (int i = 9; i <= 11 && (de[i] & 0x7F) != ' '; i++) fn[p++] = (char)(de[i] & 0x7F);
        }
        fn[p] = '\0';
        if (de[0] == 0) snprintf(outPath, maxLen, "%s/%s", vp.base_dir.c_str(), fn);
        else            snprintf(outPath, maxLen, "%s/%u/%s", vp.base_dir.c_str(), de[0], fn);
      };

      for (int e = 0; e < 16; e++) {
        uint32_t entOff = dirOff + (e * 32);
        if (entOff >= 16384UL) break;

        uint8_t* oldDe       = vp.dir + entOff;
        const uint8_t* newDe = newSec + (e * 32);

        if (memcmp(oldDe, newDe, 32) == 0) continue;

        if (newDe[0] == 0xE5 && oldDe[0] <= 0x0F) {
          char oldPath[64];
          extractCpmPath(oldDe, oldPath, sizeof(oldPath));
          if (SD.exists(oldPath)) SD.remove(oldPath);

          for (int i = 0; i < vp.file_cnt; i++) {
            if (vp.files[i].sd_path.equalsIgnoreCase(oldPath)) {
              vp.files[i].size        = 0;
              vp.files[i].block_count = 0;
              break;
            }
          }
        } else if (newDe[0] <= 0x0F) {
          char fullPath[64];
          extractCpmPath(newDe, fullPath, sizeof(fullPath));

          if (newDe[0] > 0) {
            char subDir[48];
            snprintf(subDir, sizeof(subDir), "%s/%u", vp.base_dir.c_str(), newDe[0]);
            if (!SD.exists(subDir)) SD.mkdir(subDir);
          }

          if (oldDe[0] <= 0x0F && memcmp(oldDe + 1, newDe + 1, 11) != 0) {
            char oldPath[64];
            extractCpmPath(oldDe, oldPath, sizeof(oldPath));
            if (SD.exists(oldPath)) {
              if (SD.exists(fullPath)) SD.remove(fullPath);
              SD.rename(oldPath, fullPath);
            }
            for (int i = 0; i < vp.file_cnt; i++) {
              if (vp.files[i].sd_path.equalsIgnoreCase(oldPath)) {
                vp.files[i].sd_path = String(fullPath);
                break;
              }
            }
          }
          uint16_t logExt   = ((uint16_t)(newDe[14] & 0x3F) << 5) | (newDe[12] & 0x1F);
          uint32_t totalRec = ((uint32_t)logExt * 128UL) + newDe[15];
          uint32_t newSize  = totalRec * 128UL;
          uint16_t firstBlk = newDe[16] | ((uint16_t)newDe[17] << 8);
          uint16_t blkCnt   = 0;
          for (int b = 0; b < 8; b++) {
            uint16_t blk = newDe[16 + b * 2] | ((uint16_t)newDe[16 + b * 2 + 1] << 8);
            if (blk >= 8) blkCnt++;
          }
          int found = -1;
          for (int i = 0; i < vp.file_cnt; i++) {
            if (vp.files[i].sd_path.equalsIgnoreCase(fullPath)) {
              found = i;
              break;
            }
          }
          if (found < 0 && vp.file_cnt < 128) {
            found = vp.file_cnt++;
            vp.files[found].sd_path     = String(fullPath);
            vp.files[found].start_block = firstBlk;
            vp.files[found].block_count = blkCnt;
          }
          if (found >= 0) {
            if (firstBlk >= 8 && (vp.files[found].start_block == 0 || logExt < 4)) {
              vp.files[found].start_block = firstBlk;
            }
            uint16_t endBlk = 0;
            for (int b = 0; b < 8; b++) {
              uint16_t blk = newDe[16 + b * 2] | ((uint16_t)newDe[16 + b * 2 + 1] << 8);
              if (blk >= vp.files[found].start_block) {
                uint16_t span = (blk - vp.files[found].start_block) + 1;
                if (span > endBlk) endBlk = span;
              }
            }
            if (endBlk > vp.files[found].block_count) {
              vp.files[found].block_count = endBlk;
            }
            if (newSize > vp.files[found].size || logExt < 4) {
              vp.files[found].size = newSize;
            }
            if (!SD.exists(fullPath)) {
              File nf = SD.open(fullPath, FILE_WRITE);
              if (nf) nf.close();
            }
            if (vp.pending) {
              VirtFile& vf = vp.files[found];
              File f = SD.open(vf.sd_path.c_str(), "r+");
              if (!f) f = SD.open(vf.sd_path.c_str(), FILE_WRITE);
              if (f) {
                uint32_t curSize = f.size();
                for (int pIdx = 0; pIdx < 256; pIdx++) {
                  if (vp.pending[pIdx].used &&
                      vp.pending[pIdx].blk >= vf.start_block &&
                      vp.pending[pIdx].blk < (vf.start_block + vf.block_count)) {
                    uint32_t filePos = ((uint32_t)(vp.pending[pIdx].blk - vf.start_block) * 8192UL) + vp.pending[pIdx].blkOff;
                    if (curSize < filePos) {
                      f.seek(curSize);
                      uint32_t padLen = filePos - curSize;
                      uint8_t pad = 0x1A;
                      for (uint32_t k = 0; k < padLen; k++) f.write(&pad, 1);
                      curSize = filePos;
                    }
                    f.seek(filePos);
                    size_t toWrite = (filePos < vf.size) ? min((uint32_t)512, vf.size - filePos) : 512;
                    f.write(vp.pending[pIdx].data, toWrite);
                    if (filePos + toWrite > curSize) curSize = filePos + toWrite;
                    vp.pending[pIdx].used = false;
                  }
                }
                f.flush();
                f.close();
              }
            }
          }
        }
      }
      memcpy(vp.dir + dirOff, newSec, 512);
    }
    uint8_t readRtcReg(uint8_t r) {
      r &= 0x0F;
      if (r <= 0x05 && !(rtc_regs[0x0D] & 0x01)) {
        uint32_t total_sec = rtc_base_sec + ((millis() - rtc_set_ms) / 1000UL);
        uint8_t sec  = total_sec % 60;
        uint8_t min  = (total_sec / 60) % 60;
        uint8_t hour = (total_sec / 3600) % 24;
        rtc_regs[0] = sec % 10;
        rtc_regs[1] = sec / 10;
        rtc_regs[2] = min % 10;
        rtc_regs[3] = min / 10;
        rtc_regs[4] = hour % 10;
        rtc_regs[5] = hour / 10;
      }
      if (r == 0x0D) return rtc_regs[0x0D] & ~0x02;
      return rtc_regs[r] & 0x0F;
    }
    void writeRtcReg(uint8_t r, uint8_t val) {
      r &= 0x0F;
      uint8_t prev_d = rtc_regs[0x0D];
      rtc_regs[r] = val & 0x0F;
      if (r <= 0x05 || (r == 0x0D && (prev_d & 0x01) && !(val & 0x01))) {
        uint32_t sec  = (rtc_regs[1] & 0x07) * 10 + (rtc_regs[0] & 0x0F);
        uint32_t min  = (rtc_regs[3] & 0x07) * 10 + (rtc_regs[2] & 0x0F);
        uint32_t hour = (rtc_regs[5] & 0x03) * 10 + (rtc_regs[4] & 0x0F);
        rtc_base_sec  = hour * 3600UL + min * 60UL + sec;
        rtc_set_ms    = millis();
      }
    }
    bool mountDrive(int idx, const char* path) {
      if (idx < 0 || idx > 1) return false;
      if (drv[idx].file) drv[idx].file.close();
      drv[idx].present = false;
      if (!path) return false;
      File f = SD.open(path, "r+");
      if (!f || f.size() < 512) return false;
      uint32_t fsize      = f.size();
      uint32_t rem        = fsize % 512UL;
      uint32_t hdr_offset = (rem == 0x80 || rem == 0x100) ? rem : 0x00;
      uint32_t data_bytes = fsize - hdr_offset;
      drv[idx].file          = f;
      drv[idx].path          = String(path);
      drv[idx].offset        = hdr_offset;
      drv[idx].total_sectors = data_bytes / 512UL;
      if (drv[idx].total_sectors == 16384UL) {
        drv[idx].cyls  = 512;
        drv[idx].heads = 1;
        drv[idx].secs  = 32;
      } else if (idx == 0) {
        drv[idx].cyls  = 560;
        drv[idx].heads = 6;
        drv[idx].secs  = 26;
      } else {
        drv[idx].cyls  = 512;
        drv[idx].heads = 1;
        drv[idx].secs  = 32;
      }
      drv[idx].present = true;
      return true;
    }
    bool begin(bool sd_ok, const char* path0 = "/KC85/HD0.IMG", const char* path1 = "/KC85/HD1.IMG") {
      if (drv[0].file) drv[0].file.close();
      if (drv[1].file) drv[1].file.close();
      drv[0].present  = false;
      drv[1].present  = false;
      vpart[0].active = false;
      vpart[1].active = false;
      enabled         = false;
      if (!sd_ok) return false;
      bool vc = mountVirtualPartition(0, "/KC85/CPM_C", 156UL,   43680UL);
      bool vd = mountVirtualPartition(1, "/KC85/CPM_D", 43680UL, 87360UL);
      if (vc || vd) {
        drv[0].cyls          = 560;
        drv[0].heads         = 6;
        drv[0].secs          = 26;
        drv[0].total_sectors = 87360UL;
        drv[0].present       = true;
      } else {
        mountDrive(0, path0);
      }
      mountDrive(1, path1);
      enabled = (drv[0].present || drv[1].present);
      softReset();
      return enabled;
    }
    void softReset() {
      buf_pos  = 512;
      write_op = false;
      reg_scnt = 0;
      reg_snum = 0;
      reg_cyl  = 0;
      reg_sdh  = 0;
      reg_err  = 0;
      reg_stat = enabled ? 0x50 : 0x00;
    }
    int curDriveIdx() {
      return (reg_sdh >> 4) & 0x01;
    }
    uint32_t calcLBA(int d) {
      uint8_t  h = reg_sdh & 0x0F;
      uint16_t c = reg_cyl;
      uint8_t  s = reg_snum;
      if (h >= drv[d].heads || s < 1 || s > drv[d].secs) {
        return drv[d].total_sectors;
      }
      return ((uint32_t)c * drv[d].heads + h) * drv[d].secs + (s - 1);
    }
    bool stepNextSector(int d) {
      if (reg_scnt > 0) reg_scnt--;
      if (reg_scnt == 0) return false;
      reg_snum++;
      if (reg_snum > drv[d].secs) {
        reg_snum = 1;
        uint8_t h = (reg_sdh & 0x0F) + 1;
        if (h < drv[d].heads) {
          reg_sdh = (reg_sdh & 0xF0) | h;
        } else {
          reg_err  = 0x04;
          reg_stat = 0x51;
          return false;
        }
      }
      return true;
    }
    void buildIdentifySector(int d) {
      memset(sec_buf, 0, 512);
      auto putW = [&](int idx, uint16_t v) {
        sec_buf[idx * 2]     = v & 0xFF;
        sec_buf[idx * 2 + 1] = (v >> 8) & 0xFF;
      };
      putW(0, 0x015A);
      putW(1, drv[d].cyls);
      putW(3, drv[d].heads);
      putW(4, drv[d].secs * 512);
      putW(5, 512);
      putW(6, drv[d].secs);
      putW(21, 1);
      putW(60, drv[d].total_sectors & 0xFFFF);
      putW(61, (drv[d].total_sectors >> 16) & 0xFFFF);
      const char* model = (d == 0) ? "ST157A                                  "
                          : "KCemu Virtual HD                        ";
      for (int i = 0; i < 40; i += 2) {
        sec_buf[54 + i]     = model[i + 1];
        sec_buf[54 + i + 1] = model[i];
      }
      buf_pos  = 0;
      write_op = false;
      reg_stat = 0x58; // DRDY | DSC | DRQ
    }
    uint8_t readIO(uint16_t port) {
      if (!enabled) return 0xFF;
      uint8_t reg = port & 0x0F;
      int d = curDriveIdx();
      switch (reg) {
        case 0x05: return readRtcReg(port >> 8);
        case 0x06: return drv[d].present ? reg_stat : 0x00;
        case 0x07: return reg_sdh & 0x1F;
        case 0x08:
          if (buf_pos < 512) {
            uint8_t b = sec_buf[buf_pos++];
            if (buf_pos >= 512) {
              if (stepNextSector(d)) {
                loadSectorToBuf(d, calcLBA(d));
              } else {
                reg_stat = 0x50;
              }
            }
            return b;
          }
          return 0x00;
        case 0x09: return reg_err;
        case 0x0A: return reg_scnt;
        case 0x0B: return reg_snum;
        case 0x0C: return reg_cyl & 0xFF;
        case 0x0D: return (reg_cyl >> 8) & 0xFF;
        case 0x0E: return reg_sdh;
        case 0x0F: return drv[d].present ? reg_stat : 0x00;
      }
      return 0xFF;
    }
    void writeIO(uint16_t port, uint8_t val) {
      if (!enabled) return;
      uint8_t reg = port & 0x0F;
      int d = curDriveIdx();
      switch (reg) {
        case 0x05: writeRtcReg(port >> 8, val); break;
        case 0x06: {
            bool b = ((val & 0x04) != 0);
            if (b && !reset_flag) softReset();
            reset_flag = b;
            break;
          }
        case 0x08:
          if (write_op && buf_pos < 512) {
            sec_buf[buf_pos++] = val;
            if (buf_pos >= 512) {
              VirtPart* vp = findVirtPart(d, cur_lba);
              if (vp) {
                if (cur_lba < vp->base_lba + 32UL) {
                  syncVirtDirSector(*vp, (cur_lba - vp->base_lba) * 512UL, sec_buf);
                } else if (cur_lba >= vp->base_lba + 128UL) {
                  uint32_t relSec = cur_lba - vp->base_lba;
                  uint16_t blk    = relSec / 16;
                  uint32_t blkOff = (relSec % 16) * 512UL;
                  bool written = false;
                  for (int i = 0; i < vp->file_cnt; i++) {
                    VirtFile& vf = vp->files[i];
                    if (blk >= vf.start_block && blk < (vf.start_block + vf.block_count)) {
                      uint32_t filePos = ((uint32_t)(blk - vf.start_block) * 8192UL) + blkOff;
                      File f = SD.open(vf.sd_path.c_str(), "r+");
                      if (!f) f = SD.open(vf.sd_path.c_str(), FILE_WRITE);
                      if (f) {
                        uint32_t curSize = f.size();
                        if (curSize < filePos) {
                          f.seek(curSize);
                          uint32_t padLen = filePos - curSize;
                          uint8_t pad = 0x1A;
                          for (uint32_t k = 0; k < padLen; k++) f.write(&pad, 1);
                        }
                        f.seek(filePos);
                        f.write(sec_buf, 512);
                        f.flush();
                        f.close();
                      }
                      if (filePos + 512UL > vf.size) {
                        vf.size = filePos + 512UL;
                      }
                      written = true;
                      break;
                    }
                  }
                  if (!written && vp->pending) {
                    for (int p = 0; p < 256; p++) {
                      if (!vp->pending[p].used || (vp->pending[p].blk == blk && vp->pending[p].blkOff == blkOff)) {
                        vp->pending[p].blk    = blk;
                        vp->pending[p].blkOff = blkOff;
                        memcpy(vp->pending[p].data, sec_buf, 512);
                        vp->pending[p].used   = true;
                        break;
                      }
                    }
                  }
                }
              } else if (drv[d].present && drv[d].file && cur_lba < drv[d].total_sectors) {
                drv[d].file.seek(drv[d].offset + (cur_lba * 512UL));
                drv[d].file.write(sec_buf, 512);
                drv[d].file.flush();
              }
              if (stepNextSector(d)) {
                cur_lba  = calcLBA(d);
                buf_pos  = 0;
                reg_stat = 0x58;
              } else {
                write_op = false;
                reg_stat = 0x50;
              }
            }
          }
          break;
        case 0x0A: reg_scnt = val; break;
        case 0x0B: reg_snum = val; break;
        case 0x0C: reg_cyl  = (reg_cyl & 0xFF00) | val; break;
        case 0x0D: reg_cyl  = ((uint16_t)val << 8) | (reg_cyl & 0x00FF); break;
        case 0x0E: reg_sdh  = val; break;
        case 0x0F: execCommand(val); break;
      }
    }
    void execCommand(uint8_t cmd) {
      int d = curDriveIdx();
      reg_err  = 0x00;
      reg_stat = drv[d].present ? 0x50 : 0x00;
      buf_pos  = 512;
      write_op = false;
      if (!drv[d].present && cmd != 0x90) {
        reg_err  = 0x04;
        reg_stat = 0x01;
        return;
      }
      if (cmd == 0x90) { // Diagnostics
        reg_err = drv[1].present ? 0x01 : 0x81;
      } else if (cmd == 0x91) { // Set Drive Parameters (1:1 wie GIDE.java)
        if (reg_scnt > 0) {
          if (reg_cyl > 0) drv[d].cyls = reg_cyl;
          drv[d].heads         = (reg_sdh & 0x0F) + 1;
          drv[d].secs          = reg_scnt;
          drv[d].total_sectors = (uint32_t)drv[d].cyls * drv[d].heads * drv[d].secs;
        }
        reg_stat = 0x50;
      } else if (cmd == 0xEC) { // Identify Drive
        buildIdentifySector(d);
      } else if ((cmd & 0xF8) == 0x10) { // Recalibrate
        reg_cyl = 0;
      } else if ((cmd & 0xF0) == 0x70) { // Seek
        reg_stat = 0x50;
      } else if ((cmd & 0xF8) == 0x20) { // Read Sector
        loadSectorToBuf(d, calcLBA(d));
      } else if ((cmd & 0xF8) == 0x30) { // Write Sector
        cur_lba = calcLBA(d);
        if (drv[d].present && cur_lba < drv[d].total_sectors) {
          buf_pos  = 0;
          write_op = true;
          reg_stat = 0x58;
        } else {
          reg_err  = 0x04;
          reg_stat = 0x51;
        }
      }
    }
};
