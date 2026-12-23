#pragma once
#include <Arduino.h>
#include <SD.h>

class KC85M052 {
  public:
    bool   enabled       = false;
    bool   sd_ok         = false;
    String cur_dir       = "/KC85/USB";
    bool   hex_mode      = false;
    bool   short_cmd_set = false;

    uint8_t* rx_buf      = nullptr;
    uint32_t rx_buf_size = 32768;
    uint16_t rx_head     = 0;
    uint16_t rx_tail     = 0;

    char     cmd_line[128];
    uint8_t  cmd_len = 0;

    File     active_file;
    bool     file_writing  = false;
    uint32_t pending_write = 0;

    uint8_t  pio_a_data  = 0xFF;
    uint8_t  pio_b_data  = 0xFF;
    uint8_t  prev_port_b = 0xFF;

    bool begin(bool sd_ready) {
      sd_ok         = sd_ready;
      enabled       = true;
      cur_dir       = "/KC85/USB";
      hex_mode      = false;
      short_cmd_set = false;
      rx_head = rx_tail = 0;
      cmd_len = 0;
      pending_write = 0;
      if (active_file) active_file.close();

      if (!rx_buf) {
        rx_buf = (uint8_t*)ps_malloc(rx_buf_size);
        if (!rx_buf) rx_buf = (uint8_t*)malloc(4096);
      }

      if (sd_ok && !SD.exists("/KC85/USB")) {
        SD.mkdir("/KC85/USB");
      }
      pushStr("\r\nVer 03.68VDAPF On-Line:\r\nDevice Detected P2\r\nNo Upgrade\r\nD:\\>\r");
      return true;
    }

    void pushByte(uint8_t b) {
      if (!rx_buf) return;
      uint16_t next = (rx_head + 1) % rx_buf_size;
      if (next != rx_tail) {
        rx_buf[rx_head] = b;
        rx_head = next;
      }
    }

    void pushStr(const char* s) {
      while (*s) pushByte((uint8_t)*s++);
    }

    inline bool hasRxData() const {
      return (rx_head != rx_tail);
    }

    uint8_t popRxByte() {
      if (!rx_buf || rx_head == rx_tail) return 0xFF;
      uint8_t b = rx_buf[rx_tail];
      rx_tail = (rx_tail + 1) % rx_buf_size;
      return b;
    }

    void pushShortPrompt() {
      if (short_cmd_set) pushStr(">\r");
      else               pushStr("D:\\>\r");
    }

    void pushError(const char* err) {
      pushStr(err);
      pushByte('\r');
      pushShortPrompt();
    }

    String resolvePath(const String& arg) {
      String clean = arg;
      clean.trim();

      // Eventuelle Vinculum-Zeitstempel (4 Byte nach Leerzeichen bei OPW) abschneiden!
      int sp = clean.indexOf(' ');
      if (sp > 0) clean = clean.substring(0, sp);

      // Steuerzeichen < 0x20 entfernen
      String safe = "";
      for (unsigned int i = 0; i < clean.length(); i++) {
        char c = clean[i];
        if ((uint8_t)c > 0x20 && c != ':' && c != '*' && c != '?' && c != '"' && c != '<' && c != '>' && c != '|') {
          safe += c;
        }
      }

      if (sd_ok && !SD.exists("/KC85/USB")) {
        SD.mkdir("/KC85/USB");
      }

      String base = safe.startsWith("/") ? ("/KC85/USB" + safe)
                    : (cur_dir + "/" + safe);
      if (SD.exists(base.c_str())) return base;

      // Fallback: Groß-/Kleinschreibung im aktuellen Ordner suchen
      String upper = safe;
      upper.toUpperCase();
      File dir = SD.open(cur_dir.c_str());
      if (dir && dir.isDirectory()) {
        File e;
        while ((e = dir.openNextFile())) {
          String n = String(e.name());
          int sl = n.lastIndexOf('/');
          if (sl >= 0) n = n.substring(sl + 1);
          String nu = n;
          nu.toUpperCase();
          if (nu == upper) {
            e.close();
            dir.close();
            return cur_dir + "/" + n;
          }
          e.close();
        }
        dir.close();
      }
      return base;
    }

    void processCommand() {
      cmd_line[cmd_len] = '\0';
      uint8_t raw0      = (cmd_len > 0) ? (uint8_t)cmd_line[0] : 0;
      uint8_t saved_len = cmd_len;
      cmd_len = 0;
/*
      Serial.printf("M052 CMD (len=%u): ", saved_len);
      for (uint8_t i = 0; i < saved_len; i++) Serial.printf("%02X ", (uint8_t)cmd_line[i]);
      Serial.printf("| '%s'\n", cmd_line);
*/
      String line = String(cmd_line);

      if (saved_len == 0) {
        pushShortPrompt();
        return;
      }

      // Echo-Synchronisation ('E' / 'e')
      if (saved_len == 1 && raw0 == 'E') {
        rx_head = rx_tail = 0; // Puffer zu Beginn einer neuen Sync-Sequenz leeren
        pushStr("E\r");
        return;
      }
      if (saved_len == 1 && raw0 == 'e') {
        pushStr("e\r");
        return;
      }

      // Modus-Umschaltung
      if (raw0 == 0x10 || line == "SCS") {
        rx_head = rx_tail = 0;
        short_cmd_set = true;
        pushShortPrompt();
        return;
      }
      if (raw0 == 0x11 || line == "ECS") {
        short_cmd_set = false;
        pushShortPrompt();
        return;
      }
      if (raw0 == 0x90 || line == "IPA") {
        hex_mode = false;
        pushShortPrompt();
        return;
      }
      if (raw0 == 0x91 || line == "IPH") {
        hex_mode = true;
        pushShortPrompt();
        return;
      }
      if (raw0 == 0x13 || line == "FWV") {
        pushStr("\rMAIN 03.68VDAPF\rRPRG 1.00R\r");
        pushShortPrompt();
        return;
      }

      // Opcode-Mapping (Short Command Set < 0x20 -> ASCII)
      String cmd = "";
      String arg = "";
      if (raw0 < 0x20) {
        if (saved_len > 2 && cmd_line[1] == ' ') arg = String(&cmd_line[2]);
        else if (saved_len > 1)                  arg = String(&cmd_line[1]);
        switch (raw0) {
          case 0x01: cmd = "DIR"; break;
          case 0x02: cmd = "CD";  break;
          case 0x06: cmd = "MKD"; break;
          case 0x07: cmd = "DLF"; break;
          case 0x08: cmd = "WRF"; break;
          case 0x09: cmd = "OPW"; break;
          case 0x0A: cmd = "CLF"; break;
          case 0x0B: cmd = "RDF"; break;
          case 0x0E: cmd = "OPR"; break;
          default:   pushShortPrompt(); return;
        }
      } else {
        line.trim();
        int sp = line.indexOf(' ');
        cmd = (sp >= 0) ? line.substring(0, sp) : line;
        arg = (sp >= 0) ? line.substring(sp + 1) : "";
        cmd.toUpperCase();
      }
      arg.trim();

      if (cmd == "DIR") {
        if (!sd_ok) {
          pushError("No Disk");
          return;
        }
        File dir = SD.open(cur_dir.c_str());
        if (!dir || !dir.isDirectory()) {
          pushError("Invalid");
          return;
        }

        if (arg.length() == 0) {
          pushByte('\r'); // WICHTIG: ML-Soft Terminal erwartet zwingend führendes CR vor der Dateiliste!
          File entry;
          while ((entry = dir.openNextFile())) {
            String name = String(entry.name());
            int sl = name.lastIndexOf('/');
            if (sl >= 0) name = name.substring(sl + 1);
            name.toUpperCase();

            int dot = name.indexOf('.');
            bool valid83 = !name.startsWith(".") && name != "SYSTEM VOLUME INFORMATION";
            if (valid83) {
              if (dot >= 0) valid83 = (dot <= 8 && (name.length() - dot - 1) <= 3);
              else          valid83 = (name.length() <= 8);
            }

            if (valid83) {
              pushStr(name.c_str());
              if (entry.isDirectory()) pushStr(" DIR");
              pushByte('\r');
            }
            entry.close();
          }
        } else {
          String p = resolvePath(arg);
          File f = SD.open(p.c_str(), FILE_READ);
          if (!f) {
            dir.close();
            pushError("Command Failed");
            return;
          }
          uint32_t sz = f.size();
          f.close();
          arg.toUpperCase();
          pushStr(arg.c_str());
          pushByte(' ');
          pushByte(sz & 0xFF);
          pushByte((sz >> 8) & 0xFF);
          pushByte((sz >> 16) & 0xFF);
          pushByte((sz >> 24) & 0xFF);
          pushByte('\r');
        }
        dir.close();
        pushShortPrompt();

      } else if (cmd == "CD") {
        if (arg == "..") {
          if (cur_dir != "/KC85/USB") {
            int sl = cur_dir.lastIndexOf('/');
            cur_dir = (sl > 5) ? cur_dir.substring(0, sl) : "/KC85/USB";
          }
          pushShortPrompt();
        } else if (arg == "/" || arg == "\\") {
          cur_dir = "/KC85/USB";
          pushShortPrompt();
        } else {
          String p = resolvePath(arg);
          File d = SD.open(p.c_str());
          if (d && d.isDirectory()) {
            d.close();
            cur_dir = p;
            pushShortPrompt();
          }
          else {
            if (d) d.close();
            pushError("Command Failed");
          }
        }

      } else if (cmd == "MKD") {
        if (SD.mkdir(resolvePath(arg).c_str())) pushShortPrompt();
        else pushError("Command Failed");

      } else if (cmd == "DLF" || cmd == "DLD") {
        String p = resolvePath(arg);
        if (SD.exists(p.c_str())) {
          SD.remove(p.c_str());
          SD.rmdir(p.c_str());
        }
        if (!SD.exists(p.c_str())) pushShortPrompt();
        else                       pushError("Command Failed");

      } else if (cmd == "OPR") {
        if (active_file) active_file.close();
        active_file = SD.open(resolvePath(arg).c_str(), FILE_READ);
        if (active_file && !active_file.isDirectory()) {
          file_writing = false;
          pushShortPrompt();
        }
        else {
          if (active_file) active_file.close();
          pushError("Command Failed");
        }

      } else if (cmd == "OPW") {
        if (active_file) active_file.close();
        String p = resolvePath(arg);
        if (SD.exists(p.c_str())) SD.remove(p.c_str());
        active_file = SD.open(p.c_str(), FILE_WRITE);
        if (active_file) {
          file_writing = true;
          pushShortPrompt();
        }
        else pushError("Command Failed");

      } else if (cmd == "CLF") {
        if (active_file) active_file.close();
        file_writing = false;
        pushShortPrompt();

      } else if (cmd == "RDF") {
        uint32_t cnt = 0;
        if (raw0 == 0x0B && saved_len >= 6) {
          cnt = ((uint32_t)(uint8_t)cmd_line[2] << 24) |
                ((uint32_t)(uint8_t)cmd_line[3] << 16) |
                ((uint32_t)(uint8_t)cmd_line[4] << 8)  |
                ((uint32_t)(uint8_t)cmd_line[5]);
        } else {
          cnt = strtoul(arg.c_str(), nullptr, hex_mode ? 16 : 10);
        }
        if (!active_file) {
          pushError("Command Failed");
          return;
        }
        for (uint32_t i = 0; i < cnt; i++) {
          int b = active_file.read();
          pushByte(b >= 0 ? (uint8_t)b : 0xFF);
        }
        pushShortPrompt();

      } else if (cmd == "WRF") {
        uint32_t cnt = 0;
        if (raw0 == 0x08 && saved_len >= 6) {
          cnt = ((uint32_t)(uint8_t)cmd_line[2] << 24) |
                ((uint32_t)(uint8_t)cmd_line[3] << 16) |
                ((uint32_t)(uint8_t)cmd_line[4] << 8)  |
                ((uint32_t)(uint8_t)cmd_line[5]);
        } else {
          cnt = strtoul(arg.c_str(), nullptr, hex_mode ? 16 : 10);
        }
        if (!active_file || !file_writing) {
          pushError("Command Failed");
          return;
        }
        if (cnt == 0) pushShortPrompt();
        else          pending_write = cnt;

      } else {
        pushShortPrompt();
      }
    }

    void writeToVinculum(uint8_t val) {
      if (pending_write > 0) {
        if (active_file) active_file.write(val);
        pending_write--;
        if (pending_write == 0) {
          if (active_file) active_file.flush();
          pushShortPrompt();
        }
        return;
      }

      if (cmd_len > 0 && ((uint8_t)cmd_line[0] == 0x0B || (uint8_t)cmd_line[0] == 0x08) && cmd_len < 6) {
        cmd_line[cmd_len++] = (char)val;
        return;
      }

      if (cmd_len == 0 && val == 0x0A) {
        return;
      }

      if (val == 0x0D) {
        processCommand();
      } else if (cmd_len < sizeof(cmd_line) - 1) {
        cmd_line[cmd_len++] = (char)val;
      }
    }
    uint8_t readIO(uint8_t port) {
      if (port == 0x2C) {
        return pio_a_data;
      }
      if (port == 0x2D) {
        uint8_t st = 0x1C;
        if (!hasRxData()) st |= 0x01;
        return st;
      }
      return 0xFF;
    }
    void writeIO(uint8_t port, uint8_t val) {
      if (port == 0x2C) {
        pio_a_data = val;
      } else if (port == 0x2D) {
        if ((prev_port_b & 0x04) && !(val & 0x04)) {
          pio_a_data = popRxByte();
        }
        if ((prev_port_b & 0x08) && !(val & 0x08)) {
          writeToVinculum(pio_a_data);
        }
        prev_port_b = val;
        pio_b_data  = val;
      }
    }
};
