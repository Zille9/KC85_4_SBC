# KC85/4 Emulator für ESP32 (FabGL)

Emulator des DDR-Kleincomputers **KC85/4** (VEB Mikroelektronik „Wilhelm Pieck“ Mühlhausen) für ESP32-Boards mit PSRAM, VGA-Ausgang und PS/2-Tastatur auf Basis von FabGL. Neben dem Grundgerät mit CAOS 4.2 und HC-BASIC werden die Floppy-Disk-Basis **D004** (inklusive zweiter Z80-CPU, **MicroDOS** und optionaler **D008** 1-MB-RAM-Floppy), das **GIDE**-Festplatteninterface, das **M052** USB-Modul sowie die **M003** V.24-Schnittstelle emuliert.

![Screenshot](Screenshots/CAOS.jpg?raw=true)
![Screenshot](Screenshots/BOULDER.jpg?raw=true)
![Screenshot](Screenshots/MICRODOS.jpg?raw=true)
![Screenshot](Screenshots/KC_DEMO.jpg?raw=true)
![Screenshot](Screenshots/TEXOR.jpg?raw=true)
![Screenshot](Screenshots/USB.jpg?raw=true)
![Screenshot](Screenshots/CPM.jpg?raw=true)
## Features

- **CPU & Speicher:** Z80-CPU (`fabgl::Z80`) mit driftfreier 50-Hz-Taktung (`1,77 MHz` Originalgeschwindigkeit, im Systemmenü auf `4,00 MHz` Turbo umschaltbar), `64 KB` Arbeitsspeicher, `64 KB` Bildspeicher (IRM in 4 Bänken à 16 KB), `64 KB` internes RAM8 sowie CAOS-C, CAOS-E und BASIC-ROM im Flash/PSRAM.
- **Video:** VGA-Ausgabe (`VGA_400x300_60Hz`, aktiver Bereich `320×256` Pixel über `VGA16Controller`) mit Rasterstrahl-Synchronisation, 16 Vordergrund- und 8 Hintergrundfarben, HIRES-Modus und Attribut-Blinken.
- **Audio:** 2-Kanal-Tongenerator über CTC Kanal 0/1 über DAC an `GPIO 25`.
- **Tastatur:** PS/2-Tastatur mit deutschem Layout, Caps-Lock-Umschaltung (`GROSS` / `klein`) und Autorepeat-Timing für Spiel- und Cursortasten.
- **Alle 6 Modulschächte (`08`, `0C`, `10`, `14`, `18`, `1C`):** Interaktives Systemmenü (`F10`) zur freien Bestückung mit `16K` (`M022`), `64K` (`M011`), `128K` (`M036`) und `256K` (`M032`) RAM-Modulen sowie `8K`/`16K`/`256K`-ROM-Modulen (inkl. Autostart-Kennung `0x01`, z. B. `M033` in Schacht `08`).
- **D004 Floppy-Disk-Basis (`D004.h`):** Parallele 4-MHz-Z80-CPU, 1-KB-Koppel-RAM, CTC, Select-/Input-Gates (`Port 0xF4` / `0xF6`), `µPD765`-FDC-Emulation, dynamischer Diskettenwechsel (`.IMG` / `.DSK`) über das Systemmenü sowie optionale `1 MB` **D008**-RAM-Floppy (`Lazy Allocation` im PSRAM).
- **GIDE-Festplatteninterface (`GIDE.h`):** Vollständige ATA/IDE-Emulation (`Ports 0x50..0x5F` bzw. `0x00..0x0F` auf dem D004-Bus) inkl. `RTC7242X`-Echtzeituhr, Unterstützung für `.IMG`-Festplattenimages sowie direkte Einbindung von SD-Kartenordnern als virtuelle CP/M-Laufwerke **`C:`** (`/KC85/CPM_C`) und **`D:`** (`/KC85/CPM_D`).
- **M052 USB-Host (`M052.h`):** Emulation des VNC1L-USB-Controllers (`Ports 0x2C..0x2F`) für `UDIR`, `ULAD`, `USAV` sowie das interaktive Terminal – der Ordner `/KC85/USB` auf der SD-Karte dient dabei direkt als virtueller USB-Stick.
- **M003 V.24-Drucker & PC-Terminal (`M003.h`):** Emulation der Z80-DART-Schnittstelle (`Ports 0x08..0x0F`) mit automatischer DDR-Umlaut-Konvertierung (`Ä, Ö, Ü, ä, ö, ü, ß` nach UTF-8) gleichzeitig an den USB-Serial-Port (`57600` Baud) und in `/KC85/DRUCKER.TXT`.
- **SD-Karten-Menü (`F12`) & Text-Export:** Alphabetisch sortierter Dateibrowser für `/KC85` mit `Bild-Auf` / `Bild-Ab`, Laden von `.KCC`, `.SSS`, `.KCB`, `.ROM`, `.TXT` und mehrteiligen Kassetten-Containern, Speichern von BASIC-Programmen als `.SSS` (`S`) sowie UTF-8-Text-Export (`T`) aus BASIC oder TEXOR.
- **Persistente Start-Konfiguration (`/KC85/CONFIG.INI`):** Speichern der kompletten Hardware- und Schachtkonfiguration per Taste `W` im Systemmenü (`F10`) und automatisches Wiederherstellen beim Einschalten.
- **Hex-Monitor (`F9`):** Live-Speicheransicht und -Editor für KC85/4 und D004 inklusive Anzeige der Z80-Register (`PC`, `SP`, `AF`, `BC`, `DE`, `HL`, `IX`, `IY`) und Schaltregister (`pio_a`, `io84`, `io86`).

## Hardware & Pinbelegung

Getestet auf ESP32-Boards mit PSRAM (z. B. Olimex ESP32-SBC-FabGL / TTGO VGA32):

| Funktion | Pin / Schnittstelle |
| --- | --- |
| VGA-Ausgang | FabGL `VGA16Controller` Standardbelegung |
| PS/2-Tastatur | FabGL `PS2Preset::KeyboardPort0` |
| Audio (DAC1) | `GPIO 25` |
| SD-Karte `CS` | `GPIO 13` (HSPI) |
| SD-Karte `MOSI` | `GPIO 12` (HSPI) |
| SD-Karte `MISO` | `GPIO 35` (HSPI, `GPIO 2` bei TTGO VGA32) |
| SD-Karte `SCK` | `GPIO 14` (HSPI) |
| V.24 / Drucker | USB-Serial (`57600` Baud) + `/KC85/DRUCKER.TXT` |

## SD-Karten-Struktur

Lege auf einer FAT32-formatierten SD-Karte den Ordner `/KC85` an:

```text
/KC85/
├── CONFIG.INI          # Gespeicherte Start-Konfiguration (über F10 -> W)
├── MICRODOS.IMG        # Standard-Diskimage für D004-Laufwerk A:
├── HD0.IMG             # Optionales GIDE-Festplattenimage
├── DRUCKER.TXT         # Automatische Druckerausgabe (M003 V.24)
├── ROMS/               # Modul-ROMs für das Systemmenü
│   ├── M052.ROM        # ROM für M052 USB-Host
│   ├── GIDE.ROM        # ROM für GIDE-Festplatte
│   └── ...             # Weitere .ROM-Module (z. B. TEXOR, FORTH, M033)
├── USB/                # Virtueller USB-Stick für das Modul M052
├── CPM_C/              # Virtuelles GIDE-CP/M-Laufwerk C: (inkl. Unterordner 1..15)
├── CPM_D/              # Virtuelles GIDE-CP/M-Laufwerk D: (inkl. Unterordner 1..15)
└── ...                 # Eigene .KCC, .SSS, .KCB und .TXT Dateien
```

## Bedienung & Tastenkürzel

| Taste | Funktion |
| --- | --- |
| `F1` – `F3` | KC85-Funktionstasten |
| `F8` | Screenshot-Funktion - erstellt einen Screenshot des aktuellen Bildschirms im BMP-Format |
| `F9` | Hex-Monitor öffnen (`D`: KC85/D004 wechseln, `G`: Goto, `E`: Edit, `Bild-Auf`/`Ab`: Blättern) |
| `F10` | **System- & Hardware-Menü** öffnen (siehe unten) |
| `F11` / `Shift+F11` | Warmstart / Kaltstart (Hard-Reset) |
| `F12` | **SD-Karten-Menü** öffnen (`Enter`: Laden, `S`: als `.SSS` speichern, `T`: Text als `.TXT` exportieren) |
| `Caps Lock` | Dauerhaft zwischen `GROSS` und `klein` umschalten |
| `Esc` / `Shift+Esc` | KC85 `BRK` (`0x03`) / `STOP` (`0x13`) |
| `Backspace` | KC85 `CLR` (`0x01`) unter CAOS / `0x7F` unter MicroDOS/CP/M |
| `Delete` | KC85 `DEL` (`0x1F`) |

### System- & Hardware-Menü (`F10`)

- **Schächte `08` bis `1C`:**
  - `1`: `16K RAM (M022)` einstecken
  - `6`: `64K RAM (M011)` einstecken
  - `2`: `256K RAM (M032)` einstecken
  - `L`: `.ROM`-Modul aus `/KC85/ROMS` in den gewählten Schacht stecken
  - `Del` / `Backspace`: Modul auswerfen (bzw. internes BASIC / RAM8 ausschalten)
  - `Enter`: Auf leerem Schacht `08` bzw. `0C` internes BASIC-ROM bzw. `64K RAM8` umschalten
- **Hardware & System:**
  - `Enter`: `Sound`, `Floppy (D004)`, `GIDE-HD`, `Takt (1,77 / 4,00 MHz)`, `Disk A:`-Auswahl, `Drucker (M003)` und `M052 USB` ein-/ausschalten
  - `W`: Aktuelle Hardware- & Schachtkonfiguration in `/KC85/CONFIG.INI` speichern
  - `R` / `Shift+R`: Warmstart / Kaltstart ausführen

### D004 & MicroDOS / CP/M starten

1. Im Systemmenü (`F10`) `FLOPPY: EIN` wählen (und ggf. unter `DISK A:` das gewünschte `.IMG`/`.DSK` einlegen).
2. In CAOS 4.2 den Bootvorgang über das D004-ROM starten (`JUMP FC` bzw. `J FC`).
3. Alternativ kann reines RAM-CP/M (`CPM4.KCC`) direkt über `F12` gestartet werden (benötigt ein `64K RAM`-Modul in Schacht `10`).

## Abhängigkeiten

- Arduino-ESP32 Board-Paket (mit aktiviertem **PSRAM** im Board-Menü)
- `FabGL` (`fabgl.h`, `emudevs/Z80.h`, `devdrivers/soundgen.h`)
- `chips` (`chips_common.h`, `z80pio.h`, `z80ctc.h`, `upd765.h`)
- Projekt-Header im Sketch-Ordner: `kc85_roms.h`, `D004.h`, `GIDE.h`, `M003.h`, `M052.h`

## Lizenz & Hinweise

Der Emulator-Quellcode steht unter der **MIT-Lizenz** (siehe `LICENSE`).
