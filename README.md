# KC85/4 Emulator für ESP32 (FabGL)

Emulator des DDR-Kleincomputers **KC85/4** (VEB Mikroelektronik „Wilhelm Pieck“ Mühlhausen) für ESP32-Boards mit PSRAM, VGA-Ausgang und PS/2-Tastatur auf Basis von FabGL. Neben dem Grundgerät mit CAOS 4.2 und HC-BASIC wird auch die Floppy-Disk-Basis **D004** inklusive zweiter Z80-CPU und SD-Karten-Diskimages unter **MicroDOS** emuliert.

## Features

- **CPU & Speicher:** Z80-CPU (`fabgl::Z80`) mit 50-Hz-Taktung (ca. 1,77 MHz Originalgeschwindigkeit, per `F5` auf Turbo umschaltbar), 64 KB Arbeitsspeicher, 64 KB Bildspeicher (IRM in 4 Bänken à 16 KB) sowie CAOS-C, CAOS-E und BASIC-ROM im PSRAM.
- **Video:** VGA-Ausgabe (`VGA_400x300_60Hz`, aktiver Bereich `320×256` Pixel über `VGA16Controller`) mit 16 Vordergrund- und 8 Hintergrundfarben, HIRES-Modus und Attribut-Blinken.
- **Audio:** 2-Kanal-Tongenerator über CTC Kanal 0/1 sowie 1-Bit-PIO-Sound über DAC an `GPIO 25`.
- **Tastatur:** PS/2-Tastatur mit deutschem Layout, Caps-Lock-Umschaltung (`GROSS` / `klein`) und Repeat-Timing für Spiel- und Cursortasten.
- **Modulschächte (`0x10`, `0x14`, `0x18`, `0x1C`):** Interaktiver Slot-Manager (`F4`) mit Unterstützung für 8K/16K/256K-ROM-Module (inkl. Autostart-Kennung `0x01`, z. B. M033) sowie 16K/64K/128K/256K-RAM-Module (`M022`, `M011`, `M036`, `M032`).
- **Dateilader & Speichern (SD-Karte):** Laden von `.KCC`, `.SSS`, `.KCB`, `.ROM` und mehrteiligen Kassetten-Containern aus `/KC85` (`F12`) sowie Speichern von BASIC-Programmen als `.SSS` (`F11` im SD-Menü).
- **Floppy-Disk-Basis D004 (`D004.h`):** Parallele 4-MHz-Z80-CPU, 1-KB-Koppel-RAM, CTC, Select-/Input-Gates (`Port 0xF4` / `0xF6`), `µPD765`-FDC-Emulation und direkter Lese-/Schreibzugriff auf `.IMG`-Diskimages auf der SD-Karte (getestet mit CAOS 4.2 und MicroDOS).
- **Hex-Monitor (`F9`):** Live-Speicheransicht und -Editor für KC85/4 und D004 inklusive Anzeige der Z80-Register (`PC`, `SP`, `AF`, `BC`, `DE`, `HL`, `IX`, `IY`) und der Schaltregister (`pio_a`, `io84`, `io86`).

## Hardware & Pinbelegung

Getestet auf ESP32-Boards mit PSRAM (z. B. Olimex ESP32-SBC-FabGL / TTGO VGA32):

| Funktion | Pin / Schnittstelle |
| --- | --- |
| VGA-Ausgang | FabGL `VGA16Controller` Standardbelegung |
| PS/2-Tastatur | FabGL `PS2Preset::KeyboardPort0` |
| Audio (DAC1) | `GPIO 25` |
| SD-Karte `CS` | `GPIO 13` (HSPI) |
| SD-Karte `MOSI` | `GPIO 12` (HSPI) |
| SD-Karte `MISO` | `GPIO 35` (HSPI) |
| SD-Karte `SCK` | `GPIO 14` (HSPI) |

## SD-Karten-Struktur

Lege auf einer FAT32-formatierten SD-Karte den Ordner `/KC85` an und kopiere die benötigten ROM-Dateien hinein (ROMs sind nicht Teil dieses Repositories):

```text
/KC85/
├── CAOS42E.ROM     # 8 KB System-ROM (0xE000–0xFFFF)
├── CAOS42C.ROM     # 4 KB System-ROM (0xC000–0xDFFF)
├── BASIC.ROM       # 8 KB HC-BASIC-ROM (0xC000–0xDFFF)
├── WORK.IMG        # Diskimage für D004-Laufwerk 0 (MicroDOS)
└── ...             # Eigene .KCC, .SSS, .KCB und .ROM Dateien
```

## Bedienung & Tastenkürzel

| Taste | Funktion |
| --- | --- |
| `F1` – `F3` | KC85-Funktionstasten |
| `F4` | Modulschacht-Manager öffnen (RAM-Module einstecken / auswerfen) |
| `F5` | Geschwindigkeit umschalten (Original `1,77 MHz` / Turbo) |
| `F6` | ESP32-Neustart (`ESP.restart()`) |
| `F8` | Sound ein-/ausschalten (`GPIO 25`) |
| `F9` | Hex-Monitor öffnen (`D` wechselt zwischen KC85/4 und D004, `G` Goto, `E` Edit) |
| `F10` / `Shift+F10` | Warmstart / Kaltstart (Hard-Reset) |
| `F12` | SD-Karten-Menü öffnen (`Enter` laden, `F11` BASIC-Programm als `.SSS` speichern) |
| `Caps Lock` | Dauerhaft zwischen `GROSS` und `klein` umschalten |
| `Esc` / `Shift+Esc` | KC85 `BRK` (`0x03`) / `STOP` (`0x13`) |
| `Backspace` | KC85 `CLR` (`0x01`) |
| `Delete` | KC85 `DEL` (`0x1F`) |

### D004 & MicroDOS starten

1. Stelle sicher, dass `/KC85/WORK.IMG` auf der SD-Karte liegt.
2. Starte den KC85/4 mit CAOS 4.2 und blende das D004-System per `SWITCH FC C5` (inkl. Koppel-RAM) ein.
3. Starte den Bootvorgang über das D004-ROM (`JUMP FC` bzw. `FC J`).

## Bekannte Einschränkungen

- **Einzellaufwerk-Mapping unter MicroDOS:** Die D004-Emulation verwaltet zwar bis zu 4 Laufwerks-Slots über `Port 0xF6`, getestete MicroDOS-Bootdisks sprechen standardmäßig jedoch nur das physikalische Laufwerk `0` (`latch = 0x11`) an (`A:` ist die RAM-Disk, `B:` und `C:` greifen auf logische Bereiche von Laufwerk `0` zu).
- **Framerate bei aktiver D004:** Weil beide Z80-CPUs und das VGA-Rendering im Single-Core-Betrieb laufen, liegt die Bildrate bei aktiver D004-Emulation typischerweise bei ca. `25–31 fps`, während das Grundgerät ohne D004 volle `50 fps` erreicht.
- **Kein GIDE / Festplatten-Support:** Die optionalen GIDE-Ports (`0x00..0x0F`) auf der D004-Seite sind derzeit nicht implementiert.

## Abhängigkeiten

- Arduino-ESP32 Board-Paket (mit aktiviertem **PSRAM** im Board-Menü)
- `FabGL` (`fabgl.h`, `emudevs/Z80.h`, `devdrivers/soundgen.h`)
- `chips` (`chips_common.h`, `z80pio.h`, `z80ctc.h`) sowie die zugehörige `D004.h` im Sketch-Ordner

## Lizenz & Hinweise

Der Emulator-Quellcode steht unter der **MIT-Lizenz** (siehe `LICENSE`). Die Original-ROMs (`CAOS42E.ROM`, `CAOS42C.ROM`, `BASIC.ROM`) sowie Diskimages unterliegen den jeweiligen Rechten ihrer Urheber und müssen separat bereitgestellt werden.
