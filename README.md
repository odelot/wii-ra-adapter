# wii-ra-adapter

**RetroAchievements on original Wii hardware — and on the Wii U in Wii mode — for both Wii and GameCube games, with no PC, no emulator and no game patching.**

The wii-ra-adapter is an ESP32-S3 firmware. The board plugs into one of the Wii's **USB ports** with a plain USB cable. It connects to your Wi-Fi, logs into [RetroAchievements](https://retroachievements.org), and runs the official [rcheevos](https://github.com/RetroAchievements/rcheevos) client — while the Wii, ~60 times per second, streams snapshots of the running game's RAM to it over USB. Achievements pop on real hardware, on real discs/backups, in real time.

> **🆕 USB is now the default connection.** Earlier versions plugged the board into the GameCube **memory card slot**, which meant a memory card connector, soldering, or a custom PCB. The USB link needs **none of that**: an off-the-shelf ESP32-S3 dev board and a USB cable are the whole adapter. 

This is the Wii/GameCube member of a family of adapters that started with the [nes-ra-adapter](https://github.com/odelot/nes-ra-adapter).

> **⚠️ Early release** — this is a very early version of the project. It already works, and you can have a lot of fun with achievements popping on real hardware today, but occasional errors and rough edges are expected. We count on the community to help test it — if something breaks, a bit of patience and an [issue](../../issues) report (or a message on [Discord](https://discord.gg/6eYGq7NNfF)) go a long way.

> **🆕 Wii U support (v0.0.5).** The adapter now also works on the **Wii U's vWii** (Wii mode), with its own release package. See [Wii U (vWii)](#wii-u-vwii).

> **This repository is the distribution point**: releases here bundle the binaries of **all four projects** needed for a working setup (ESP32 firmware + WiiFlow Lite + d2x cIOS + Nintendont), in **one package per console** (Wii or Wii U).

## The four projects

Getting achievements working on an unmodified game requires cooperating software in three places: the loader (PowerPC), the memory server (ARM/Starlet, running next to the game), and the brain (ESP32). Four projects cover both consoles:

| Project | Runs on | Role |
|---|---|---|
| **wii-ra-adapter** (this repo) | ESP32-S3 | The brain. Wi-Fi + RetroAchievements login, runs `rc_client`, decides which memory addresses to watch, evaluates achievements every frame, hosts a live web dashboard. |
| **[WiiFlow Lite (fork)](https://github.com/odelot/WiiFlow_Lite)** | Wii (PowerPC loader) | The front end for **Wii games**. Detects the adapter, computes the game's RA hash on-console, performs the `LOAD_GAME` handshake before booting, injects the VBlank hook + trophy overlay, and offers RA settings (including adapter credential reset). |
| **[d2x cIOS (fork)](https://github.com/odelot/d2x-cios)** | Wii (ARM/Starlet, IOS) | The memory server for **Wii games**: a new `ra-module` inside the custom IOS. Every VBlank it reads the watched addresses from game RAM (MEM1/MEM2), ships a snapshot to the ESP32 over USB, and relays unlock events (LED blink + on-screen trophy). |
| **[Nintendont (fork)](https://github.com/odelot/Nintendont)** | Wii (ARM/Starlet, kernel) | The equivalent for **GameCube games**: an `ra_module` inside the Nintendont kernel. Computes the GC RA hash from the disc/ISO, does the handshake and the per-frame snapshot loop itself — loader, memory server and celebration (LED + overlay) all in one place. |

All four talk the same compact binary protocol ([`gc_ra_protocol.h`](main/gc_ra_protocol.h)), and the ESP32 firmware is console-agnostic: it identifies the game by its RA hash and lets the console side worry about where the bytes live. The protocol is the same over USB and over the memory card bus — only the wire changes.

## How it works

```
                        Wii console                                ESP32-S3 dev board
 ┌─────────────────────────────────────────────────┐             ┌────────────────────────────────┐
 │  PowerPC (game, unmodified)                     │             │  Core 1 (realtime)             │
 │   └─ VBlank hook: frame counter + trophy        │  USB cable  │   ├─ USB device (TinyUSB)      │
 │                                                 │             │   └─ rc_client_do_frame()      │
 │  ARM "Starlet" (runs beside the game)           │◄───────────►│                                │
 │   ├─ Wii games: ra-module inside d2x cIOS       │  snapshots  │  Core 0 (network)              │
 │   └─ GC games:  ra_module inside Nintendont     │   events    │   ├─ Wi-Fi + HTTPS to RA       │
 │      (reads game RAM every VBlank)              │             │   └─ web dashboard (wii-ra.local) │
 └─────────────────────────────────────────────────┘             └────────────────────────────────┘
```

1. **Boot** — the loader (WiiFlow for Wii games, Nintendont for GC games) finds the adapter on USB (`IDENTIFY`), computes the game's RetroAchievements MD5 hash on-console, and sends `LOAD_GAME`.
2. **Load** — the ESP32 fetches the achievement set from the RA servers, compiles the list of memory addresses the achievements reference, and hands the console a **watchlist**.
3. **Play** — every VBlank the Starlet-side module reads the watched bytes straight out of the running game's RAM and sends a **snapshot**. The USB controller moves it by DMA while the game keeps running, so the console spends about 0.06 ms per frame on it. Snapshots are queued on the ESP32 so no frame is lost, and each one is fed to `rc_client_do_frame()`, exactly like an emulator would with direct memory access.
4. **Unlock** — when an achievement triggers, the ESP32 submits it to RetroAchievements and sends an event back: the disc-slot LED blinks and a trophy indicator is drawn on screen. Connected browsers get a live toast via WebSocket.

The tricky part — achievements that chase **pointer chains** through RAM — is handled by a chain-descriptor table: the ESP32 compiles every eligible pointer chain into a flat table the console fetches once per game, so the console *walks the chains itself* in fresh RAM each frame and no round-trips are wasted resolving moved pointers. The watchlist also grows/shrinks incrementally at runtime, kept replica-consistent on both sides by sequence numbers.

### Wii games vs GameCube games

| | Wii games | GameCube games |
|---|---|---|
| Loader / handshake | WiiFlow Lite (before the IOS reload) | Nintendont kernel (background thread, game already running) |
| Memory server | `ra-module` in the d2x cIOS (`d2x-v999-usb`) | `ra_module` in the Nintendont kernel |
| RA hash | Computed on-console from the WBFS/ISO image (`rc_hash_wii_disc` port), with a game-ID fallback table on the ESP32 | Computed in-kernel from the disc/image (`rc_hash_gamecube` algorithm) |
| Frame sync | Gecko C0 VBlank hook injected by WiiFlow increments a MEM1 frame counter the ra-module polls (timer fallback if absent) | The kernel hooks the game's own video-retrace counter, so each snapshot is taken right after a vertical retrace (59.94 Hz NTSC / 50 Hz PAL), like an emulator frame |

## Hardware

An **ESP32-S3 dev board with 8 MB of octal PSRAM** and a **native USB port** — for example the **ESP32-S3-DevKitC-1 N8R8 or N16R8** — plus a USB cable to the Wii. Nothing else: no soldering, no connector, no case.

The DevKitC has two USB-C connectors: **`USB`** (the chip's native USB — this one goes to the Wii) and **`UART`** (a serial bridge, used for the debug log). Either can be used for flashing.

<center>
<img src="images/esp32s3-devkit.png" width="50%" alt="Compact XIAO ESP32S3 adapter PCB">
</center>

Two firmware builds are provided, differing only in the PSRAM clock:

| Build | PSRAM | Use it when |
|---|---|---|
| `esp32-s3-devkit-usb-psram120` | 120 MHz | **Try this one first** — it is the faster one |
| `esp32-s3-devkit-usb-psram80` | 80 MHz | Your board boot-loops with the 120 MHz build (see below) |

Running the PSRAM at 120 MHz needs a flash chip with "high performance mode" support in ESP-IDF, and boards sold under the same name ship with different flash chips. If your board can't do it, it keeps rebooting and its 115200-baud boot log ends with `High performance mode of this flash model hasn't been supported` — flash the 80 MHz build instead. Both builds work on 8 MB and 16 MB boards.

The **Seeed XIAO ESP32S3** (used by the memory card PCB) is **not distributed** in this release. Its flash chip limits it to 80 MHz, and a USB build for it has not been tested yet.

## Getting Started

The full path from a stock Wii to achievements popping on screen. **On a Wii U**, follow the same steps but read [Wii U (vWii)](#wii-u-vwii) first: steps 2 and 3 are different there.

> **⚠️ Download the package for YOUR console.** Each release has two packages: **`wii-ra-adapter-vX.Y.Z-wii.zip`** for the original Wii and **`wii-ra-adapter-vX.Y.Z-wiiu.zip`** for the Wii U. They carry **different cIOS installers**: the Wii one builds the cIOS from Wii IOS files, the vWii one from vWii IOS files. [wii.hacks.guide](https://wii.hacks.guide/cios) warns that installing a Wii IOS on the vWii, or a vWii IOS on a Wii, *"will likely brick your console"*. Never copy the Wii package to a Wii U SD card, or the other way around.

1. [What you need](#what-you-need)
2. [Flash the ESP32-S3 firmware](#1-flash-the-esp32-s3-firmware)
3. [Softmod your Wii](#2-softmod-your-wii)
4. [Install the RA cIOS](#3-install-the-ra-cios)
5. [Copy the loaders](#4-copy-the-loaders)
6. [Turn the adapter on for the first time](#5-turn-the-adapter-on-for-the-first-time)
7. [Enable RetroAchievements in the loaders and play](#6-enable-retroachievements-in-the-loaders-and-play)

### What you need

- An **original Wii (RVL-001)** or a **Wii U** (in Wii mode, see [Wii U (vWii)](#wii-u-vwii)). The Wii Family Edition (RVL-101) has USB ports too but has not been tested yet.
- An SD card for the Wii.
- An **ESP32-S3 dev board with 8 MB octal PSRAM and native USB**, e.g. ESP32-S3-DevKitC-1 N8R8 or N16R8 (see [Hardware](#hardware)).
- 2 **USB cables** from the board's `USB` connectors to 2 Wii USB ports (USB-A to USB-C for the DevKitC).
- A [RetroAchievements](https://retroachievements.org) account.
- A **2.4 GHz Wi-Fi network** (the ESP32 does not support 5 GHz-only networks).

### 1. Flash the ESP32-S3 firmware

1. Download the package for your console from the [Releases](../../releases) section and open `firmware/esp32-s3-devkit-usb-psram120/` (the 120 MHz build). The firmware is the same in both packages.
2. Install [esptool](https://docs.espressif.com/projects/esptool/en/latest/esp32s3/installation.html) (already present if you use the Arduino IDE or ESP-IDF).
3. Connect the board to your computer and identify its COM port (e.g. `COM11` on Windows, `/dev/ttyACM0` on Linux, `ls /dev/cu.*` on Mac OSX etc).
4. From the folder with the three `.bin` files, run (adjust the port):

```
esptool --chip esp32s3 --port COM11 --baud 460800 --before default_reset --after hard_reset write_flash --flash_mode dout --flash_freq 80m --flash_size 8MB 0x0 bootloader.bin 0x8000 partition-table.bin 0x10000 wii-ra-adapter.bin
```

5. Check that it boots: open a serial monitor at **250000 baud** on the `UART` port — you should see the adapter's log (a banner ending in `-usb-psram120M`). If the board instead keeps rebooting and, at **115200 baud**, the log ends with `High performance mode of this flash model hasn't been supported`, use the 80 MHz build from `firmware/esp32-s3-devkit-usb-psram80/` — note it uses `--flash_mode dio`:

```
esptool --chip esp32s3 --port COM11 --baud 460800 --before default_reset --after hard_reset write_flash --flash_mode dio --flash_freq 80m --flash_size 8MB 0x0 bootloader.bin 0x8000 partition-table.bin 0x10000 wii-ra-adapter.bin
```

### 2. Softmod your Wii

The adapter requires a softmodded Wii with the Homebrew Channel. If yours isn't modded yet, follow [wii.hacks.guide](https://wii.hacks.guide/) — it is the best, safest resource. If you already have the Homebrew Channel, you can skip this step. **Wii U:** see [Wii U (vWii)](#wii-u-vwii) instead.

### 3. Install the RA cIOS

> **Wii U:** do not follow this step, it is for the original Wii only. Use the vWii installer as described in [Wii U (vWii)](#wii-u-vwii).

Wii games need the custom d2x cIOS with the `ra-module`, in its **USB build: `d2x-v999-usb`**. This installs into slots **248–251** only; your stock IOS and system menu are untouched. (If you already use slots 248–251 for another cIOS setup, note that these will be overwritten — the bundled WiiFlow expects exactly these slots. If you installed `d2x-v999-test` for the memory card version before, reinstall over it.)

1. Make a backup of the `apps` folder on your Wii SD card.
2. Copy the contents of the `sd-card/` folder of the **Wii package** (`wii-ra-adapter-vX.Y.Z-wii.zip`) to the root of the SD card (this includes the `d2x-cios-installer` app used below, plus the loaders from step 4).
3. Insert the SD card in the Wii, open the **Homebrew Channel** and launch **d2x-cios-installer**.
4. Read the terms and press any button to continue.
5. Install **four** cIOS, one for each row of this table, using: *Select cIOS:* `d2x-v999-usb`, *Select cIOS revision:* `65535`, and:

   | Select cIOS base | Select cIOS slot |
   |---|---|
   | 38 | 248 |
   | 56 | 249 |
   | 57 | 250 |
   | 58 | 251 |

   For each row: set the values, press **A**, press **A** again on the next page, and wait for the installation to finish. Then repeat for the next row.
6. When all four are installed, press **B** to exit and reboot the Wii.

### 4. Copy the loaders

If you followed step 3.2, the bundled **WiiFlow Lite** and **Nintendont** builds are already in the `apps` folder of your SD card, overwriting any stock versions (that's why you made a backup). They are up-to-date builds of the upstream projects plus the RetroAchievements support — everything else works as usual.

### 5. Turn the adapter on for the first time

1. With the Wii turned **off**, connect the board's **`USB`** connectors to the two Wii's USB ports. The one port provides data and one cable powers the board. Leave the memory card slots empty.
2. Turn on the Wii.
3. On your phone or tablet, open the Wi-Fi settings and connect to the network **`WII_RA_ADAPTER`** (password: **`12345678`**).
4. A configuration portal opens automatically (if it doesn't, browse to `http://192.168.1.1`). There:
   - Tap **Configure WiFi** and select your home network (2.4 GHz).
   - Enter your Wi-Fi password.
   - Enter your **RA Username** and **RA Password** below.
   - Tap **Save**.
5. The adapter reboots and joins your network — the `WII_RA_ADAPTER` network disappearing from your Wi-Fi list means it worked.
6. Turn the Wii off and on again.

To redo this later (new Wi-Fi, new account), use **WiiFlow → Settings → RetroAchievements page → reset adapter credentials** — the adapter wipes its stored credentials and reopens the portal.

### 6. Enable RetroAchievements in the loaders and play

RetroAchievements support ships **disabled by default** in both loaders — enable it once:

- **WiiFlow** (Wii games): **Settings → RetroAchievements page → On**. When you switch it on, WiiFlow probes the adapter and warns you if it isn't detected.
- **Nintendont** (GameCube games): in the settings list, set **RetroAchievements** to **On**.

Then just launch a game. The loader shows the boot progress on screen (detecting adapter → Wi-Fi → login → game hash → downloading achievements) and waits for the adapter before starting — typically 5–20 s on the first load of a game. When an achievement unlocks you get the on-screen trophy indicator and a disc-slot LED blink.

Achievements are earned in **casual** mode for now: hardcore and leaderboard entries need the adapter to be recognized by the RetroAchievements team, which is in progress.

### Games on a USB hard drive

> **⚠️ Not validated yet.** SD card and disc are the tested paths. With the adapter on USB, games on a USB drive should list and boot, but achievements may not run: on cIOS base 58 the drive and the adapter cannot share the console's USB stack.

WiiFlow picks its storage settings on its **first boot**. If the drive wasn't connected at that moment, or had no `wbfs` folder yet, WiiFlow stays on the SD card and your games don't show up. To set it up by hand:

1. Plug the drive into one USB port and the adapter into the other.
2. In **Settings → Startup Settings**, set **Mount SD only** to **No** and **USB Port** to the port the drive is in (0 or 1; if the list stays empty, try the other one). WiiFlow asks to reload.
3. In **Settings → Game Partitions**, set **Wii Partition** and **GameCube Partition** to the drive (`USB1` is its first partition).
4. Keep Wii games in the `wbfs` folder and GameCube games in the `games` folder at the root of that partition.

Wii images must be full dumps: a **scrubbed `.wbfs`** usually fails the hash check, and WiiFlow cancels the boot with RetroAchievements on. To play those without achievements, turn RetroAchievements off in Settings.

### Wii U (vWii)

The adapter also runs on the Wii U in Wii mode (vWii). Everything happens inside vWii: the same WiiFlow, Nintendont and adapter firmware, and the same achievements. Only the softmod and the cIOS installer are different, and you need the **Wii U package**, `wii-ra-adapter-vX.Y.Z-wiiu.zip`.

> **⚠️ Never use the Wii cIOS installer on a Wii U.** The `d2x-cios-installer` app in the Wii package builds the cIOS from Wii IOS files. [wii.hacks.guide](https://wii.hacks.guide/cios) warns: *"Do not attempt to install a Wii/Wii mini IOS or System Menu on the vWii. Doing so will likely brick your console."* On the Wii U, use only **`d2x-cios-installer-vwii`** ("d2x cIOS installer for vWii" in the Homebrew Channel), which is the one in the Wii U package. If an older SD card has the Wii installer in `apps/d2x-cios-installer`, delete that folder before you use the card on the Wii U.

**1. Softmod.** Follow [wiiu.hacks.guide](https://wiiu.hacks.guide/) to install **Aroma** on the Wii U, then its vWii section to install the **Homebrew Channel** in Wii mode. You don't need to install cIOS from that guide: step 3 below does it.

**2. Get the base IOS files.** The vWii installer does not download anything: it needs the four vWii base IOS as WAD files in the **root of the SD card**. They are Nintendo files, so they are not in the package. Download them with **NUSGet** exactly as the [wii.hacks.guide cIOS page](https://wii.hacks.guide/cios) describes in its vWii section: select the **vWii** platform, download **IOS 38 v4380**, **IOS 56 v5918**, **IOS 57 v6175** and **IOS 58 v6432**, and rename them to:

```
IOS38-64-v4380.wad
IOS56-64-v5918.wad
IOS57-64-v6175.wad
IOS58-64-v6432.wad
```

**3. Install the RA cIOS.** Copy the contents of the Wii U package's `sd-card/` folder to the root of the SD card (with the WADs from step 2), put the card in the Wii U, open the **Homebrew Channel** in Wii mode and launch **d2x cIOS installer for vWii**. Install four cIOS with *Select cIOS:* **`d2x-v999-usb`** (not `d2x-v11-beta3-vWii`, which has no RetroAchievements module), using the same base and slot table as on the Wii:

| Select cIOS base | Select cIOS slot |
|---|---|
| 38 | 248 |
| 56 | 249 |
| 57 | 250 |
| 58 | 251 |

If `d2x-v999-usb` is not in the list, exit with **B** and check that the SD card is not write-locked and that you launched the vWii installer.

**4. Then continue with the normal guide**, from [step 5](#5-turn-the-adapter-on-for-the-first-time). The loaders are already on the SD card from step 3. The adapter goes in **any of the Wii U's USB ports**, front or back.

**Things that are different on the Wii U:**

- **Additional USB Ports** The Wii U has four USB ports (2 Front and 2 Rear). For Nintendont any ports can be used but for Wiiflow only the Rear USB ports can be used otherwise you'll get an adapter not detected error message.

- **Controllers.** The Wii U GamePad cannot be used as a controller for Wii software. In Wii mode it only shows the picture, and pressing its buttons gives you an error message. Use a **Wii Remote** for WiiFlow and Wii games. For GameCube games in Nintendont, use a Bluetooth controller: a **Wii Remote with a Classic Controller (Pro)** or a **Wii U Pro Controller**. The Wii U has no GameCube controller ports. Nintendont also supports some USB GameCube controller adapters, but none have been tested alongside the RA adapter, which also uses USB.
- **Discs.** The Wii U drive reads Wii discs, but not GameCube discs. Play GameCube games from the SD card or a USB drive in Nintendont.
- **Tested so far.** Wii games through WiiFlow and GameCube games through Nintendont, both from the SD card.

### Upgrading from v0.0.4.x

What changed in v0.0.5:

- **cIOS and WiiFlow** now find the adapter even when WiiFlow has mounted no USB drive (its **Mount SD only** setting). Without that fix the adapter goes undetected on the Wii U.
- **Firmware**: the web dashboard gains a hidden diagnostics view (see [Troubleshooting](#troubleshooting)), so you can read the adapter's log without a serial cable. Your Wi-Fi and RetroAchievements credentials survive the reflash.

To upgrade:

1. Reflash the firmware ([step 1](#1-flash-the-esp32-s3-firmware)), with the same build (120 or 80 MHz) that already works on your board.
2. Copy the `sd-card/` folder of the package for your console to the SD card, overwriting the old files.
3. Reinstall the cIOS: [step 3](#3-install-the-ra-cios) on the Wii, or [Wii U step 3](#wii-u-vwii) on the Wii U.

### Troubleshooting

- **The board keeps rebooting after flashing** — your board's flash chip can't run the 120 MHz build; flash the 80 MHz one (step 1.5).
- **"Adapter not detected"** — make sure the cable goes to the board's **`USB`** connector (not `UART`), that the board boots (serial log at 250000 baud), and that the cIOS you installed is **`d2x-v999-usb`** from **v0.0.5 or later**. Older versions don't find the adapter on the Wii U, and may not find it on a Wii with **Mount SD only** on.
- **Login or download errors on boot** — the boot status line tells you which stage failed (Wi-Fi, login, game download). Wrong credentials? Reset them from WiiFlow's Settings and redo step 5.
- **A game identifies but has no achievements** — the game needs an achievement set on retroachievements.org, and your dump must match the RA database hash. For Wii games in particular, **scrubbed WBFS images hash incorrectly** — use accurate (unscrubbed) dumps.
- **Live status** — while playing, open `http://wii-ra.local/` from any device on your network to watch the adapter in real time (see below).
- **Adapter log without a cable** — on the dashboard, tap the game picture **10 times** to open the hidden diagnostics view: it shows why the board last restarted, the boot stage it reached and the adapter's log, which you can copy or download for an issue report.
- **Still stuck?** Open an [issue](../../issues) or ask in the [Discord community](https://discord.gg/6eYGq7NNfF) — the serial log (250000 baud, `UART` port) helps a lot.

### Live web dashboard

While a game is running, open **`http://wii-ra.local/`** from any device on the same network: game info, achievement list with live progress, unlock toasts, challenge indicators and rich presence — pushed over WebSocket, with zero cost to the console when no client is connected.

## Downloads

Each release on this repository bundles everything from the [Getting Started](#getting-started) guide, in **two packages, one per console**. Download only the one for your console (see the [brick warning](#wii-u-vwii)):

| Package | For | cIOS installer inside |
|---|---|---|
| `wii-ra-adapter-vX.Y.Z-wii.zip` | original Wii | `apps/d2x-cios-installer/` (Wii) |
| `wii-ra-adapter-vX.Y.Z-wiiu.zip` | Wii U (vWii) | `apps/d2x-cios-installer-vwii/` (vWii) |

```
wii-ra-adapter-vX.Y.Z-wii.zip / wii-ra-adapter-vX.Y.Z-wiiu.zip
├─ READ-ME-FIRST.txt                 which console the package is for
├─ firmware/                         same in both packages
│  ├─ esp32-s3-devkit-usb-psram120/  bootloader.bin, partition-table.bin, wii-ra-adapter.bin  (try first)
│  └─ esp32-s3-devkit-usb-psram80/   bootloader.bin, partition-table.bin, wii-ra-adapter.bin  (fallback)
└─ sd-card/                          copy the contents to the root of the SD card
   └─ apps/
      ├─ wiiflow/                    WiiFlow Lite build with RA support (USB), same in both
      ├─ Nintendont/                 Nintendont build with RA support (USB), same in both
      ├─ d2x-cios-installer/         Wii package only: Wii installer for d2x-v999-usb
      └─ d2x-cios-installer-vwii/    Wii U package only: vWii installer for d2x-v999-usb
```

The vWii installer needs the four base IOS WAD files on the SD card. They are Nintendo files and are not included, see [Wii U step 2](#wii-u-vwii).

Sources for the console-side projects live in their own repositories (forks of [wiidev/d2x-cios](https://github.com/wiidev/d2x-cios), [WiiFlow Lite](https://github.com/Fledge68/WiiFlow_Lite) and [FIX94's Nintendont](https://github.com/FIX94/Nintendont)).

## Legacy: memory card adapter

The first versions of the adapter connected through the GameCube **memory card Slot B**, pretending to be an EXI device. That transport is still in the code (the firmware selects it at build time with `CONFIG_RA_LINK_USB` off), but it is **not distributed in this release** (you can use it with version 0.0.3 for now): it needs a memory card connector and soldering (or a custom PCB), and the USB link performs on par with it. If you built one, your **XIAO ESP32S3 is not wasted** — its USB-C port is the chip's native USB, so it can become a USB adapter once a XIAO USB build is tested and published.

<details>
<summary>Memory card wiring and PCB (for reference)</summary>

Two board variants are wired in [`board_config.h`](main/board_config.h): **BOARD_DEV** (ESP32-S3 DevKit) and **BOARD_XIAO** (Seeed XIAO ESP32S3, fits inside a memory card shell).

| MC pin | Signal | S3 DevKit | XIAO ESP32S3 |
|---|---|---|---|
| 7 | 3.3V | 3.3V | 3.3V |
| 1 | GND | GND | GND |
| 3 | CS | GPIO10 | GPIO7 (D8) |
| 4 | CLK | GPIO12 | GPIO8 (D9) |
| 5 | DI (Wii → ESP) | GPIO11 | GPIO5 (D4) |
| 6 | DO (ESP → Wii) | GPIO13 | GPIO9 (D10) |
| 2 | INT | GPIO14 | GPIO4 (D3) |

<center>
<img src="images/wiring-devkit.png" width="50%" alt="Memory card to ESP32-S3 DevKit wiring">
</center>

The compact PCB carries a XIAO ESP32S3 and slots straight into the memory card port — thanks **Sage2050** for designing it ([github.com/sage2050/Wii_RA](https://github.com/sage2050/Wii_RA)).

<center>
<img src="images/pcb-xiao.png" width="50%" alt="Compact XIAO ESP32S3 adapter PCB">
</center>

The memory card version uses the `d2x-v999-test` cIOS build, and the memory card slot does not power the board (it needs USB power anyway).
</details>

## Support & community

Questions about the installation, something not working as expected, or found a bug? Open an [issue](../../issues) or join the community on [Discord](https://discord.gg/6eYGq7NNfF).

## Credits

- [RetroAchievements](https://retroachievements.org) and [rcheevos](https://github.com/RetroAchievements/rcheevos) — the achievement runtime this project embeds
- [nes-ra-adapter](https://github.com/odelot/nes-ra-adapter) — the ancestor of this design
- The d2x cIOS, WiiFlow Lite and Nintendont communities, whose work makes running anything on this hardware possible
- [TinyUSB](https://github.com/hathach/tinyusb) for the USB device stack
- [WiFiManager](https://github.com/tzapu/WiFiManager) for the credential portal
- **Sage2050** for the memory card adapter PCB ❤️

## Disclaimer

This project is intended for use with games you legally own. It comes with no warranty; you are responsible for anything you install on your console.
