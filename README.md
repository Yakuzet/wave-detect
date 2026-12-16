<sub><sup><i>made by AI</i></sup></sub>

# Wave Detect

A logger built on an ESP32-H2 board that continuously measures the 2.4 GHz band (2405–2480 MHz, 16 channels) to find the cause of connection drops.

<sub>⚠️ The app's interface is currently in Turkish only. English is coming soon.</sub>

## Files

- `firmware/WaveScanH2/WaveScanH2.ino`: the board's code (v3.0)
- `firmware/WaveScanH2/partitions.csv`: custom partition table (~3.3 MB for logs)
- `WaveDetect.apk`: Android app (v3.0)

## What the board does

- Writes a summary of every 2 seconds to its memory.
- With empty memory it fills up in about **36 hours**. When full, it **deletes the oldest half** of the fine-grained log and keeps recording. So after the first fill, a half-delete happens roughly every **18 hours**. The board always holds at least the last ~18 hours and at most ~36 hours.
- When something odd happens (a sudden strong signal, a microwave, the whole band being suppressed) or a drop is reported, it also saves 0.1-second detail of that moment. These are not affected by the half-delete. The last 30 are kept; reported drops are protected ahead of automatic events.
- Pressing the button once marks "a drop happened".
- **No Bluetooth.** The board connects to the phone or the computer only over a USB cable.

## Flashing the board

With the Arduino IDE or arduino-cli:

- Board type: `esp32:esp32:esp32h2`, `USB CDC On Boot` = Enabled
- `partitions.csv` must be in the same folder as the `.ino`.
- When upgrading from v2 the partition table changes, so the logs on the board are erased. Move the logs to the phone or the computer first.

## Installing and using the app

1. Copy `WaveDetect.apk` to the phone and open it. Allow installing from unknown sources.
2. Grant the notification permission.
3. Plug the board into the phone with a USB cable. You need a cable that fits the phone's port or an OTG adapter.
4. The phone asks whether to open Wave Detect. Choose "Always".
5. Logs are transferred automatically. When done, put the board back on the charger.
6. **Reminder:** in the logs tab, choose how often to be reminded to plug in the board. The automatic setting is ~16 hours. If that much time passes since the last transfer, the app shows a notification. If you had no problems, you don't need to plug in the board.

## Drop periods

A drop cannot be reported at the exact moment it happens. So reports close to each other (by default at most 15 min apart) count as one **drop period**. If several devices dropped, or the same device dropped several times, within a period, the period counts as **active**: the drop really was happening during that time. A period starts 5 min before the first report and ends 2 min after the last one. The whole of that time is compared with the hour before it: which frequency jumped more often than normal, how busy the air was, whether the noise floor rose.

When the board turns on from a power bank, it does not know the time. It also restarts when unplugged to connect it to the phone. The time of such a boot is estimated from the neighboring boots and marked as "estimated time". Reports made with the board's button are always exactly aligned with the log.

## AI report

The "Create report" button in the logs tab produces a single Markdown file. On the phone the share menu opens; on a computer the file is downloaded and copied to the clipboard. Send the file to an AI chat (e.g. Claude) and ask "what happened during the drops?". The file explains itself; it contains:

- a description of the measurement, a frequency and Wi-Fi channel table,
- drop periods: which frequency jumped more often than normal during the period, the period's timeline, a comparison with normal hours,
- the 0.1-second log of drops reported with the board's button,
- odd moments the board caught on its own,
- an hourly summary.
