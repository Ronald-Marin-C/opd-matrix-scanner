# OPD Acquisition System — User Guide

**16-Channel Data Acquisition System for Organic Photodiodes**

Authors: Rim El Hamwi, Ronald Marín Cardona
Supervisor: Charles Rezaei-Mazinani, Simon Regal
Institution: École des Mines de Saint-Étienne (EMSE), Laboratoire BEL / ISMIN

---

## What Is This Project?

This system measures tiny electrical currents (in the nanoampere range) produced by a 4×4 matrix of Organic Photodiodes (OPDs). It consists of two parts that work together:

- An **Arduino Mega 2560** connected to a custom PCB with a high-precision 24-bit ADC (ADS1261), a DAC (MCP4725), an analog multiplexer (ADG1604), and 4 transimpedance amplifiers (ADA4530-1). The Arduino is the "slave" — it waits for commands, performs measurements, and sends back results.

- A **Python program** running on your computer that acts as the "master" — it sends commands to the Arduino over USB, collects the data, and displays live visualizations (heatmaps, graphs, GUIs).

The system scans the 4×4 pixel matrix (4 anodes × 4 cathode channels = 16 pixels) and reports the photocurrent of each pixel.


---

## Files Overview

| File | Language | Description |
|------|----------|-------------|
| `finalcode.ino` | C++ (Arduino) | Firmware — runs on the Arduino Mega |
| `opd_controller.py` | Python | Master controller — serial communication + interactive terminal |
| `opd_live_gui.py` | Python | Real-time heatmap GUI with bias voltage slider (matplotlib) |
| `opd_interface.py` | Python | Full GUI application with Start/Stop, Save, and per-channel graphs (Tkinter) |


---

## Part 1 — Arduino Firmware

### What You Need

- An **Arduino Mega 2560** board connected to the acquisition PCB
- A **USB cable** (Type A to Type B) connecting the Arduino to your computer
- The **Arduino IDE** installed on your computer (download from [arduino.cc](https://www.arduino.cc/en/software))
- A **9V battery** or DC power supply connected to the acquisition PCB

### Step 1 — Install the Arduino IDE

1. Go to [https://www.arduino.cc/en/software](https://www.arduino.cc/en/software)
2. Download and install the Arduino IDE for your operating system (Windows, Mac, or Linux)
3. Launch the Arduino IDE

### Step 2 — Connect the Arduino

1. Plug the USB cable into the Arduino Mega and into your computer
2. In the Arduino IDE, go to **Tools → Board** and select **Arduino Mega or Mega 2560**
3. Go to **Tools → Port** and select the COM port that appeared when you plugged in the Arduino (on Windows it looks like `COM3`, `COM4`, etc.; on Mac/Linux it looks like `/dev/ttyACM0` or `/dev/ttyUSB0`)

### Step 3 — Upload the Firmware

1. Open the file `finalcode.ino` in the Arduino IDE (File → Open, then navigate to the file)
2. Click the **Upload** button (the arrow icon →) in the top-left corner
3. Wait for the message **"Done uploading"** at the bottom of the window
4. The Arduino will automatically reset and start running. You should see the onboard LEDs blink briefly during upload

The firmware only needs to be uploaded **once** — it stays on the Arduino even after power cycling. You only need to re-upload if you modify the code.

### Step 4 — Test with the Serial Monitor

The Serial Monitor lets you send text commands to the Arduino and see its responses, without needing any Python code.

1. In the Arduino IDE, go to **Tools → Serial Monitor** (or press Ctrl+Shift+M)
2. At the bottom of the Serial Monitor window, set the baud rate to **115200** (dropdown on the right)
3. Set the line ending to **Newline** (dropdown next to the baud rate)
4. When the Arduino finishes booting, you will see the message `READY` appear
5. Type `PING` in the text field at the top and press Enter — the Arduino should respond with `PONG`

**Important:** You must close the Serial Monitor before running any Python script, because only one program can use the serial port at a time. If you get a "port busy" error in Python, close the Arduino IDE Serial Monitor.


---

## Arduino Serial Commands Reference

Every command is sent as plain text over the serial port (USB) at 115200 baud. The Arduino responds in a unified format:

```
START_<COMMAND_NAME>
DATA,field1,field2,...
END_<COMMAND_NAME>
```

This makes it easy to parse responses programmatically. Below is every available command.

### Measurement Commands

**PING**
Test if the Arduino is alive. Responds `PONG`. No START/END framing.

```
Send:  PING
Reply: PONG
```

**GO**
Take a single measurement on channel 2 (the 32.8 kΩ test resistor). Returns the current in nanoamperes.

```
Send:  GO
Reply: START_GO
       DATA,<current_nA>
       END_GO
```

**SCAN**
Quick scan of all 4 TIA channels on the currently selected anode. Returns calibrated and raw current values for each channel, plus the measurement duration.

```
Send:  SCAN
Reply: START_SCAN
       DATA,<time_us>,<cal0>,<cal1>,<cal2>,<cal3>,<raw0>,<raw1>,<raw2>,<raw3>
       END_SCAN
```

**SET,FULLSCAN,0**
Full 4×4 matrix scan — all 4 anodes × 4 channels = 16 pixels. This is the main measurement command. Returns 16 current values in mux-major order (anode 0 channels 0-3, then anode 1 channels 0-3, etc.).

```
Send:  SET,FULLSCAN,0
Reply: START_FULLSCAN
       DATA,<time_ms>,<v0>,<v1>,...,<v15>
       END_FULLSCAN
```

**SET,STREAM,\<seconds\>**
Start continuous streaming of full 4×4 scans. The Arduino loops autonomously and sends one DATA line per frame until the time expires or a STOP command is received. Use `0` for infinite streaming.

```
Send:  SET,STREAM,30       (stream for 30 seconds)
       SET,STREAM,0        (stream until STOP)
Reply: START_STREAM
       DATA,<frame>,<time_ms>,<v0>,<v1>,...,<v15>
       DATA,<frame>,<time_ms>,<v0>,<v1>,...,<v15>
       ...
       END_STREAM
```

**STOP**
Interrupt a running STREAM. The Arduino will reply with `ABORTED_BY_USER` then `END_STREAM`.

```
Send:  STOP
Reply: ABORTED_BY_USER
       END_STREAM
```

**SET,RUN,\<channel\>**
Take 10 samples on a single channel (0-3) and return the average plus all individual samples.

```
Send:  SET,RUN,2
Reply: START_RUN
       DATA,<time_ms>,<average>,<s0>,<s1>,...,<s9>
       END_RUN
```

**SET,TEST,\<channel\>**
Take 100 high-frequency samples on a single channel. Returns one DATA line per sample with timestamp in microseconds. Useful for noise analysis.

```
Send:  SET,TEST,2
Reply: START_TEST
       DATA,<time_us>,<current_nA>
       DATA,<time_us>,<current_nA>
       ... (100 lines)
       END_TEST
```

**SET,C2,\<anode\>**
Diagnostic: take 10 measurements on channel 2 at a specific anode (0-3). Returns average, spread, and individual samples.

```
Send:  SET,C2,1
Reply: START_C2
       DATA,<anode>,<avg_raw>,<avg_cal>,<spread>,<s0>,...,<s9>
       END_C2
```

**SET,C2ALL,0**
Sweep channel 2 across all 4 anodes. Returns one DATA line per anode.

```
Send:  SET,C2ALL,0
Reply: START_C2ALL
       DATA,<anode>,<avg_cal>,<avg_raw>,<spread>
       DATA,<anode>,<avg_cal>,<avg_raw>,<spread>
       DATA,<anode>,<avg_cal>,<avg_raw>,<spread>
       DATA,<anode>,<avg_cal>,<avg_raw>,<spread>
       END_C2ALL
```

**SET,SCAN2,0**
Read channels 2 and 3 sequentially with calibration applied.

```
Send:  SET,SCAN2,0
Reply: START_SCAN2
       DATA,<time_ms>,<ch2_nA>,<ch3_nA>
       END_SCAN2
```

### Configuration Commands

**SET,DAC,\<value\>**
Set the DAC (MCP4725) raw value. Range: 0-4095 (12-bit). This controls the bias voltage applied to the OPDs. A bias offset of 29 is added internally. The approximate voltage formula is: `V_mV = 2.54 × DAC_value − 2000`.

```
Send:  SET,DAC,1000
Reply: START_DAC
       DATA,<corrected_value>
       END_DAC
```

**SET,MUX,\<anode\>**
Select which anode (0-3) is connected through the external multiplexer (ADG1604).

```
Send:  SET,MUX,2
Reply: START_MUX
       DATA,<anode_number>
       END_MUX
```

**SET,SCANDAC,0**
Scan the I2C bus to find connected devices (used to verify the DAC address).

```
Send:  SET,SCANDAC,0
Reply: START_SCANDAC
       DATA,<address_hex>
       END_SCANDAC
```

**SET,STATUS,0**
Read the ADS1261 STATUS register and decode all 8 flag bits.

```
Send:  SET,STATUS,0
Reply: START_STATUS
       DATA,<hex>,<LOCK>,<CRCERR>,<PGAL>,<PGAH>,<REFL>,<DRDY>,<CLOCK>,<RESET>
       END_STATUS
```

**read,\<register_hex\>**
Read any ADS1261 register directly. The address is in hexadecimal.

```
Send:  read,11          (reads INPMUX register at address 0x11)
Reply: START_READ
       DATA,0x11,0x34   (register address, register value)
       END_READ
```

**write,\<register_hex\>,\<value_hex\>**
Write a value to any ADS1261 register. Both address and value are in hexadecimal.

```
Send:  write,02,5A      (writes 0x5A to MODE0 register at 0x02)
Reply: START_WRITE
       DATA,0x2,0x5A
       END_WRITE
```

### Calibration Commands

**SET,ZERO_CH2,0** / **SET,ZERO_CH3,0**
Software offset calibration. Measures the current when bias is ~0V and stores the value in RAM. This offset is subtracted from all subsequent measurements on that channel.

```
Send:  SET,ZERO_CH2,0
Reply: START_ZERO_CH2
       DATA,<offset_nA>
       END_ZERO_CH2
```

**SET,CAL_CH2,\<voltage_mV\>** / **SET,CAL_CH3,\<voltage_mV\>**
Software gain calibration. Apply a known voltage (in mV) to the test resistor, and the firmware calculates a gain correction factor. You must run ZERO first.

```
Send:  SET,CAL_CH2,500     (500 mV applied to 32.8 kΩ resistor)
Reply: START_CAL_CH2
       DATA,<expected_nA>,<measured_nA>,<gain_factor>
       END_CAL_CH2
```

**SET,SYOCAL,\<channel\>**
Hardware offset calibration (built into the ADS1261). Shorts the input internally and measures the offset. Results written directly to the ADC offset registers.

```
Send:  SET,SYOCAL,2
Reply: START_SYOCAL
       DATA,<ofcal2>,<ofcal1>,<ofcal0>
       END_SYOCAL
```

**SET,GANCAL,\<channel\>**
Hardware gain calibration (built into the ADS1261). Results written to the ADC full-scale registers.

**SET,FSCAL,\<voltage_mV\>**
Full-scale calibration. Provide the exact voltage applied to the ADC input in millivolts. The firmware takes 16 measurements, computes a gain factor, and writes it to the FSCAL registers.

```
Send:  SET,FSCAL,500
Reply: START_FSCAL
       DATA,<expected_nA>,<measured_nA>,<gain_hex>,<fscal2>,<fscal1>,<fscal0>
       END_FSCAL
```

**SET,SYOCAL_MANUAL,\<hex_value\>** / **SET,GANCAL_MANUAL,\<hex_value\>**
Write raw hex values directly into the offset or gain calibration registers.


---

## How to Perform a Measurement

This section walks you through the exact steps to take a measurement, from power-on to reading data. Everything here assumes you already uploaded the firmware (`finalcode.ino`) to the Arduino.

There are two approaches: **without calibration** (faster, simpler, ~1% error) and **with calibration** (more steps, ~0.1% error at high voltage). For most OPD applications where you are detecting light ON/OFF or relative changes, calibration is not necessary because the offset (~12 nA) is tiny compared to the OPD signal (~76,000 nA).


### Method A — Measurement Without Calibration

This is the simplest path. You power up, set a bias voltage, and start reading.

**Step 1 — Power on and connect**

1. Connect the 9V battery (or DC supply) to the acquisition PCB
2. Connect the Arduino to your PC via USB
3. Open the Arduino IDE Serial Monitor (Tools → Serial Monitor)
4. Set baud rate to **115200** and line ending to **Newline**
5. Wait for the `READY` message to appear

**Step 2 — Verify the connection**

Type `PING` and press Enter. You should see `PONG`. If not, check the COM port and try pressing the Reset button on the Arduino.

```
PING
→ PONG
```

**Step 3 — Set the bias voltage**

The OPDs need a bias (polarization) voltage to operate. Use the `SET,DAC,<value>` command. The DAC value maps to voltage approximately as: `V_mV ≈ 2.54 × DAC − 2000`.

Some common values:

| Desired voltage | DAC command |
|----------------|-------------|
| 0 mV (no bias) | `SET,DAC,788` |
| 500 mV | `SET,DAC,984` |
| 1000 mV | `SET,DAC,1181` |
| 2000 mV | `SET,DAC,1575` |
| 2500 mV | `SET,DAC,1772` |

Example:
```
SET,DAC,1575
→ START_DAC
→ DATA,1604
→ END_DAC
```
The Arduino confirms the corrected value (it adds a bias offset of 29 internally).

**Step 4 — Take a single reading (quick test)**

Type `GO` to read channel 2 (where the 32.8 kΩ test resistor is connected):

```
GO
→ START_GO
→ DATA,-76123.45
→ END_GO
```

The value is in nanoamperes (nA). A large negative number means current is flowing — the system is working.

**Step 5 — Scan all 4 channels on the current anode**

Type `SCAN` to read all 4 TIA channels at once:

```
SCAN
→ START_SCAN
→ DATA,1250,cal0,cal1,cal2,cal3,raw0,raw1,raw2,raw3
→ END_SCAN
```

**Step 6 — Full 4×4 matrix scan (all 16 pixels)**

Type `SET,FULLSCAN,0` to scan all 4 anodes × 4 channels:

```
SET,FULLSCAN,0
→ START_FULLSCAN
→ DATA,2145,-0.12,-0.10,-75120.3,-0.08,-0.15,...(16 values)
→ END_FULLSCAN
```

The first number is the scan duration in milliseconds, followed by 16 current values in mux-major order (anode 0 channels 0-3, then anode 1 channels 0-3, etc.).

**Step 7 — Continuous streaming**

For longer measurements, use `SET,STREAM,<seconds>`:

```
SET,STREAM,30        (stream for 30 seconds)
→ START_STREAM
→ DATA,1,0,-0.12,...
→ DATA,2,2145,...
→ ...
→ END_STREAM
```

Type `STOP` at any time to interrupt the stream.


### Method B — Measurement With Software Calibration (2-Point, RAM)

This is the recommended calibration method. It stores offset and gain correction factors in the Arduino's RAM and applies them automatically to every measurement. The calibration is **per-channel** and **independent** — calibrating one channel does not affect the others. The correction formula is: `calibrated = (raw − offset) × gain`.

**Important:** Calibration values are stored in RAM and are **lost when the Arduino is powered off**. You must redo calibration after every power cycle.

**Step 1 — Power on, connect, verify (same as Method A, steps 1-2)**

**Step 2 — Set bias to 0V for offset calibration**

The offset calibration measures the residual current when no signal should be present. Set the DAC to produce ~0 mV:

```
SET,DAC,788
→ START_DAC
→ DATA,817
→ END_DAC
```

**Step 3 — Calibrate the offset (ZERO)**

Run the offset calibration for the channel(s) you will use. This averages 24 samples and stores the result as `soft_offset[]`:

For channel 2 (32.8 kΩ resistor):
```
SET,ZERO_CH2,0
→ START_ZERO_CH2
→ DATA,-455.12          ← this is the offset in nA (stored in RAM)
→ END_ZERO_CH2
```

For channel 3 (100 kΩ resistor):
```
SET,ZERO_CH3,0
→ START_ZERO_CH3
→ DATA,-12.34           ← offset stored
→ END_ZERO_CH3
```

**Step 4 — Apply a known voltage for gain calibration**

Now set the DAC to a known voltage. The higher the voltage, the more accurate the gain calibration will be (because the signal-to-noise ratio is better). 2500 mV is recommended:

```
SET,DAC,2121
→ START_DAC
→ DATA,2150
→ END_DAC
```

Wait about 1 second for the voltage to stabilize.

**Step 5 — Calibrate the gain (CAL)**

Tell the firmware what voltage (in mV) you applied, and it will compute the gain factor:

For channel 2 (32.8 kΩ):
```
SET,CAL_CH2,2500
→ START_CAL_CH2
→ DATA,-76219.51,-75800.23,1.005537    ← expected, measured, gain factor
→ END_CAL_CH2
```

For channel 3 (100 kΩ):
```
SET,CAL_CH3,2500
→ START_CAL_CH3
→ DATA,-25000.00,-24890.12,1.004413
→ END_CAL_CH3
```

The gain factor is close to 1.0 — the system has about 0.5-1% gain error by default.

**Step 6 — Verify the calibration**

Read the calibrated values to check they match the expected current:

```
SET,SCAN2,0
→ START_SCAN2
→ DATA,150,-76219.50,-25000.01
→ END_SCAN2
```

The expected currents are:
- Channel 2 (32.8 kΩ): `I = −(V_mV / 32,800) × 10⁹ nA`. At 2500 mV → ~−76,220 nA
- Channel 3 (100 kΩ): `I = −(V_mV / 100,000) × 10⁹ nA`. At 2500 mV → ~−25,000 nA

**Step 7 — Measure (same as Method A, steps 4-7)**

Now use `GO`, `SCAN`, `SET,FULLSCAN,0`, or `SET,STREAM,<sec>` as usual. The calibration is applied automatically to every reading.


### Method C — Measurement With Hardware Calibration (ADS1261 Registers)

This method uses the ADS1261's built-in calibration commands. It is more involved and has one major limitation: the ADC has only **one set** of gain registers (FSCAL) shared across all channels, so calibrating one channel overwrites the previous calibration. Use this only if you need maximum precision on a **single channel**.

**Step 1 — Reset the gain register to default**

```
SET,GANCAL_MANUAL,400000
```

This sets FSCAL to the neutral value (gain = 1.0).

**Step 2 — Set bias to 0V and run offset calibration**

```
SET,DAC,788
SET,SYOCAL,2
→ START_SYOCAL
→ DATA,0xFF,0xFE,0x3A     ← offset register values written
→ END_SYOCAL
```

Wait up to 10 seconds for the calibration to complete.

**Step 3 — Apply a known voltage and run gain calibration**

Apply the calibration voltage (e.g., from the Keithley or the on-board DAC), then run FSCAL with the exact voltage in mV:

```
SET,DAC,2121
SET,FSCAL,2500
→ START_FSCAL
→ DATA,-76219.51,-75800.23,0x405A3B,0x40,0x5A,0x3B
→ END_FSCAL
```

**Step 4 — Verify**

```
GO
→ START_GO
→ DATA,-76219.48
→ END_GO
```

The reading should now match the expected current very closely.


### Summary — Which Calibration Method to Use

| | No calibration | Software (RAM) | Hardware (FSCAL) |
|---|:---:|:---:|:---:|
| Setup time | None | ~30 seconds | ~30 seconds |
| Typical error | ~1% | ~0.1% at high V | ~0.1% |
| Per-channel independent | N/A | Yes | No (shared registers) |
| Survives power cycle | N/A | No | No |
| Low-voltage accuracy (<100 mV) | ~1% | Degraded by offset | ~1% |
| High-voltage accuracy (>300 mV) | ~0.5% | ~0.1% | ~0.1% |
| Best for OPD detection (ON/OFF) | **Yes** | Overkill | Overkill |
| Best for precise I(V) curves | No | **Yes** | Single channel only |


### Measurement Using the Python Programs

Instead of typing commands one by one in the Serial Monitor, you can use the Python programs for automated measurement. Close the Arduino IDE Serial Monitor first.

**Quick measurement with the interactive terminal:**

```bash
python opd_controller.py
```

```
>>> dac 1575                    # set bias to ~2000 mV
  DAC corrigé = 1604
>>> fullscan                    # read all 16 pixels
  ── FULLSCAN (2145 ms) ──
              Anode0     Anode1     Anode2     Anode3
  Canal0       -0.12      -0.15      -0.11      -0.13
  Canal1       -0.10      -0.14      -0.12      -0.11
  Canal2    -75120.3   -75118.7   -75122.1   -75119.5
  Canal3       -0.08      -0.09      -0.07      -0.10
>>> stream 60                   # stream for 60 seconds (data saved to CSV)
```

**Real-time visualization with bias slider:**

```bash
python opd_live_gui.py 120      # 120-second measurement with live heatmap
```

This opens a window with a heatmap and a bias voltage slider. Drag the slider to change the bias voltage during the measurement. All data is saved automatically.

**Full GUI application:**

```bash
python opd_interface.py
```

Click Connect, set the bias voltage with the slider, click Start. Click Stop when finished, then Save to export the CSV.


### Recommended Sequence for a Full 4×4 Measurement (Manual, Serial Monitor)

If you want to measure all 16 pixels row by row with a specific bias voltage, here is the complete sequence:

```
SET,DAC,2121           ← set bias to ~2.5V
SET,MUX,0              ← select anode 0
SET,SCAN2,0            ← read CH2 + CH3 on anode 0
SET,MUX,1              ← select anode 1
SET,SCAN2,0            ← read CH2 + CH3 on anode 1
SET,MUX,2              ← select anode 2
SET,SCAN2,0            ← read CH2 + CH3 on anode 2
SET,MUX,3              ← select anode 3
SET,SCAN2,0            ← read CH2 + CH3 on anode 3
```

Or simply use `SET,FULLSCAN,0` which does all of this automatically in one command and returns all 16 values.


---

## Part 2 — Python Software

### Prerequisites

You need Python 3.8 or newer installed on your computer. Install the required libraries by opening a terminal (Command Prompt on Windows, Terminal on Mac/Linux) and running:

```bash
pip install pyserial numpy matplotlib
```

**Important note about pyserial:** The correct package is called `pyserial`, not `serial`. If you have a package called `serial` installed, it will conflict. Fix it with:

```bash
pip uninstall serial
pip install pyserial
```

**Important:** Close the Arduino IDE Serial Monitor before running any Python script. Only one program can access the serial port at a time.


### Program 1 — Interactive Terminal (`opd_controller.py`)

This is a command-line tool that lets you type commands and see results, similar to the Arduino Serial Monitor but with automatic parsing and formatted output.

**How to run:**

```bash
python opd_controller.py
```

The program will auto-detect the Arduino's COM port, connect, and show an interactive prompt `>>>`. If auto-detection fails, you can edit the port manually in the code.

**Available commands in the interactive terminal:**

| Command | What it does |
|---------|--------------|
| `ping` | Test the connection (expects PONG) |
| `go` | Single measurement on channel 2 |
| `scan` | Quick scan of all 4 channels |
| `fullscan` | Full 4×4 matrix (16 pixels) |
| `c2 <anode>` | Diagnostic: 10 measurements on CH2 at given anode |
| `c2all` | Sweep CH2 across all 4 anodes |
| `scan2` | Read CH2 + CH3 with calibration |
| `run <channel>` | 10 samples on one channel |
| `test <channel>` | 100 high-speed samples on one channel |
| `status` | Read ADC status register flags |
| `dac <value>` | Set DAC raw value (0-4095) |
| `mux <anode>` | Select active anode (0-3) |
| `bias <mV>` | Set bias voltage in millivolts |
| `stream <seconds>` | Start continuous streaming (default 10s) |
| `stop` | Stop a running stream |
| `quit` | Exit the program |

**Example session:**

```
[AUTO] Arduino Mega détecté sur COM3
[SERIAL] Connexion à COM3 @ 115200 baud...
[BOOT] READY
[SERIAL] Connecté et prêt.
[OK] PING → PONG

=======================================================
  Mode interactif OPD
  Commandes : ping, go, scan, fullscan, c2 <anode>,
    c2all, scan2, run <ch>, test <ch>, status,
    dac <val>, mux <anode>, bias <mV>,
    stream <sec>, stop, quit
=======================================================

>>> ping
  PONG
>>> go
  -75123.4567 nA
>>> dac 1000
  DAC corrigé = 1029
>>> fullscan
  ── FULLSCAN (2145 ms) ──
              Anode0     Anode1     Anode2     Anode3
  Canal0       -0.12      -0.15      -0.11      -0.13
  Canal1       -0.10      -0.14      -0.12      -0.11
  Canal2    -75120.3   -75118.7   -75122.1   -75119.5
  Canal3       -0.08      -0.09      -0.07      -0.10
>>> quit
[SERIAL] Déconnecté.
```

**Using it as a Python library:**

You can also import the controller in your own scripts:

```python
from opd_controller import OPDController

ctrl = OPDController()          # auto-detect port
ctrl.connect()                  # open serial connection

if ctrl.ping():
    print("Connected!")

result = ctrl.fullscan()        # get the 4x4 matrix
print(result["matrix"])         # numpy array

ctrl.set_bias_mv(500)           # set bias to 500 mV
ctrl.set_mux(2)                 # select anode 2
value = ctrl.go()               # single reading in nA

ctrl.disconnect()               # close serial port
```


### Program 2 — Live GUI with Bias Control (`opd_live_gui.py`)

This program opens a real-time matplotlib window showing a heatmap of the 4×4 pixel matrix, plus a time-history graph of the most active pixels. It includes a **slider** to adjust the bias voltage in real-time — essential for I(V) characterization of OPDs.

It uses repeated FULLSCAN commands (Python-driven loop) so that DAC voltage changes can be injected between scans.

**How to run:**

```bash
python opd_live_gui.py                  # 60 seconds, auto-detect port
python opd_live_gui.py 120             # 120 seconds
python opd_live_gui.py 120 COM3        # 120 seconds, specific port
python opd_live_gui.py 0               # infinite (close the window to stop)
```

**What you see:**

- Left panel: a 4×4 heatmap updated in real-time, showing the absolute current (nA) of each pixel with color intensity
- Right panel: time-series graph of the top active pixels
- Bottom: a slider to adjust the bias voltage (in mV) — drag it to change the voltage live during measurement
- All data is automatically saved to a CSV file in the `mesures/` folder

**How to stop:** Close the matplotlib window, or press Ctrl+C in the terminal.


### Program 3 — Full Tkinter GUI (`opd_interface.py`)

This is a more complete graphical application with a traditional GUI built using Tkinter. It provides Start/Stop buttons, a bias voltage control, per-channel time-series graphs, and manual CSV save.

**How to run:**

```bash
python opd_interface.py
```

**What you see:**

- A connection panel showing the detected port and connection status
- A **Connect** button to open the serial port
- A **Start** button to begin continuous FULLSCAN measurements
- A **Stop** button to pause (time keeps accumulating when you restart)
- A **bias voltage slider** to change the DAC output in real-time
- A 4×4 heatmap (grayscale: white = light, black = no light)
- 4 separate time-series graphs (one per channel C0-C3), each showing all 4 anodes
- A **Save** button to export data to a CSV file
- A status bar showing frame count, elapsed time, FPS, and current bias voltage

**How to stop:** Click Stop, then close the window.


---

## Data Output

All Python programs save measurement data to CSV files in a `mesures/` folder (created automatically). Each CSV contains:

- `frame` — frame number (sequential)
- `time_ms` — time since start in milliseconds
- `A0_C0`, `A0_C1`, ..., `A3_C3` — current in nA for each of the 16 pixels (anode × channel)

The file name includes a timestamp, for example: `stream_20260614_143022.csv`


---

## Wiring Summary

| Component | Connection | Notes |
|-----------|-----------|-------|
| Arduino Mega ↔ PC | USB Type B cable | Serial at 115200 baud |
| Arduino ↔ PCB (ADC) | SPI (pins 50-52 + CS=16) | Mode 1, 2 MHz |
| Arduino ↔ PCB (DAC) | I2C (SDA/SCL) | Address 0x64 |
| Arduino ↔ MUX | GPIO pins 11, 12, 13 | 2-bit address + enable |
| PCB power | 9V battery or DC supply | Min 7.7V recommended |


---

## Troubleshooting

**"Port busy" or "Access denied" error in Python**
→ Close the Arduino IDE Serial Monitor. Only one program can use the COM port at a time.

**Python says `ModuleNotFoundError: No module named 'serial'`**
→ Run `pip install pyserial`. If you already did, you may have the wrong `serial` package — run `pip uninstall serial` then `pip install pyserial`.

**Arduino does not respond to PING**
→ Check that the correct COM port is selected, the baud rate is 115200, and the line ending is set to "Newline" in the Serial Monitor. Try pressing the Reset button on the Arduino.

**All readings are the same across anodes**
→ Make sure the bias voltage comes from the on-board DAC (MCP4725), not from an external source like the Keithley. Use `SET,DAC,<value>` or the bias slider in the GUI.

**Readings are drifting or climbing across samples**
→ The RC settling time after a MUX switch may be too short. The firmware uses 100 ms by default, which should be sufficient.

**"NaN" values in the output**
→ The ADC timed out waiting for DRDY. Check the physical connections and make sure the PCB is powered.


---

## Quick-Start Checklist

1. Connect the Arduino Mega to the acquisition PCB and power the PCB with a 9V battery
2. Connect the Arduino to your PC via USB
3. Open the Arduino IDE, select **Arduino Mega 2560** and the correct COM port
4. Open `finalcode.ino` and click **Upload**
5. Wait for `READY` in the Serial Monitor — type `PING` to verify → expect `PONG`
6. Close the Serial Monitor
7. Install Python dependencies: `pip install pyserial numpy matplotlib`
8. Run `python opd_controller.py` for command-line testing, or `python opd_interface.py` for the full GUI
