# L2 Flight Computer (A(D)HD Team)

Flight computer for an L2 rocket, built on the **STMicroelectronics B-L4S5I-IOT01A Discovery kit**
(STM32L4S5VIT6, Arm Cortex-M4F at 120 MHz). It reads every on-board sensor 50 times a second,
detects launch, apogee and landing, and saves the flight data to the board's 8 MB QSPI flash
so it can be read back after recovery.

ECE 6372 / 4198 Advanced Hardware Design, Final Project.

| Sensor | Chip | What it gives us |
|---|---|---|
| Barometer | LPS22HB | Pressure, turned into altitude above the launch site |
| Accelerometer + gyroscope | LSM6DSL | Acceleration (±16 g) and rotation rate (±2000 °/s) |
| Temperature + humidity | HTS221 | Air temperature and humidity |
| Flash memory | MX25R6435F (8 MB) | Stores the flight log |

## Repository layout

| Folder / file | What it is |
|---|---|
| `AHD_Altitude/` | **The main project. Build and flash this one.** All sensors plus flash logging. |
| `AHD_Altitude/Core/Src/main.c` | Sensor loop, flight state machine, serial commands |
| `AHD_Altitude/Core/Src/flight_log.c` | Flash logger (write, resume after reset, erase, CSV dump) |
| `AccelGyroAHD/` | Earlier accel/gyro test project (FreeRTOS). Its code now lives in `AHD_Altitude`. |
| `temperature_sensor.c` | Earlier HTS221 + LCD test program |

## What you need

- B-L4S5I-IOT01A board and a **micro-USB cable that carries data** (some charge-only cables don't)
- [STM32CubeIDE](https://www.st.com/en/development-tools/stm32cubeide.html) (free, needs an ST account to download)
- A serial terminal: [Tera Term](https://teratermproject.github.io/) or [PuTTY](https://www.putty.org/)
- Git, to clone the repo

## 1. Get the code

```powershell
git clone https://github.com/OpterLow/L2_Flight_Computer.git
cd L2_Flight_Computer
git checkout flash-logging
```

`git checkout flash-logging` is only needed until pull request #2 is merged into `main`.

## 2. Open and build in STM32CubeIDE

1. Open STM32CubeIDE and pick any workspace folder.
2. **File > Import... > General > Existing Projects into Workspace > Next**.
3. Click **Browse** next to *Select root directory* and choose the `AHD_Altitude` folder. Make sure
   `AHD_Altitude` is ticked, then click **Finish**.
4. Select the project in *Project Explorer* and build it with the hammer icon (or **Ctrl+B**).
   The console should end with `Build Finished. 0 errors`.

Don't click "Generate Code" from the `.ioc` file unless you mean to. All our code is inside the
`USER CODE` blocks so it would survive, but it isn't needed to build.

## 3. Flash the board

1. Plug the board into your PC using the micro-USB port labelled **USB ST-LINK**, not the
   USB OTG port.
2. In STM32CubeIDE, right-click `AHD_Altitude` > **Run As > STM32 C/C++ Application**.
   If it asks for a launch configuration, accept the defaults and click **OK**.
   If it asks to update the ST-LINK firmware, say yes and let it finish.
3. When the console says `Download verified successfully`, the program is running on the board.

## 4. Watch the live data

1. Find the board's COM port: open **Device Manager > Ports (COM & LPT)** and look for
   **STMicroelectronics STLink Virtual COM Port (COMx)**.
2. Open Tera Term (or PuTTY) on that COM port at **115200 baud, 8 data bits, no parity, 1 stop bit**.
   - Tera Term: *Serial*, pick the port, then **Setup > Serial port...** and set the speed to 115200.
   - PuTTY: Connection type *Serial*, enter `COMx`, speed `115200`, then **Open**.
3. Press the **black reset button** on the board to see the start-up messages:

```text
A(D)HD flight computer starting
Flash log ready
Log: 0 of 262144 records (0%), state CAL, boot 0
Commands: d = dump log as CSV, e = erase log, s = status, h = help
Altitude zeroed, waiting for launch
PAD Alt 0.03 m | P 1012.41 hPa | T 24.80 C | Acc 0.01 -0.02 1.00 g | Gyro 0.3 -0.1 0.2 dps | log 0
```

**Keep the board still for the first 5 seconds after reset.** That's when it measures the
launch-site altitude and sets it as 0 m.

## 5. Serial commands

Type these in the terminal (just the letter, no Enter needed):

| Key | What it does |
|---|---|
| `s` | Status: how many records are stored and how full the flash is |
| `d` | Dump the whole log as CSV |
| `e` | Erase the log. It asks you to press `Y` to confirm. Takes a few seconds per 64 KB used. |
| `h` | Show the command list |

Dump and erase are refused while the board thinks it is in flight (ASCENT or DESCENT), so a
stray keypress can't wipe the data mid-flight. Press the reset button to get back to PAD.

## 6. How it logs

| State | Meaning | Logging |
|---|---|---|
| `CAL` | First 5 s after power-up, measuring ground altitude | Nothing |
| `PAD` | Waiting for launch | 1 sample per second, plus the last 2 s kept in RAM |
| `ASCENT` | Launch detected: over 2.5 g for 60 ms, or above 30 m | Every sample (50 per second), plus the 2 s before liftoff |
| `DESCENT` | Apogee detected: 5 m below the highest altitude | Every sample (50 per second) |
| `LANDED` | Altitude steady within ±2 m for 10 s | 1 sample per second |

- Each sample is a 32-byte record, so the 8 MB flash holds about 262,000 samples (about 87 minutes at 50 per second).
- If the board resets or loses power, it finds the end of the log on start-up and keeps appending.
  The `boot` column in the CSV goes up by one on every power-up, so you can tell runs apart.
- When the flash is full, logging stops and the existing data is kept.
- Apogee is only detected and logged. **No charge is fired yet.**
- All thresholds are `#define`s at the top of `AHD_Altitude/Core/Src/main.c`.

## 7. Demo script

1. Flash the board, open the terminal, press reset, and keep the board still until
   `Altitude zeroed, waiting for launch` appears.
2. Press `e` then `Y` to start with an empty log, and `s` to show it's at 0 records.
3. Show the live readout: tilt the board to change the accelerometer values, rotate it for the
   gyro, and raise or lower it about 1 m to see the altitude change a little.
4. **Simulate a launch:** give the board a quick, hard jerk upward (more than 2.5 g). The terminal
   prints `LAUNCH detected` and the state changes to `ASCENT`. Now every sample is being saved.
   Move it around for 10–20 seconds.
5. Press the **reset button**. That's like a power loss. The board restarts, zeroes again, and the
   log is still there. Press `s` to show the record count.
6. Press `d` to dump the log as CSV and show the readings from the "flight".

On a desk the board can't drop 5 m, so it won't reach `DESCENT` or `LANDED` by itself during a
demo. That's why step 5 uses the reset button.

## 8. Saving the log and opening it in Excel

1. Start capturing the terminal output to a file *before* pressing `d`:
   - Tera Term: **File > Log...**, choose a file name like `flight.csv`, click **Save**.
   - PuTTY: before opening the session, go to **Session > Logging**, pick *Printable output*
     and a file name like `flight.csv`.
2. Press `d` and wait for `#END_LOG`.
3. Stop the log (Tera Term: **File > Stop Logging**, or close PuTTY).
4. Open the file in a text editor and delete everything above the `boot,time_ms,...` header line
   and the `#END_LOG` line at the end. Then open it in Excel.

CSV columns:

| Column | Unit |
|---|---|
| `boot` | Power-up number |
| `time_ms` | Milliseconds since that power-up |
| `state` | 0 = CAL, 1 = PAD, 2 = ASCENT, 3 = DESCENT, 4 = LANDED |
| `pressure_hpa` | hPa |
| `altitude_m` | Metres above the launch site |
| `temp_c`, `humidity_pct` | °C, % relative humidity |
| `accel_x_g`, `accel_y_g`, `accel_z_g` | g |
| `gyro_x_dps`, `gyro_y_dps`, `gyro_z_dps` | Degrees per second |

## Troubleshooting

| Problem | Try |
|---|---|
| No COM port in Device Manager | Use a different (data) USB cable, plug into the **USB ST-LINK** port, or install the ST-LINK driver that comes with STM32CubeIDE. |
| Terminal shows garbage characters | Speed must be 115200. |
| Terminal shows nothing | Press the reset button. Close any other program using the COM port (only one can open it at a time, including another terminal). |
| `Flash log FAILED to start, not logging` | Power-cycle the board (unplug and replug USB). The readout still works, but nothing is saved. |
| Dump or erase says `Refused: in flight` | Press reset to return to PAD. |
| Altitude drifts a few metres over time | Normal for a barometer as the weather changes. Reset re-zeroes it. |
| Random jumps in the readings | The I2C bus timing in ST's driver is set for 80 MHz while the board runs at 120 MHz, so the bus is faster than spec. Check this first. |
