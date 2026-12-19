# ESP32-S3 soil moisture sensor that relies on good ol' ULP co-processor

This idea popped into my head when I needed a way to power my ESP32 without leaving it wired to a power outlet 24/7. Specifically, the ULP RISC-V co-processor within the ESP32-S3 powers the soil module, reads its analog output, and decides if the soil is dry, all while the main CPU deep-sleeps.
The CPU wakes only when the soil gets dry, goes wet again, or for an hourly heartbeat. It then connects to Wi-Fi, publishes to MQTT, and sleeps again.

## Wiring

| Soil module | ESP32-S3                                              |
|-------------|-------------------------------------------------------|
| VCC         | GPIO5 (the ULP switches it on only while sampling)    |
| GND         | GND                                                   |
| AO          | GPIO4                               |
| DO          | This one remains unplugged                            |


## Build

```
idf.py set-target esp32s3
idf.py menuconfig        # You'll want to tweak the Wi-Fi and MQTT credentials within Soil ULP Config before you start this up
idf.py build
idf.py -p COMx flash monitor # COM4 in my case; you'll find the specific port under the Ports (COM & LPT) section of Device Manager
```

## First-time Calibration

I'll recommend calibrating the ESP32-S3 + soil sensor combo before you shove it into the soil. 
1. Start things off by flashing the ESP32-S3 with the Build instructions mentioned above. 
2. Once that's done, you'll want to hold it in dry air, and use the flash monitor on ESP-IDF to note its value. This will be the SOIL_RAW_DRY stat.
3. Then, you can put the probe in a glass of water to get the SOIL_RAW_WET value. 
4. Finally, you'll want to pick DRY_PCT (notify at or below; I've set the default value at 30%) and WET_PCT (re-arm at or above; this one's default value is 40%). The gap between them is the hysteresis.

Depending on your specific LM393 module, it may read high when dry and low when wet. If yours is the
other way round, swap the two raw values and everything still works.

If you've set up everything correctly, the ESP32-S3 will appear as an MQTT device.

## Comparing the three modes

This project has two extra modes, for folks who want to use the CPU instead of the ULP co-processor. 

| Mode        | What happens                                                                                                    |
|-------------|-----------------------------------------------------------------------------------------------------------------|
| MODE_ULP    | CPU remains asleep. ULP reads the ADC, while the main CPU wakes only for events (This would be the default mode)|
| MODE_TIMER  | CPU is responsible for reading the ADC values, and it goes to sleep afterwards                                  |
| MODE_ACTIVE | CPU never sleeps and works tirelessly (while sipping a lot of energy)                                           |
