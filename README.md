# mppt_esphome
ESPHome configuration for MPPT solar charge controllers with Bluetooth (BLE)

This project supports multiple MPPT controller models through different configuration files:
- **LiTime controllers** - Use `litime_solar_mppt.yaml` (original implementation)
- **SolarLife controllers** - Use `solarlife_solar_mppt.yaml` (new implementation)

The controllers communicate via MODBUS over BLE, allowing this ESPHome project to interact with them directly on an ESP32 microcontroller.

### Usage - LiTime
 - litime_solar_mppt.h should not need to be modified in order to get the default functionality out of this project.
 - In litime_solar_mppt.yaml, update the values in `substitutions` to match your needs (at least the liTimeMacAddress will need to be updated to match your device. You can determine your device's MAC by using a BLE scanner on Android or iOS.)

### Usage - SolarLife
 - solarlife_solar_mppt.h should not need to be modified in order to get the default functionality out of this project.
 - In solarlife_solar_mppt.yaml, update the values in `substitutions` to match your needs (at least the solarlifeMacAddress will need to be updated to match your device. You can determine your device's MAC by using a BLE scanner on Android or iOS.)

### Supported device(s)

**LiTime MPPT Controllers:**
 - LiTime BT-LTMPPT4860
 - LiTime BT-LTMPPT2430
 - HQST M4860N

**SolarLife MPPT Controllers:**
 - SolarLife X45 10A
 - Other SolarLife models using the MODBUS protocol

More information: It looks like HQST and LiTime both put their name on this controller. The base model is called the M4860 or M4860N (Negative ground). I think the OEM is Helios which lists the model as Venus-M4860 or Venus-M4860N

SolarLife controllers follow a more standardized MODBUS protocol over BLE and are compatible with the Python client available in the `solarlife-mppt-ble-client` project.

### Getting started with ESPHome
If you don't yet have any experience with ESPHome, I recommend looking here for guidance: https://esphome.io/guides/getting_started_command_line
I use the command line to compile and upload my configurations to my ESP32 board(s) and therefore don't have any experience with the ESPHome web interface (glancing through the docs, I don't know how to use a header file like `litime_solar_mppt.h` that is used in this project, so the CLI is probably your best bet.)
Here are instructions to install ESPHome manually (which is what I did.) https://esphome.io/guides/installing_esphome

Once that is done, you can run commands such as these from the root of this project:

**For LiTime controllers:**
```bash
esphome compile litime_solar_mppt.yaml     # Compile without uploading
esphome run litime_solar_mppt.yaml         # Compile and upload to a connected board
```

**For SolarLife controllers:**
```bash
esphome compile solarlife_solar_mppt.yaml  # Compile without uploading
esphome run solarlife_solar_mppt.yaml      # Compile and upload to a connected board
```

### Disclaimer

This is not an official library endorsed by the device manufacturer. LiTime and all other trademarks in this repo are the property of their respective owners and their use herein does not imply any sponsorship or endorsement. Further, all code contained herein is provided "as is" without guarantees of performance or suitability; use it at your own risk.