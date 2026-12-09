# Zigbee Temperature Sensor

A DIY Zigbee temperature sensor based on ESP32-C6 or ESP32-H2 and a DS18B20 digital temperature sensor. Built with ESP-IDF and designed for integration with Zigbee2MQTT.

## Features

- Native Zigbee connectivity without Wi-Fi or an MQTT client on the device.
- DS18B20 temperature measurements over 1-Wire.
- Automatic temperature reporting and network commissioning.
- Reporting suspension when the sensor is unavailable and resumption after recovery.
- Support for ESP32-C6 and ESP32-H2.

## Device information

| Property | Value |
| --- | --- |
| Manufacturer | Zigbee Home |
| Model | ZH-TS-01 |
| Zigbee role | End Device |
| Endpoint | 10 |
| Profile | Home Automation (0x0104) |
| Temperature cluster | `msTemperatureMeasurement` (0x0402) |
| Power | External supply |

## Hardware

- Seeed Studio XIAO ESP32-C6 or ESP32-H2 Super Mini.
- DS18B20 temperature sensor.
- 4.7 kΩ pull-up resistor (typical value).
- Suitable power supply.

### Wiring

| DS18B20 | XIAO ESP32-C6 | ESP32-H2 Super Mini |
| --- | --- | --- |
| VDD | 3.3 V | 3.3 V |
| GND | GND | GND |
| DQ | GPIO0 | GPIO10 |

Connect the pull-up resistor between DQ and 3.3 V. Use powered three-wire operation. Verify the pinout of your particular board and sensor before connecting power.

The XIAO ESP32-C6 firmware also configures the board's external antenna selection using GPIO3 and GPIO14. These pins are board-specific; review the antenna configuration before using another ESP32-C6 board.

## Firmware

### Requirements

- ESP-IDF v5.5.6 (tested toolchain).
- ESP Zigbee library 2.0.5.
- `espressif/ds18b20` 0.4.0.
- `espressif/onewire_bus` 1.1.2.
- VS Code with the ESP-IDF extension (optional).

Dependencies are managed by the ESP-IDF Component Manager.

### Build and flash

Open the project in an ESP-IDF terminal. Select the target matching your board:

```sh
idf.py set-target esp32c6
```

Or:

```sh
idf.py set-target esp32h2
```

Build and flash the firmware:

```sh
idf.py build
idf.py -p <PORT> flash monitor
```

Replace `<PORT>` with the serial port of your board, for example `COM11` or `/dev/ttyACM0`. In VS Code, you can use **Build, Flash and Monitor** instead.

The Zigbee channel configuration is available through `idf.py menuconfig`. Keep the secondary channel mask compatible with the coordinator's channel.

## Zigbee2MQTT integration

Save the following external converter as `zh-ts-01.mjs` using the Zigbee2MQTT external converter interface:

```js
import * as m from 'zigbee-herdsman-converters/lib/modernExtend';

export default {
    zigbeeModel: ['ZH-TS-01'],
    model: 'ZH-TS-01',
    vendor: 'Zigbee Home',
    description: 'Zigbee temperature sensor',
    extend: [
        m.identify(),
        m.temperature({reporting: false}),
    ],
    configure: async (device, coordinatorEndpoint) => {
        await device.getEndpoint(10).bind(
            'msTemperatureMeasurement', coordinatorEndpoint,
        );
    },
};
```

Enable Permit join in Zigbee2MQTT, power on a factory-new device and wait for the interview to complete. Disable Permit join afterwards. For an already paired device, use Reconfigure if the binding needs to be restored.

The firmware manages reporting intervals; the converter binds the temperature cluster to the coordinator. Disabling converter-managed reporting prevents it from overriding firmware settings.

### Temperature reporting

| Setting | Value |
| --- | --- |
| Minimum interval | 60 seconds |
| Maximum interval | 600 seconds |
| Reportable change | 0.1 °C |

These are configured Zigbee reporting parameters, not a guarantee of exact MQTT arrival intervals.

Zigbee2MQTT publishes the temperature in degrees Celsius to `zigbee2mqtt/<friendly_name>`. MQTT connectivity is handled by Zigbee2MQTT, not by the sensor.

## Project status

Temperature measurement, Zigbee pairing and reporting have been tested on both supported targets. An ESP32-C6 device is undergoing an extended outdoor stability test. Battery operation and low-power optimization are outside the current scope.
