# Wiring: ESPDUINO-32 + MCP2515 to DiveCAN Jr

Bench testing only, never for diving. Wire with everything unpowered.

**Before powering up, unplug the solenoid or isolate the oxygen.** The head
fires the solenoid by itself when PPO2 is below setpoint. The lowest setpoint it
accepts is 0.40, so in air (about 0.21) it will always try to add oxygen.

## ESP32 to MCP2515 module

| MCP2515 pin | ESP32 GPIO | UNO-style header position |
|---|---|---|
| VCC | 5V | 5V |
| GND | GND | GND |
| CS | IO5 | D10 |
| SI (MOSI) | IO23 | D11 |
| SO (MISO) | IO19, **through the divider below** | D12 |
| SCK | IO18 | D13 |
| INT | not connected | |

The common blue module needs 5 V for its CAN chip, so SO also swings to 5 V,
which is too much for an ESP32 pin. Drop it with two resistors:

    MCP2515 SO ---[1k]---+--- IO19
                         |
                        [2k]
                         |
                        GND

If your module has separate 3.3 V logic and 5 V transceiver supplies, skip the divider.

## To the Jr bus connector

Pin order is from the JR+ 1.1 board files. Go by the labels printed on your own board.

| Jr label | Connects to | DiveCAN cable colour |
|---|---|---|
| GND | ESP32 GND and MCP2515 GND | Black |
| V+ | **Nothing. Leave it open** | Red |
| EN | IO26 (D2) through a 1k resistor | Green |
| C_H | MCP2515 CANH | White |
| C_L | MCP2515 CANL | Orange |

- **V+** connects to the Jr's battery through a fuse. It would damage the ESP32.
- **EN** is what wakes the head. With only CAN H and L connected it stays asleep.
- **Power the Jr from its own battery.** Do not join battery negative to GND:
  that bypasses the Jr's reverse-polarity protection.
- The 120 ohm jumper on the MCP2515 module can stay fitted on a short bench lead.

## Using it

- **Graphic:** join Wi-Fi `DiveCAN-Handset`, password `divecan-bench`, open http://192.168.4.1
- **Text:** Serial Monitor at 115200, type `help`

The head stays off until you press **Turn head on** or type `on`.
**Calibrate** overwrites the calibration stored in the head.

## If it does not connect

| You see | Check |
|---|---|
| MCP2515 not answering | Module power, CS/SI/SO/SCK wires |
| Waiting for head, "Unacknowledged" rising | Jr battery, EN wire, CANH/CANL swapped, GND |
| BUS TURNOFF FAIL | Something else is holding EN low |
