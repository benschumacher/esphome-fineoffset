# esphome-fineoffset
An external component for ESPHome that receives weather information from Fineoffset WH2 sensors.

## Quick Start

### Configuration Example

```yaml
esphome:
  name: fineoffset-example
  
esp32:
  board: esp32dev
  
external_components:
  - source: components

fineoffset:
  - name: FineOffset Radio
    id: fineoffset_radio
    pin: GPIO33

sensor:
  - platform: fineoffset
    fineoffset_id: fineoffset_radio
    name: "Outdoor Sensor"
    sensor_number: 77  # Your WH2 sensor number
    temperature:
      name: "Outside Temperature"
    humidity:
      name: "Outside Humidity"

text_sensor:
  - platform: fineoffset
    name: "Last Sensor Data"
    type: last
```

## Two Receivers on One Board

Declare one hub per receiver pin, and set `fineoffset_id` on every sensor and text sensor:

```yaml
fineoffset:
  - id: radio_a
    pin: GPIO33
  - id: radio_b
    pin: GPIO32

sensor:
  - platform: fineoffset
    fineoffset_id: radio_a
    sensor_number: 77
    temperature: {name: Deck Temperature}
  - platform: fineoffset
    fineoffset_id: radio_b
    sensor_number: 142
    temperature: {name: Freezer Temperature}
```

Two limits:

- `packages/wh2.yaml` sets no `fineoffset_id`, so it fails validation when there are two hubs.
- Saved sensor numbers are keyed only by the YAML `sensor_number`. Using the same `sensor_number` on both hubs makes
  them share one saved record.

## Battery Swaps & Changing Sensor Numbers

WH2 sensors pick a **new random sensor number every time they power up**, so a battery swap breaks a hardcoded
`sensor_number`. The sensor platform can follow the new number automatically:

```yaml
sensor:
  - platform: fineoffset
    sensor_number: 77               # configured sensor number (default; overridable from HA)
    timeout: 30min                  # silence before readings go unknown / following is allowed (default 30min)
    follow_new_sensor_number: true  # default false
    configured_sensor_number: { name: Deck Configured Sensor No. }  # number: configured sensor number, editable
    active_sensor_number:     { name: Deck Active Sensor No. }      # text: sensor number readings come from
    online:                   { name: Deck Sensor Online }          # active sensor number heard within `timeout`
    sensor_number_update:     { name: Deck Sensor No. }             # Up-to-date / Update available
    apply_new_sensor_number:  { name: Deck Apply New Sensor No. }   # make the active number the configured one
    temperature:              { name: Deck Temperature }
    humidity:                 { name: Deck Humidity }
```

Rules:

- **Follow:** if the active sensor number is silent for `timeout`, and a sensor number no other sensor config claims has been
  heard at least twice within the last `timeout`, readings switch to it and `sensor_number_update` turns on
  ("Update available").
- **Silence alone never changes the sensor number.** After `timeout`, `online` turns off and `temperature` and
  `humidity` report unknown until the sensor is heard again.
- **Snap-back:** if the configured sensor number is heard again, the sensor reverts and `sensor_number_update` clears. Wrongly
  following a neighbor's sensor during an outage self-corrects. After a reboot, the snap-back window restarts from boot time;
  a packet from the original sensor number arriving after boot will still trigger a snap-back.
- **Apply:** pressing `apply_new_sensor_number` (or setting `configured_sensor_number`) makes it permanent and clears
  `sensor_number_update`.
- Configured and active sensor numbers **persist across reboots**. Changing `sensor_number` in YAML and reflashing discards them.

WH2 packets carry **no battery status**, so `online` is the dead-battery signal. See
[`docs/home-assistant-package.yaml`](docs/home-assistant-package.yaml) for repeating HA alerts, a one-tap "Apply"
notification action, and a dashboard card that only shows the apply button when needed.

## Finding Sensor Numbers

The `unknown` text sensor lists sensor numbers heard recently. A number appears after two valid
packets less than 30 minutes apart, and drops off after 30 minutes of silence:

```yaml
text_sensor:
  - platform: fineoffset
    name: Heard Sensor Numbers
    type: unknown
```

A state such as `23 (-18°C), 178*` means `178` is used by one of your sensor configs (`*`) and `23` is not; its
temperature is shown so you can tell which physical sensor it is. After a reboot Home Assistant shows
`unknown` until a number qualifies; `none` means everything listed earlier has since gone quiet.

## Reusable Sensor Package

`packages/wh2.yaml` defines one sensor with all of its management entities. ESPHome can
pull it straight from this repository (remote packages with `vars` need ESPHome 2025.3 or newer).
The package only defines sensors, so you still declare the component and the receiver:

```yaml
external_components:
  - source: github://benschumacher/esphome-fineoffset@main

fineoffset:
  pin: GPIO10    # receiver data pin

packages:
  wh2:
    url: https://github.com/benschumacher/esphome-fineoffset
    ref: main
    refresh: 1d
    files:
      - path: packages/wh2.yaml
        vars: {label: Deck, number: 178}    # entity name prefix, sensor number
      - path: packages/wh2.yaml
        vars: {label: Freezer, number: 23}
```

## Development & Testing

### Using Docker (Recommended)

No local Python or ESPHome installation required. Use Docker with this convenient alias:

```bash
# Add to ~/.bashrc or ~/.zshrc
alias esphome='docker run -it --rm \
  -v "$PWD:/config" \
  -v "$HOME/.cache/esphome/cache:/cache" \
  -v "$HOME/.cache/esphome/build:/build" \
  -v /etc/localtime:/etc/localtime:ro \
  esphome/esphome:stable'

# Test the example configuration
esphome compile example.yaml

# Validate configuration
esphome config example.yaml
```

### Compile every configuration

This script validates and then compiles `example.yaml` and every `test/*.yaml` in Docker. CI runs it once per file, in
parallel jobs. A new `.yaml` file placed directly in `test/` is picked up automatically.

```bash
script/esphome-test.sh                                          # everything
script/esphome-test.sh example.yaml                             # one or more named configs
ESPHOME_VERSION=2026.12.2 script/esphome-test.sh                # a specific ESPHome release
```

The ESPHome version CI uses lives in `.esphome-version`. It says `stable` (follow the newest release); put a release
number there to pin every CI job, for example while working around an upstream breakage.

### Host unit tests

The follow/override logic has host-side tests that link the real component against ESPHome's host platform with a
fake clock (no ESP toolchain needed):

```bash
test/host/run.sh
```

## Hardware Requirements

- ESP32 (recommended) or ESP8266
- 433MHz receiver module (e.g., SYN470R, RXB6)
- FineOffset WH2 compatible weather sensor

## Sensor Compatibility

This component is designed for FineOffset WH2 protocol sensors, including:
- WH2 temperature/humidity sensors
- Compatible third-party sensors using the same protocol

Each sensor transmits on 433MHz using OOK modulation with a unique sensor ID.
