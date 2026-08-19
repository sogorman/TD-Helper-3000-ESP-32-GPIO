# TOM! ESP32 PoE Network Button

A PoE-powered Ethernet GPIO network button built around the **Waveshare ESP32-S3-POE-ETH** and a large illuminated **TOM!** pushbutton.

The device is intended to be a clean, single-cable control surface: Ethernet provides both network connectivity and PoE power, while the button can trigger one or more UDP, TCP, HTTP GET, or HTTP POST actions.

## Hardware

- Waveshare ESP32-S3-POE-ETH / ESP32-S3-ETH with PoE module
- ESP32-S3, 240 MHz
- W5500 Ethernet
- PoE power
- Large momentary illuminated RGB pushbutton
- Button used for this build: https://www.amazon.com/dp/B0D9XWSSX8

The illuminated button in this build is **common-anode RGB**: it has a common positive connection and separate Red, Green, and Blue negative connections.

## Default GPIO Assignment

| Function | ESP32 GPIO | Notes |
|---|---:|---|
| TOM! pushbutton | GPIO 17 | Active LOW, dry contact to GND |
| Red LED control | GPIO 38 | Configurable in web UI |
| Green LED control | GPIO 39 | Configurable in web UI |
| Blue LED control | GPIO 40 | Configurable in web UI |

The firmware validates GPIO assignments to prevent RGB outputs from colliding with enabled trigger inputs.

## Button Contact Wiring

The pushbutton contact is separate from the RGB LED connections.

```text
GPIO 17 ---- TOM! button NO contact
GND -------- TOM! button COM contact
```

Trigger 1 is configured **Active LOW** and uses the ESP32 internal pull-up.

## RGB Wiring

### Recommended production wiring: low-side MOSFET drivers

For a robust build, use one N-channel MOSFET per color instead of asking the ESP32 GPIO to sink the LED current directly.

```text
ESP32 3.3V ---------------- RGB COMMON +

RGB RED   - ---- Drain  MOSFET ---- Source ---- GND
                         Gate
                          |
                       GPIO 38

RGB GREEN - ---- Drain  MOSFET ---- Source ---- GND
                         Gate
                          |
                       GPIO 39

RGB BLUE  - ---- Drain  MOSFET ---- Source ---- GND
                         Gate
                          |
                       GPIO 40
```

With low-side MOSFET drivers, configure the RGB outputs as **Active HIGH**:

- GPIO HIGH = color ON
- GPIO LOW = color OFF

Suitable small logic-level MOSFETs include 2N7002, BSS138, or similar devices appropriate for the measured LED current.

### Direct GPIO sinking

If the RGB LED current has been verified to be safe for direct ESP32 GPIO sinking, the common-anode button can also be wired with RGB+ to 3.3 V and each color cathode directly to its GPIO.

In that arrangement, configure the firmware as **Active LOW**:

- GPIO LOW = color ON
- GPIO HIGH = color OFF

Do not connect a 5 V or 12 V LED load directly to an ESP32 GPIO.

## LED Status Behavior

| Color / Pattern | Meaning |
|---|---|
| Green steady | Ethernet has an IP and the unit is ready |
| Blue | Button action queued or executing |
| Red steady | Network/action failure |
| Red slow blink | Ethernet link/IP unavailable |
| Red → Green → Blue at boot | RGB output self-test |

The web UI also provides manual **Test Red**, **Test Green**, **Test Blue**, and **Test Off** controls.

### Why these colors?

The physical button doubles as a quick diagnostic display:

- **Green** means the box is online and ready.
- **Blue** confirms the button was recognized and the command pipeline is active.
- **Red** means the press was recognized but the resulting network action failed.
- **Blinking red** identifies a network/IP problem before an action is even attempted.

This makes it possible to distinguish a button/input issue from a network/action issue without opening the web interface.

## Firmware Features

Current firmware supports:

- 3 GPIO trigger cards by default
- Up to 12 supported trigger slots in the source
- 4 independent actions per trigger
- UDP
- TCP
- HTTP GET
- HTTP POST
- Per-input debounce and retrigger lockout
- Background network workers
- Configurable RGB status GPIOs and polarity
- Web-based configuration over Ethernet
- NVS/Preferences configuration storage
- Live trigger/action status
- RAM event log and Serial logging
- Manual network action tests
- Manual RGB color tests

## Network Diagnostics

The external RGB indication follows the **actual network worker result**, not only the physical button press.

Typical sequence:

```text
Press TOM! -> BLUE -> GREEN
```

This indicates that the press was detected, the configured action was processed, and the action completed successfully.

```text
Press TOM! -> BLUE -> RED
```

This indicates that the button/input worked, but one or more resulting network actions failed.

For HTTP actions:

- HTTP 200-399 is treated as success.
- HTTP 400-599 is treated as failure and produces the red error state.

## Web Interface

After the ESP32 receives an IP address, browse to the device IP over HTTP.

The UI includes:

- Trigger enable/disable
- Trigger name
- GPIO selection
- Active HIGH / Active LOW input mode
- Debounce time
- Retrigger lockout
- Four network actions per trigger
- Per-action test buttons
- Trigger counters and status
- Event log
- RGB output configuration
- RGB manual test controls

RGB configuration includes:

- Enable / disable
- Red GPIO
- Green GPIO
- Blue GPIO
- Active HIGH / Active LOW
- Blue activity hold time
- Red error hold time

## Building / Flashing

The firmware is located at:

```text
firmware/ESP32_GPIO_Network_Gateway_v4_RGB/ESP32_GPIO_Network_Gateway_v4_RGB.ino
```

It is written for the Arduino ESP32 3.x core.

Required Arduino libraries are provided by the ESP32 Arduino core:

- Arduino
- SPI
- ETH
- Network
- NetworkClient
- NetworkUdp
- WebServer
- HTTPClient
- Preferences

Open the `.ino` file in Arduino IDE, select the appropriate ESP32-S3 target/settings for the Waveshare board, compile, and upload over USB.

## Default Ethernet Pin Configuration

The firmware uses the Waveshare W5500 interface with:

```text
W5500 CS    GPIO 14
W5500 RESET GPIO 9
SPI SCK     GPIO 13
SPI MISO    GPIO 12
SPI MOSI    GPIO 11
```

The W5500 interrupt input is not used; the firmware operates Ethernet in polling mode.

## Safe GPIO Policy

The firmware intentionally avoids GPIOs reserved for the W5500 Ethernet interface, ESP32-S3 boot/strapping functions, PSRAM-related pins, TF-card interface, onboard RGB LED, and UART/debug convenience.

The currently allowed configurable GPIO list is defined in the firmware source and validated before use.

## Initial Bring-Up Checklist

1. Connect Ethernet/PoE.
2. Verify the boot RGB self-test: Red → Green → Blue.
3. Open the web UI.
4. Use Test Red / Green / Blue to verify the three LED channels.
5. Confirm the unit settles to Green after receiving an IP address.
6. Configure Trigger 1 on GPIO 17 as Active LOW.
7. Press TOM! and verify Blue activity indication.
8. Confirm successful actions return the lamp to Green.
9. Intentionally configure a bad destination and verify the lamp turns Red.
10. Disconnect Ethernet and verify the slow Red network-fault blink.

## Debugging

### Button presses do not register

- Verify the button's NO/COM contacts are separate from its LED terminals.
- Check GPIO 17 to GND with a meter while pressing the button.
- Verify Trigger 1 is enabled and Active LOW.
- Check the web event log and Serial output.

### Button works but never lights

- Run the manual RGB tests in the web UI.
- Verify RGB+ is connected to the correct positive supply.
- Verify the button is the common-anode / RGB+ version.
- Verify output polarity matches the driver circuit: Active HIGH with low-side MOSFETs, Active LOW for direct cathode sinking.

### Blue appears, then Red

The GPIO/button path is working. Inspect the action destination, port/URL, timeout, HTTP status, and event log.

### Red blinks while idle

The ESP32 does not currently have a usable Ethernet IP address. Check PoE, Ethernet link, DHCP, cable, and switch port.

## Project Status

Active development. The current hardware target is the TOM! 3D-printed enclosure with Waveshare ESP32-S3-POE-ETH and common-anode RGB illuminated pushbutton.
