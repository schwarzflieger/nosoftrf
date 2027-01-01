# What it is
A drop-in replacement for the `SoftRF` firmware for the Radiomaster XR1 receiver and other supported hardware (see [Custom DIY HW using Semtech LR2021 radio](#custom-diy-hw-using-semtech-lr2021-radio))

# Why?
Due to architectural limitations, `SoftRF` cannot handle load well in congested
radio environments. If, for example, more than 10 devices are transmitting
simultaneously, it will start dropping frames. While attempting to fix some issues in
`SoftRF`, I realized it contains numerous bugs and design flaws — essentially, it’s FUBAR

# What protocols does `NoSoftRF` support?
FANET, FLARM, ADS-L, ADS-B.

# What regions are supported?
multi-region support is implemented

# Is there frequency hopping for FLARM?
Yes

# Web Portal to change setting
After start `NoSoftRF` opens an Access Point. Connect to it and go to `192.168.1.1` to open the portal:

<p align="left">
  <a href="images/nosoftrf.web.portal.png" target="_blank">
    <img src="images/nosoftrf.web.portal.png">
  </a>
</p>


# What's the main differences from `SoftRF`
- `NoSoftRF` is stateless. Upon receiving a radio packet it is simply converted to MAVLink/MSP
and sent over UART. This allows an "unlimited" number of planes to be received and handled.
There's a [VehicleCache](#VehicleCache) used for speed, vertical speed and
course over the ground calculations though.
- Since packets are sent over UART immediately upon reception, there are no UART-blocking
issues like in `SoftRF`. To further reduce the chance of blocking, RX and TX buffers are
set to 512 bytes, and the communication speed is set by default to 115200 baud.
- Transmission begins only after at least one `mavlink_gps_raw_int_t` packet is received and
a 3D GPS fix is confirmed.
- `NoSoftRF` supports UART passthrough if more then one hardware UART present.
- `NoSoftRF` supports LBT because it is required by some protocols (FANET, ADS-L).
- `NoSoftRF` has only one dependency unlike `SoftRF` that has shit load of dependencies
   and also requires specific framework versions otherwise the firware won't fit into flash

# VehicleCache
`VehicleCache` used for speed, vertical speed and course over the ground calculations.
It's size is defined by the `VEHICLE_CACHE_SIZE` preprocessor macro (default 64).
If the cache is full, the oldest entry is reused. Additionally the cache is cleaned up
periodically to remove outdated entries.
The idea is that not every protocol codec can provide speed, vertical speed and
course over the ground. A codec shall provide at least lat, lon, and altitude then the
rest can be calculated in the `VehicleCache`. It only calculates specific value
if codec marks it as invalid.

# Why `FALARM` used instead of `FLARM`?
Due to legal considerations. `FLARM` is a registered trademark, and its use may require
permission. `SoftRF` refers to it as `Legacy`

# Is it legal to transmit `FLARM` packets?
No, not if you want to operate legally. `FLARM` devices do not require registration or
licensing from aviation authorities like the `FAA` or `LBA`. They operate in the ISM band,
where unlicensed users are generally allowed to transmit.

However, the FLARM protocol and trademark are protected, and unauthorized use may raise
legal issues. While enforcement against hobbyist or DIY devices may seem unlikely,
it cannot be ruled out.

That said, we recommend operating within legal limits.
Note: Receiving and decoding FLARM packets, on the other hand, is perfectly legal.

# Can real `FLARM` devices properly receive `NoSoftRF` `FALARM` packets?
No idea. Of course, I have not attempted to transmit `FLARM` packets using `NoSoftRF`.

# Is transmitting/receiving `FANET` packet legal?
Yes

# So, how do you use `NoSoftRF` yourself?
I daisy-chain two XR1 receivers: one transmits/receives FANET packets, and the other
receives only FLARM packets:
![](images/xr1.daisy.chain.jpg)

# Does `NoSoftRF` support UART passthrough for daisy-chaining on XR1?
Yes. Just solder another connector to the second UART of the `XR1` and connect
second `XR1` to it.

# Why there's MAVLink and MSP support? What should I choose?
`MSP` support is added just for convenience. It allows to use a single `MSP` port for
both the `XR1` and a Bluetooth dongle. Typically, an OTG cable is used to configure
`iNav` in the field via a smartphone. However, on some of my planes, accessing the
USB connector is a real pain, so I almost always use the Bluetooth dongle for configuration.

Aside from that, there’s no significant difference between using one protocol or the other.
Choose whichever works best for your use case.

Note: It's unknown if `MSP` related changes will ever be pulled into `iNav`, so I
include the diff if you need that. Becuase without these changes `MSP` won't work.

# Why speedfilter in VehicleCache?
Note: as of release 3.0.0 speed filter functionality is removed but I could add it later.

The `FLARM` codec uses timestamps to encode and decode packets. If the timestamps
on the transmitter and receiver sides are not equal, the decoded data will be invalid.

`FLARM` v6 packets use the same cipher for 64 seconds, while v7 packets use it for
16 seconds. A CRC is added to all `FLARM` packets, but it only protects packet
integrity while transmitted over the air. If there is a timestamp mismatch, it is
not possible to determine whether the decoded packet is correct.

A packet sent during the last second of a 64- or 16-second window may not align
perfectly between transmitter and receiver and therefore be decoded incorrectly,
resulting in invalid coordinates and altitude. This creates the so-called
`last second jump` problem. Such invalid packets can still be filtered out by
calculating the speed between the last known valid coordinates and the newly
decoded coordinates.

To reduce the probability of incorrectly decoded packets, the system time should be
set exactly when the next second starts. However, due to UART latency, it is not
possible to synchronize the time perfectly. Therefore, the speed filter is still required.

The speed filter can be disabled by removing the `ENABLE_SPEED_FILTER` define.

# Can I use `XR1` devices as a ground station to receive `FLARM` and `FANET` signals?
Sure. Use [softrftest](https://github.com/schwarzflieger/softrftest) program to
communicate with the `XR1` flashed with `NoSoftRF`.

As an example here is screenshot of a server written in python that I run locally
to show planes on a map (map is blured intentionally):
[<img src="images/adsb-map.Screenshot_2026-04-29_22-16-20.resized.jpg">](images/adsb-map.Screenshot_2026-04-29_22-16-20.jpg)

# I set Wi-Fi to switch off after 5/10 min but it never switches off
If a client is connected, Wi-Fi AP will never switch off. Disconnect all clients from
the AP and it will switch off after configured time out.

# Custom DIY HW using Semtech LR2021 radio
To allow ADS-B reception additionally the LR2021 from Semtech could be used. The following cheap components could be
acquired and soldered together according to the provided schematics below:

- Any `ESP32-C3` development board (~2.5 Eur)
- Ebyte `E80-900M2212S` (~7.5 Eur)

As the `ESP32-C3` development board I used this one:

<a href="images/ESP32-C3-Plus-Mini-1-SuperMini.jpg.webp" target="_blank">
  <img src="images/ESP32-C3-Plus-Mini-1-SuperMini.jpg.webp" width="600">
</a>


Solder the `E80-900M2212S` module to the `ESP32-C3` using the follwong schematics as it
is suggested in the module's datasheet:

<a href="images/e80-900M2212S.schematics.png" target="_blank">
  <img src="images/e80-900M2212S.schematics.png" width="600">
</a>


Note: no need for any additional components, just wire them together

Note: `E80-900M2212S` needs 3v3 to operate! Power it using 5V and you'll kill it


The following table maps the modules signals and ESP32-C3 GPIOs:

| Signal | ESP32-C3 GPIO |
|:-------|:--------------|
| MISO   | GPIO5         |
| MOSI   | GPIO6         |
| SCK    | GPIO4         |
| SS     | GPIO7         |
| BUSY   | GPIO3         |
| DIO9   | GPIO1         |
| RESET  | GPIO2         |
| RX     | GPIO21        |
| TX     | GPIO20        |


Here is the resulting HW:

<p align="left">
  <a href="images/custom_hw_1.jpg" target="_blank">
    <img src="images/custom_hw_1.jpg" width="35%">
  </a>
  <a href="images/custom_hw_2.jpg" target="_blank">
    <img src="images/custom_hw_2.jpg" width="35%">
  </a>
</p>

The antenna on the picture is a spring antenna (Kugelschreibtenna) tuned to 1090 MHz but I would
recommend to get similar dipole antenna that `Radiomaster XR1` uses and shorten it for 1090 MHz.


Select `custom_lr2021` in the Platformio's `Project Tasks` to build the firmware for this HW

Note: this custom HW does not support UART passthrough. So it should be placed as the last module
      in the daisy-chain.

# Updating the firmware
`NoSoftRF` starts a web portal for changing settings and flashing firmware OTA. If `SoftRF`
or `NoSoftRF` is already installed, the new firmware can be uploaded via its web page (use firmware.bin).

If OTA fails or bricks the XR1, see the [Flashing](#flashing) section below.
In this case a USB-UART dongle is required, providing 3.3V RX/TX lines and a separate
5V pin to power the XR1

# Flashing:
1. Compile the project
2. Go to ${ProjectDir}
3. Connect XR1 to the USB-UART dongle
4. While keeping the receiver button pressed, connect the USB-UART dongle to the USB, so that
  it boots into the `bootloader` mode
5. Run the `scripts/flash.sh` script from the project dir and it will do
6. It is suggested to power cycle the receiver after flashing
7. If still something is wrong it is suggested to erase receiver flash first
   and then flash it again. To erase the flash do the following:
   Boot it into the `bootloader` mode and use the following command
   ```bash
   esptool.py --port /dev/ttyUSB0 erase_flash
   ```
Note: adjust `/dev/ttyUSB0` with your device name of course (also in the `flash.sh` script)

Note2: boot_app0.bin is not generated but copied over by
       a python script `copy_bootapp.py` included into the project.
       If that doesn't work for some reason then you can manually
       copy it over from its default location.
       Default location on Linux is:
       `/home/${USER}/.platformio/packages/framework-arduinoespressif32/tools/partitions/boot_app0.bin`

# Tools needed to be installed first to compile the project yourself
1. Install Visual Studio Code
2. Install PlatformIO IDE extension
3. Open the project folder in VS Code
4. Wait for dependencies to install
5. Build the project (✔ button or `pio run`)
6. (Optional) Upload using `pio run --target upload`

# Links:
- https://mavlink.io/en/messages/common.html#ADSB_EMITTER_TYPE
- https://github.com/3s1d/fanet-stm32/blob/master/Src/fanet/radio/protocol.txt
- https://blog.z2labs.io/article/plane-spotting-with-semtechs-lr2021-
- https://hackmag.com/coding/ads-b-guide
- https://globe.adsbexchange.com/

