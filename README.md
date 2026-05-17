# What it is
A drop-in replacement for the SoftRF firmware for the Radiomaster XR1 receiver

# Why?
Due to architectural limitations, SoftRF cannot handle load well in congested
radio environments. If, for example, more than 10 devices are transmitting
simultaneously, it will start dropping frames. While attempting to fix some issues in
SoftRF, I realized it contains numerous bugs and design flaws — essentially, it’s FUBAR

# What protocols does NoSoftRF support?
Currently, only FANET and FLARM are supported, as these are the protocols actively used in my region.

# What regions are supported?
Only EU at the moment (868.2 MHz for FANET and 868.2 MHz for FLARM). However,
multi-region support should be straightforward to add.

# Is there frequency hopping for FLARM?
No, not yet. The frequency is fixed at 868.2 MHz. To avoid interference with the crowded
868.2 MHz used by FANET, a frequency-slot switching mechanism should be implemented.
In the EU, only two frequency slots are available: 868.2 MHz and 868.4 MHz. The firmware
should ideally switch between these slots to transmit and listen. Until this mechanism is
implemented, 868.2 MHz is used, as SoftRF also uses this frequency on the XR1.

# What's the main difference from SoftRF
`NoSoftRF` is stateless. Upon receiving a radio packet it is simply converted to MAVLink/MSP
and sent over UART. This allows an "unlimited" number of planes to be received and handled.
There's a `VehicleCache` used for vertical speed calculation though. It's size is
defined by the `VEHICLE_CACHE_SIZE` preprocessor macro (default 64). If the cache is full,
vertical speed is reported as 0.
Since packets are sent over UART immediately upon reception, there are no UART-blocking
issues like in SoftRF. To further reduce the chance of blocking, RX and TX buffers are
set to 512 bytes, and the communication speed is set by default to 115200 baud.

Transmission begins only after at least one `mavlink_gps_raw_int_t` packet is received and
a 3D GPS fix is confirmed.

# Why `FALARM` used instead of `FLARM`?
Due to legal considerations. `FLARM` is a registered trademark, and its use may require
permission. SoftRF refers to it as `Legacy`

# Is it legal to transmit `FLARM` packets?
No, not if you want to operate legally. `FLARM` devices do not require registration or
licensing from aviation authorities like the `FAA` or `LBA`. They operate in the ISM band,
where unlicensed users are generally allowed to transmit.

However, the FLARM protocol and trademark are protected, and unauthorized use may raise
legal issues. While enforcement against hobbyist or DIY devices may seem unlikely,
it cannot be ruled out.

That said, we recommend operating within legal limits.
Note: Receiving and decoding FLARM packets, on the other hand, is perfectly legal.

# Can real `FLARM` devices properly receive NoSoftRF `FALARM` packets?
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
The `FLARM` codec uses timestamps to encode and decode packets. If the timestamps
on the transmitter and receiver sides are not equal, the decoded data will be invalid.

`FLARM` v6 packets use the same cipher for 64 seconds, while v7 packets use it for
16 seconds. A CRC is added to all `FLARM` packets, but it only protects packet
integrity while transmitted over the air. If there is a timestamp mismatch, it is
not possible to determine whether the decoded packet is correct.

Currently, the Unix epoch time in microseconds sent by the FC is stored only in
seconds. This introduces a 1-second overlap window. The timestamps may either match
perfectly or only match for part of a second. This creates the so-called
`last second jump` problem.

A packet sent during the last second of a 64- or 16-second window may therefore be
decoded incorrectly, resulting in invalid coordinates and altitude. Such invalid
packets can still be filtered out by calculating the speed between the last known
valid coordinates and the newly decoded coordinates.

To reduce the probability of incorrectly decoded packets, the system time should be
set exactly when the next second starts. This could be improved on the `NoSoftRF`
side. However, due to UART latency, it is not possible to synchronize the time
perfectly. Therefore, the speed filter is still required.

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

# Updating the firmware
NoSoftRF starts a web portal for changing settings and flashing firmware OTA. If SoftRF
or NoSoftRF is already installed, the new firmware can be uploaded via its web page (use firmware.bin).

If OTA fails or bricks the XR1, see the [Flashing](#flashing) section.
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

# Tools needed to be installed first
1. Install Visual Studio Code
2. Install PlatformIO IDE extension
3. Open the project folder in VS Code
4. Wait for dependencies to install
5. Build the project (✔ button or `pio run`)
6. (Optional) Upload using `pio run --target upload`

# Links:
https://mavlink.io/en/messages/common.html#ADSB_EMITTER_TYPE  
https://github.com/3s1d/fanet-stm32/blob/master/Src/fanet/radio/protocol.txt


