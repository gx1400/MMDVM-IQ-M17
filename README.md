This is the source code of the MMDVM firmware that supports the D-Star, DMR, System Fusion, P25, NXDN, M17, POCSAG, and FM modes.

It can be used with the SXceiver Pi hat or similar running on a Raspberry Pi, the Pluto SDR, or the Lime SDR. All of the development work is done on a Pi 4 with an SXceiver Pi hat as there are reports of incompatibilities with the Pi 5. It uses the SoapySDR interface that can be found at https://sxceiver.com/

It connects to the MMDVM Host via a UDP link. The corresponding entries at the host end are:

    [Modem]
    Protocol=udp
    ModemAddress=127.0.0.1
    ModemPort=3334
    LocalAddress=127.0.0.1
    LocalPort=3335

This software is licenced under the GPL v2 and is primarily intended for amateur and educational use.

## M17

This fork adds M17 to G4KLX's MMDVM-IQ. The modem code comes from [M17-Project/MMDVM](https://github.com/M17-Project/MMDVM), which restored M17 to the MMDVM firmware after G4KLX removed it. That code is adapted here to MMDVM-IQ's APIs, and the RX matched filter is added to `IO.cpp`. Voice streams, link setup frames, packet mode and EOT are supported over the standard MMDVM protocol v2 commands (0x45 to 0x49).

G4KLX's MMDVMHost no longer has M17. Use [M17-Project/MMDVMHost](https://github.com/M17-Project/MMDVMHost) with the UDP modem settings above and an `[M17]` section enabled.

MMDVM-IQ ignores the host's per-mode TX levels, so the symbol levels in `M17TX.cpp` set the deviation directly. They give about 1.9 kHz outer deviation, the same proportion of nominal as DMR and YSF in this code. The M17 nominal is 2.4 kHz, so check the deviation against your radio and adjust `M17_LEVELA`..`M17_LEVELD` if decoding is marginal.

### M17 Project SX1255 HAT

The [M17 SX1255 HAT](https://github.com/M17-Project/SX1255_HAT-hw) uses the same SoapySX driver as the SXceiver. Set `Type=m17hat`, which differs from the SXceiver profile in three ways:

- **Sample rate:** 125 kS/s instead of 150 kS/s. The HAT has a 32 MHz TCXO, so 150 kS/s (38.4 MHz / 256) isn't available.
- **Reset line:** the profile passes `reset_gpio=25` to SoapySX. This needs a SoapySX build with configurable GPIO lines ([gx1400/sxxcvr](https://github.com/gx1400/sxxcvr)); older builds ignore the argument.
- **Overlay:** the HAT has no ID EEPROM, so load the SX1255 device tree overlay (`dts/` in sxxcvr) from `/boot/firmware/config.txt`.

The HAT has no RF front end. It has separate RX and TX SMA connectors and about +5 dBm out.

### Tests

`tests/m17/run.sh` builds and runs an offline loopback test. It needs only a C++ compiler. It generates M17 from the specification and runs it through MMDVM-IQ's FM demodulator and `CM17RX`, then runs `CM17TX` through the FM modulator and a specification receiver. It checks the sync, polarity, bit-exact frames and the deviation. It then repeats both directions in full duplex through `CFDUDC` (the resampler and IF mixer used with SoapySDR) at the SXceiver (150 kS/s) and M17 HAT (125 kS/s) sample rates.

`tests/m17/protocol_probe.py` talks MMDVM protocol to a running MMDVM-IQ the way MMDVMHost does. Start it with `./MMDVM-IQ tests/m17/probe.ini`, which uses the Multi driver so no SDR is needed. The probe checks the M17 capability bit, the config enable, mode changes, the status buffer space and frame handling.
