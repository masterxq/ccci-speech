# ccci-speech

Speech path of the modem during calls on MediaTek phones whose modem is reached through CCCI. The service switches
speech on and off over `/dev/ccci_aud`, keeps the hostless PCM between modem and codec open, loads the speech
enhancement parameters of the device into the modem and passes call volume and microphone mute to the modem.
Written for the MediaTek MT6785 (Motorola Moto G60s) with the `mt6785_mt6359` sound card; the kernel provides the
CCCI ports `/dev/ccci_aud`, `/dev/ccci_raw_audio` and `/dev/ccci_raw_usip`.

## How it works

- The service watches the controls of the sound card. When the UCM verb "Voice Call" switches on the route
  `PCM_2_PB_CH1 ADDA_UL_CH1` (WirePlumber selects the verb while ModemManager reports a call), it sends "speech on"
  (48 kHz) and opens the hostless PCM `Hostless_Speech` in both directions; when the route goes off it closes the
  PCMs and sends "speech off". Without a call it blocks in `poll()` without timers.
- Echo cancellation and noise reduction run in the modem with the parameters of the device: the service writes the
  parameter block for the output device and volume step into the shared memory area USIP (`/dev/ccci_raw_usip`)
  and announces it with the speech info packet, again when the output device (receiver, speaker, headset,
  headphones) or the volume step changes during the call. The speaker is recognised by the route
  `I2S3_CH1 PCM_2_CAP_CH1` or, where the kernel leads it through the audio DSP, by `Speaker DSP Mode` = `Call`.
  On that way the packet announces the output of the DSP as external echo reference, unless `Speaker DSP State` is `Direct`.
- Volume and mute: the service adds the controls `Modem Voice Playback Volume` (0..40, -40..0 dB) and
  `Modem Voice Capture Switch` to the card. The UCM verb names them as hardware volume and mute, so the volume
  and mute of PipeWire reach the modem as digital downlink/uplink gain and uplink mute. On the receiver the
  service also sets the analog gain `Handset Volume` from the gain tables.
- Bluetooth: with the verb "Voice Call Bluetooth" (route `PCM_2_PB_CH1 DL2_CH1`) PipeWire carries the speech;
  the service opens no hostless PCM and uses the headset parameters at the loudest step with unity uplink gain.

## Parameter file

The service needs a parameter file (default `/etc/ccci-speech/parameters.bin`, option `-x <file>`); without a
valid one it logs the reason and exits with status 78. The format is described in
[src/speech-params.h](src/speech-params.h). `tools/ccci-speech-params.py` writes a file from a text description;
the package ships `/usr/share/ccci-speech/parameters-example.bin`, built from
[data/parameters-example.txt](data/parameters-example.txt): no parameter blocks (the modem uses its defaults),
downlink gain -40..0 dB over the volume.

The file `/run/ccci-speech.override` (read at the start of every call) overrides fields of the speech info packet:
`ext=<n>` (external device), `mic=<ms>` (reference delay), `param=0` (no parameter block).

## Usage

    ccci-speech [-v] [-x <file>]                  service
    ccci-speech [-x <file>] check                 load and check the parameter file
    ccci-speech [-x <file>] gains <device> <step> <band>
    ccci-speech [-x <file>] [-z <n>] block <device> <step> <out>
    ccci-speech [-x <file>] [-i <index>] [-e] packet <device> <out>
    ccci-speech [-x <file>] [-i <index>] [-z <n>] usip <device> <step> <out>
    ccci-speech [-x <file>] test <seconds>        speech on without the UCM verb
    ccci-speech dump <out>                        copy the USIP area into a file

`block`, `packet`, `usip` and `gains` show what the modem gets, without a modem. The systemd unit
`ccci-speech.service` is installed but not enabled.

## Building

    make && make check && make install DESTDIR=...

Needs a C compiler, the Linux UAPI headers and Python 3 (example file and tests). `debian/` builds the Debian
package; `debian/build.sh` builds it in a container.

## License

GPL-2.0-or-later. Developed with AI assistance.
