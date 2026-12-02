# canzepy

Enumerate the values of a Renault Kangoo ZE through a Bluetooth ELM327 dongle:
query every known register once and print the decoded values, or list the fault
codes stored in its ECUs.

The register tables and the way the car is accessed come from the
[CanZE](https://github.com/fesch/CanZE) Android app, completed with the registers
the [KangooZE](https://github.com/Christiaan-Ghijselinck/KangooZE-apk) app reads.

## Usage

Bind the dongle to an rfcomm port, then run:

```sh
sudo rfcomm bind 0 AA:BB:CC:DD:EE:FF 1

canzepy                          # main and kangoo tables, 33 kWh battery, on /dev/rfcomm0
canzepy --battery 22             # Kangoo with the 22 kWh battery
canzepy --port /dev/rfcomm1      # another port; $CANZEPY_PORT works too
canzepy --table LBC              # every register of one ECU (here the battery controller)
canzepy --table all              # everything
canzepy --filter 'temp|soc'      # only fields whose SID or name matches
canzepy --kind diag              # skip the frames the car broadcasts, only query ECUs
canzepy --format json > dump.json
canzepy --list --table EVC       # show the registers without connecting
canzepy -v                       # log the dialogue with the dongle
canzepy --dtc                    # fault codes stored in every ECU
canzepy --table USM --table UCH  # live values of the body ECUs (lights, wipers, doors...)
```

Values go to stdout, one line per field (`SID value unit name`); frames that got
no answer and the final count go to stderr. The ignition must be on.

## Build

```sh
nix-build          # result/bin/canzepy
```

Without nix: `pip install .` (needs `pyserial`). Tests run against a simulated
dongle: `python -m unittest discover`.

## How the car is accessed

As CanZE does it (`ELM327.java`):

- The dongle is set to CAN 11 bit 500 kbit/s in raw mode:
  `ate0 ats0 ath0 atl0 atal atcaf0 atfcsh77b atfcsd300000 atfcsm1 atsp6`.
- **Free frames**, which the car broadcasts periodically, are captured with a
  receive filter and the monitor: `atcra<id>`, `atma`, then any character to stop.
- **Diagnostic registers** are queried per ECU: `atsh<to>`, `atcra<from>`,
  `atfcsh<to>`, then the request as an ISO-TP single frame (`03222002`). The
  answer's ISO-TP frames are reassembled by canzepy; the ELM sends the flow
  control frame.
- A field is a bit range of the answer: `(raw - offset) * resolution`. A field
  with every bit set is reported as `n/a`.

Only the read services `21` (ReadDataByLocalIdentifier) and `22`
(ReadDataByIdentifier) are ever sent, plus `19` (ReadDTCInformation) with `--dtc`.
Fault codes are never cleared. The tables also list clear-DTC, write and
session commands; those are skipped. The one exception: when dumping an ECU table
that needs a diagnostic session (the charger, BCB), canzepy opens it with `10c0`
and keeps it alive with `3e01`, as CanZE's "all data" screen does. `--no-session`
disables that.

## Register tables

Tables are chosen with `--table`; the default is `main` plus `kangoo`.

- `main` and the per-ECU tables (`LBC`, `EVC`, ...) are copied unmodified from
  CanZE revision `4e6ed2f5` (2019-06), the last one that supported the Kangoo ZE
  and Fluence ZE; current CanZE has dropped both. `main` is CanZE's curated list,
  carries a per-car mask and is filtered for the Kangoo. The per-ECU tables were
  written for the ZOE and CanZE applies them to every car, so on a Kangoo expect
  part of those registers to be refused or to decode to nonsense.
- `kangoo` (`KANGOO*_Fields.csv`) lists the registers the KangooZE app v4.0.5
  reads that `main` lacks. That app ships without source: which registers and
  bits it reads was taken from its compiled code, and names and scaling from
  CanZE's definition of the same bits. Bits CanZE does not describe are given
  raw and named "unidentified".

- `USM`, `UCH` and `UPA` (fuse and relay module, body computer, parking aid) had
  no table in the Kangoo-era CanZE. Theirs come from current CanZE (revision
  `e9554a60`), which describes the ZOE's ECUs at the same addresses. The Kangoo's
  body electronics differ, so treat these values as unconfirmed.

The battery controller answers differently on the two traction batteries, and
`--battery` picks the layout: `33` (LG, from 2017, the default) or `22` (AESC).
With `33`, the Fluence/Kangoo-only battery registers of `main` are left out:
they describe the AESC battery and the KangooZE app does not use them on an LG one.

## Fault codes

`canzepy --dtc` asks each of the 15 ECUs on the diagnostic bus for its stored
fault codes (`1902` plus the status mask CanZE uses for that ECU) and prints one
line per code: standard notation, raw code, name, failure type and status flags.

```
USM      U Safety Module: 1 fault code (12 never tested)
    B1212-13  921213  Low beam LH (ZOE name) / circuit open  [test failed, confirmed]
```

Codes whose test never ran are counted, not listed, as in CanZE. Names come from
the Kangoo-era CanZE for 9 ECUs. For USM, the body computer and the parking aid
they come from the ZOE tables and are marked `(ZOE name)`: the raw code is what
the Kangoo reports, the name may not fit. Airbag, ESC and the second battery
controller have no name table; their codes show as `unknown code`.

## Licence

GPL-3.0-or-later, like CanZE, whose data files this project redistributes.
