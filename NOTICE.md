# Notice

zf-lumixVR (`v0.4.0` / L3.2 module file `zf-range-l3.wlm`, module id `zf-range-l3`) — Copyright (C) 2026 QHXWL.

Licensed under Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International
(CC BY-NC-SA 4.0, unmodified text in `LICENSE`), with the additional commercial photography
permission in `EXCEPTIONS.md`, which the licensor applies to this project.

This module is built against the Fenestra SDK headers (WonderLantern/Fenestra, CC BY-NC-SA 4.0
with the same permission). Those headers are not included here; they keep their own license and
attribution. The module's state machine follows the pattern of the Fenestra Zf C 3.01 modules.

No rights to Nikon or Panasonic firmware, trademarks, or third-party materials are granted. The
project is not affiliated with or endorsed by Nikon Corporation, Panasonic Holdings Corporation,
or by the Fenestra authors, and the Fenestra authors have not reviewed this module. "Nikon" and
"Zf" are used only to describe compatibility; "Panasonic" and "Lumix" are referenced only to
describe the adaptive stabilization principles that inspired this clean-room shadow supervisory
implementation (it is not a 1:1 port).

The repository contains no Nikon or Panasonic firmware, decrypted or modified firmware images,
extracted modules, or vendor resources. The four-byte instruction words in `src/` and
`tools/generate_payload.py` are the minimum needed to check that each preflight and hook site holds
the expected C 3.01 instruction before it is changed. The PNG benchmark graphs under
`docs/images/` are procedurally generated clean-room illustrations from host simulation results.
Users supply their own camera and firmware.

The software is provided without warranty, as stated in `LICENSE`. Firmware modules
can cause data loss, card corruption, or camera malfunction; a successful test on one camera is
not a guarantee of safe operation on every camera.
