# Notice

zf-lumixVR (module file `zf-lumix-vr.wlm`, module id `zf-lumix-vr`) — Copyright (C) 2026 QHXWL.

Licensed under Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International
(CC BY-NC-SA 4.0, unmodified text in `LICENSE`), with the additional commercial photography
permission in `EXCEPTIONS.md`, which the licensor applies to this project.

This module is built against the Fenestra SDK headers (WonderLantern/Fenestra, CC BY-NC-SA 4.0
with the same permission). Those headers are not included here; they keep their own license and
attribution. The module's state machine follows the pattern of the Fenestra Zf C 3.01 modules.

No rights to Nikon firmware, trademarks, or third-party materials are granted. The project is
not affiliated with or endorsed by Nikon or by the Fenestra authors, and the Fenestra authors
have not reviewed this module.

The repository contains no Nikon firmware, decrypted or modified firmware images, extracted
modules, or vendor resources. The four-byte instruction words in `src/` and
`tools/generate_payload.py` are the minimum needed to check that each preflight and hook site holds
the expected C 3.01 instruction before it is changed. Users supply their own camera and firmware.

The software is provided without warranty, as stated in `LICENSE`. Firmware modules
can cause data loss, card corruption, or camera malfunction; a successful test on one camera is
not a guarantee of safe operation on every camera.
