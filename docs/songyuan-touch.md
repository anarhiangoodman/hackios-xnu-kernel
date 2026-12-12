# songyuan FocalTech touch

The songyuan branch integrates the parent workspace runtime patch series, including the restored pre-UniXNU hakios-arm64e-songyuan FocalTech implementation. It is no longer necessary to apply those same patches again to this branch. No firmware or device images are committed.

QUP4 SE0 SPI is at 0x01a80000; GPII1 at 0x01a14000. Pins are MISO48/MOSI49/CLK50/CS51/reset66/AVDD117/INT158. The restored path enables L4I_E0 (1.8V), uploads PRAM when necessary, checks IC 0x5883, exits THP through register 0x9e, and translates six/eight-byte contact reports into annibale-touch events at 0–65535 coordinates for a 1200×2608 panel. The existing input26 service forwards these events to iOS; no synthetic touches are enabled.

Explicit boot argument songyuantouch=1 opts in. Default remains off. The helper must contain fw/focaltech_ts_fw_songyuan.bin, 153276 bytes, SHA-256 82b0644bd7e79a055c0e8895040cf9784ce45305d8500149ff24aab167acb375. Use the userland tools/songyuan/add-touch-firmware.py packager with a private stock firmware input. Build using the existing xnu26 scripts and the parent workspace's runtime payload packager --touch option.

The new lifecycle refuses already allocated GPI rings, never copies a UFS translated SMMU context for physical DMA, records newly installed exact-SID bypass slots, and restores them only after channels and event ring have stopped/reset/deallocated. Return failure retains kernel memory (device reason 15); it must not be treated as a successful reusable loader hand-back. Other CPUs must be stopped and interrupts masked before the return callback. DMA pages remain allocated until loader hand-back; they are not freed on a failed stop.

Invalid report formats/counts do not synthesize releases. Poll interval is constrained to 1–20ms, CRC and SPI error status are checked, and an invalid event-ring pointer cannot cause an unbounded walk. Firmware lengths must fit the controller's 24-bit upload addressing. Register 0x9e must read back zero before polling reports.

Offline tests exercise actual production report parsing, GPI stop failures, and SMMU ownership. This revision is compiled but not hardware-tested: touch gestures, power transition, and ring reset acknowledgements still need real-device validation. The controller power/GPIO/clock programming remains initialized when stopping; only DMA and newly owned SMMU slots are reclaimed. General loader second-boot recovery is a separate known issue, not claimed fixed here.
