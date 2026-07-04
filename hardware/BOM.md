# Bill of materials

Phase-tagged buy list. Prices are **estimates** in EUR from ordinary EU
hobby-electronics channels, mid-2026; expect ±30% depending on sourcing and
shipping. Generic product names only — no affiliate links, buy wherever.

Rule of thumb for the whole project: every phase is under the cost of having
one wall painted professionally in Zurich.

## P1 — pen plotter on foam board (~1 × 1 m)

| Item | Qty | Est. € | Notes |
| --- | ---: | ---: | --- |
| NEMA17 stepper, ~48 mm body (e.g. 17HS4801 class) | 2 | 30 | ~0.5 N·m holding; plenty at pen scale, still right at wall scale |
| TMC2209 driver module | 2 | 14 | silent, UART-tunable current, stall detection for soft homing later |
| ESP32-S3 devkit | 1 | 12 | firmware target; Wi-Fi + native USB |
| GT2 belt, 6 mm, ≥ 10 m (15 m recommended) | 1 | 15 | full wall needs ≥ 12 m (2 × 4.7 m runs + gondola + counterweight tails) |
| GT2 20T pulley, 5 mm bore | 2 | 6 | drive pulleys; r ≈ 6.4 mm → 60 N belt tension ceiling per motor |
| GT2 20T idler (toothed + smooth) | 4 | 8 | belt routing at anchors and gondola |
| 24 V 5 A PSU | 1 | 25 | headroom for both drivers at wall-scale currents |
| MG90S micro servo | 1 | 6 | pen lift; replaced by spray trigger in P2 |
| 3D-printed gondola | 1 | 5 | filament cost; **print files TBD** (designed during P1, committed to `hardware/`) |
| Mounting: 2 heavy clamps or suction mounts, or wall-anchor plates + board | — | 25 | foam board leans on a wall; nothing drilled while renting |
| Counterweights (~0.3–0.5 kg per side; washers, sand bottles) | 2 | 8 | keeps belt slack side tensioned over the pulley |
| Limit/micro switches | 2 | 4 | homing reference |
| USB cable, dupont/JST leads, M3/M5 fasteners | — | 15 | the drawer tax |
| XPS foam boards, ~1 × 1 m | 2 | 14 | test wall #1; cheap, forgiving, replaceable |

**P1 subtotal: ≈ €190** (expect €150–250; you likely own some of this).

## P2 — airbrush + halftone murals (additions)

| Item | Qty | Est. € | Notes |
| --- | ---: | ---: | --- |
| Gravity-feed airbrush, 0.3 mm nozzle | 1 | 35 | dual-action body, but the robot actuates it — simple is fine |
| Mini compressor **with tank** + hose | 1 | 65 | tank smooths pulsation → consistent dots; add moisture trap |
| Spray trigger: micro servo lever or 12/24 V solenoid valve | 1 | 12 | dot timing repeatability is the whole game |
| Airbrush-ready acrylic ink (black + a grey) | — | 20 | water-based; skip solvents entirely |
| Drop cloths + masking film + tape | — | 12 | overspray travels further than intuition says |
| **PPE: half-mask respirator (A1P2/A2P3 cartridges), goggles, nitrile gloves** | 1 | 40 | **not optional.** Aerosolised acrylic is a lung hazard even when water-based |

**P2 subtotal: ≈ €185.**

## P3 — flat mode: roller vs. spray (additions)

Trade-off, stated honestly: a **mini paint roller** is cheap and drip-free
but wants contact force (which a hanging gondola can't reliably supply — see
ROADMAP) and a wet mini-roller + fed paint adds ~0.5–1 kg where the gondola
budget is ~1.5–2 kg total. A **handheld airless/HVLP sprayer** needs only
standoff distance and constant speed — exactly what the rig is good at.
**Spray likely wins**; the roller stays on the list as the €15 experiment
that settles it empirically.

| Item | Qty | Est. € | Notes |
| --- | ---: | ---: | --- |
| Handheld electric airless/HVLP sprayer | 1 | 90 | mounted on or beside the gondola; trigger actuated like P2 |
| Mini roller kit (100 mm) + tray | 1 | 15 | the control experiment; expect it to lose |
| Extra GT2 belt + anchor-beam stiffening (alu extrusion/brackets) | — | 35 | wall-scale spans flex; the anchors must not |
| Wall paint (test quantities) | — | 30 | plus more foam/cardboard test panels |

**P3 subtotal: ≈ €170** (≈ €80 if the roller experiment is skipped).

## P4 — perception (additions)

| Item | Qty | Est. € | Notes |
| --- | ---: | ---: | --- |
| Raspberry Pi 4/5 (4 GB) | 1 | 65 | or €0: start with phone photos processed on the laptop |
| Pi camera module (wide) | 1 | 30 | — |
| Pi PSU + microSD | — | 20 | — |
| LED work light | 1 | 20 | segmentation quality is mostly lighting quality |

**P4 subtotal: ≈ €135** (≈ €20 with the phone-camera route).

---

**Cumulative through P4: ≈ €680**, spread over ~a year of weekends. Estimates
are estimates; the BOM gets corrected with real receipts as phases complete.
