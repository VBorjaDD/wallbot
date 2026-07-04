# wallbot roadmap

Weekends-paced and honest. Each phase has a definition of done (DoD) — a
phase isn't finished because the parts arrived, it's finished when the DoD
demonstrably holds. Effort estimates are estimates; hardware always finds a
way to double them once.

## P0 — Simulation & kinematics on paper targets *(this scaffold)*

Prove the math before buying anything: FK/IK, Jacobian, static tension
feasibility (both belts must pull — which carves ~15% off a 4 × 2.5 m wall),
coverage planning with keep-outs, and the image → dither → dot-plan pipeline.

**DoD:**
- [x] IK/FK round-trip to 1e-9; Jacobian matches finite differences
- [x] Workspace analysis flags top strip and side margins as infeasible,
      quantifies the usable fraction
- [x] Flat-mode plan covers 100% of a region with a window keep-out
- [x] Mural pipeline preserves mean brightness within 5% and orders dots
      to cut travel vs. raster order
- [x] `pytest` green, `python -m wallbot.demo` runs from a clean checkout
- [ ] Add gondola sway model (pendulum on compliant belts) for controller
      design before P2 speeds

**Effort:** 1–2 weekends (spent). Sway model rides along with P1.

## P1 — Pen plotter on a foam board (~1 × 1 m)

Smallest thing that draws: two NEMA17 + TMC2209 on an ESP32-S3, GT2 belts,
3D-printed gondola with an MG90S pen-lift, counterweight tensioning, limit
switches for homing. Firmware receives streamed segments from the Python
planner; no G-code dialect invention.

**DoD:**
- [ ] Homing against limit switches; e-stop = one obvious power switch
- [ ] Draws a 200 mm square: sides straight to the eye, corners closed
- [ ] Repeatability measured, not vibed: 10 repeats of the same figure,
      pen-dot spread ≤ ±2 mm
- [ ] Belt slip quantified: commanded vs. measured travel over 2 m of moves
- [ ] Demo drawing (the dithered demo landscape, pen dots) photographed and
      committed

**Effort:** ~3–4 weekends. **Spend:** see [hardware/BOM.md](hardware/BOM.md), ~€190.

## P2 — Airbrush gondola + grayscale halftone murals

Swap pen for a 0.3 mm gravity airbrush with a servo/solenoid trigger, add a
mini compressor with tank. This is where gondola *sway* becomes the boss
fight: dot placement under start-stop motion on compliant belts is a control
problem (input shaping / sway-aware trajectory smoothing), and exactly the
kind I want this project to showcase.

**DoD:**
- [ ] Airbrush fires reproducible ~5–10 mm dots on command
- [ ] Sway characterised (settle time after a step move, logged); mitigation
      implemented and measured (shaped vs. unshaped comparison)
- [ ] A ≥ 0.5 × 0.5 m halftone image on foam board, recognisable from 2 m
- [ ] Aerosol PPE workflow written down and followed (respirator, masking,
      ventilation) — no exceptions
- [ ] Cost + time per mural logged

**Effort:** ~4–6 weekends. **Spend:** ~€185 additions.

## P3 — Flat mode with roller/spray + keep-out zones

Uniform coverage on large boards: tool trade-off is real — a loaded mini
roller wants contact force and carries wet weight; spray only needs standoff
distance. Spray likely wins on a hanging gondola (see BOM note). Keep-outs
move from planner constructs to physically masked windows.

**DoD:**
- [ ] ≥ 2 m² panel painted with one keep-out zone, zero paint inside it
- [ ] Coverage uniformity measured (photo luminance histogram, no visible
      holidays from 2 m)
- [ ] Paint feed sustained for a full panel without manual intervention
- [ ] Edge strategy documented (what the robot paints vs. what needs cut-in)

**Effort:** ~3–5 weekends. **Spend:** ~€170 additions.

## P4 — Perception: camera wall-mapping

A camera (Pi + camera module, or a phone photo to start) plus a segmentation
model turn a wall photo into a rectified wall plan: paintable area, windows,
outlets, switches → auto-generated keep-out rectangles for the planner. This
is the "modern AI" hinge of the project: from measured-by-tape to
mapped-by-model.

**DoD:**
- [ ] Photo → rectified metric wall plan (known marker or measured span for scale)
- [ ] Auto keep-outs within ±20 mm of hand-measured ground truth on 3 walls
- [ ] Planner consumes the generated keep-outs with no hand editing
- [ ] Failure cases documented (glare, texture, low light)

**Effort:** ~4–6 weekends. **Spend:** ~€135 (or ~€20 reusing a phone).

## P5 — Full wall + job-spec UX

Scale-up: full 4 × 2.5 m wall, anchor mounting that a renter can live with,
and the UX target: a job spec in natural language — "paint everything except
the door wall in RAL 9010, keep 5 cm off the ceiling" — compiled against the
P4 wall map into a reviewed, previewed, then executed plan. Human approves
the preview; the robot never surprises anyone.

**DoD:**
- [ ] One full wall painted end-to-end, timelapse published
- [ ] NL job spec → plan preview → execution, demonstrated on 3 distinct specs
- [ ] Setup time ≤ 30 min from case to first stroke
- [ ] Safety checklist (mechanical, aerosol, bystander) versioned in-repo

**Effort:** open-ended; ≥ 6 weekends. Reassess everything before starting it.

---

## Sanding & skim-coat track *(research, deliberately unscheduled)*

The 2019 business case included surface prep — sanding and skim/plaster
coating — and it stays on the vision board. But the engineering reality has
to be stated plainly:

**A hanging cable gondola cannot push.** Sanding and skim-coating are
contact-force tasks needing sustained, controlled *normal* force against the
wall (sanding: roughly tens of newtons; skimming: a controlled blade load and
angle). This rig's belts pull in the wall plane; stiffness normal to the wall
is nearly zero. Pressing a sander against the wall just swings the gondola
away — pendulum physics, not a firmware bug. Bolting on "more tension"
doesn't fix a force that has no component in the actuated directions.

So this track most likely means **a different machine**, and is kept here as
research options rather than a phase:

1. **Vacuum-adhesion wall crawler** — suction or vortex adhesion provides the
   normal force budget; the same planner/perception stack rides on top.
2. **Arm on a lift** — a compliant-wrist arm on a scissor/column lift; this
   is the architecture Canvas Construction (US) uses for robotic drywall
   finishing, **commercially, on real job sites — which validates the market
   for automated surface prep rather than killing the idea.** They're
   evidence it's worth doing; they're also evidence it takes a machine with
   a force path into the wall.
3. **Hybrid** — cable rig for gross positioning + a gondola with deployable
   suction feet that lock locally and let a small tool press between
   anchored feet. The most "wallbot" answer, and the most speculative;
   worth a feasibility note before any metal.
4. **Thrust-assist** — ducted fans pressing the gondola against the wall.
   Loud, hungry, and delightful; literature exists on thrust-augmented
   cable robots. A fun experiment, not a product path.

Decision gate: only after P3 ships does this track get a feasibility study
(force budgets, adhesion margins, safety), and only as a design document
first.
