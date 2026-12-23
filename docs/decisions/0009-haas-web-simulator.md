# 0009 Web simulator for the shop's Haas: priority 1

Status: accepted (direction, by the founder 2026-12-21). Card scopes and the release gate below
are proposed and need founder review. Author: Claude Code session, for the founder.

## Problem

The shop's Haas is an old control with no graphics or simulation mode. The usual first step for
a new program, "run it in graphics on the control", is not available, so today the first check
is an air cut on the machine. The founder made a robust simulator the project's top priority on
2026-12-21.

Founder's answers (2026-12-21):
- **Programs:** any program that will run on the Haas: openCam output, hand-written, and other
  CAM. Not only our post.
- **Platform:** web browser.
- **Checks:** toolpath and material removal, plus vise/clamp/fixture contact, axis travel,
  tool and offset sanity, and a cycle-time estimate. It runs the machine model in accelerated
  time through the kinematic chain and looks for **non-flute contact** (shank, holder, spindle
  touching stock or part) as well as machine and fixture contact.

## Decision

Build the **Haas simulator** ("hsim") now, ahead of R3, as a browser app over the engine:

```text
browser (TypeScript UI, three.js viewer)
   │  JSON + binary buffers through app/core_api (web shell)
   ▼
engine compiled to WebAssembly (Emscripten)
   V6 Haas dialect interpreter ──► V7 shop setup (offsets, tools, fixtures, machine)
   ──► V4 machine model + contact (3-axis Haas first) ──► V2 stock ──► V3 checks
   ──► V8 cycle time
```

1. **Fail closed.** The simulator says "verified" only when it modelled every block. Any code,
   setting, or offset it does not understand makes the result **"cannot verify"** with the line,
   never a silent pass. This rule overrides convenience everywhere in hsim.
2. **The program as the control reads it.** hsim interprets the NC file, not CLData. Controller
   behaviour that depends on settings (peck clearances, G28 behaviour, P units, arc tolerances)
   comes from a per-machine profile filled in from the real control's settings pages.
3. **The shop's real numbers.** Work offsets, tool length and diameter offsets, holders, and
   fixtures are entered (or imported) from the control and the shop, per job. A wrong offset is
   the most common crash; hsim shows the offsets it used next to every issue.
4. **3-axis Haas first.** The kinematic chain is the Haas's (table X/Y, head Z) with machine
   bodies from measurements; rotary axes (V5) wait unless the machine has a 4th axis.
5. **Runs locally in the browser.** Programs and offsets never leave the shop PC: static files,
   no server, works offline.
6. **Not a substitute for care.** hsim narrows risk; first runs still use single block, feed
   override, and rapid override until hsim has the track record set by V9.

## Consequences

- RFC 0007 (machine kinematics) and RFC 0008 (CollisionWorld) move from R3 to now; V4 is
  re-scoped to the 3-axis Haas as its first milestone.
- New cards: V6 (Haas dialect, any program), V7 (shop setup), V8 (cycle time), V9
  (qualification and release gate), A4 (web app and WebAssembly build).
- A3 (native viewer) is superseded for hsim by A4's browser viewer; build-plan/06's viewport
  spike for the main app stays open. The renderer sits behind a port in `app/adapters/three`.
- Libraries to register: three.js (MIT), Emscripten toolchain (MIT / NCSA, build tool only),
  FCL (BSD-3-Clause) with Eigen (MPL-2.0) and libccd (BSD-3-Clause) if FCL is chosen in V4 and
  builds for WebAssembly; otherwise Coal or a native BVH, decided in V4.
- Until hsim passes V9, the stopgap is an external 3-axis backplot tool used outside the repo,
  with its Haas-dialect gaps understood.

## Release gate (proposed)

hsim may be called "robust" and used as the first check only after V9's gate: corpus coverage,
fault-injection detection, air-cut correlation on the real machine, fuzzing, and founder plus
machinist sign-off.
