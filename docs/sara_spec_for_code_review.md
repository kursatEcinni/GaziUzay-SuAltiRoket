# TEKNOFEST 2026 Underwater Rocket (SARA) — Engineering Spec for Code Review

**Source:** TEKNOFEST 2026 Su Altı Roket Yarışması Teknik Şartnamesi (V1.6)  
**Purpose:** Compact requirements reference for auditing flight/navigation, state-machine, and safety-interlock code.

## 1. System & Actuation Constraints (Section 4.1)

- **Form Factor:** Torpedo hull; max length `1000 mm`, max diameter `200 mm`, bounding envelope `1000 × 350 × 350 mm` (bonus points if length `≤ 800 mm` and diameter `≤ 150 mm`).
- **Propulsion & Steering:** Tail-only propeller propulsion configured for **net-zero torque** on the hull. Exactly **4 symmetric control surfaces** in `X` or `+` configuration located **only at the tail**.
- **Depth & Buoyancy:** Rated to `10 m` depth (`≥ 1.5` safety factor). Must achieve **positive buoyancy** at the surface upon Stage 1 completion.
- **Acoustic Locator:** Water-activated **pinger or buzzer** that starts operating **10 seconds before SARA begins moving**.
- **Payload & Sealing:** Front bay carries a competition-provided model rocket. Nose/body release mechanism must contain **no energetic/pyrotechnic materials**. Battery and electronics bay must remain **watertight after rocket launch**.

## 2. Safety Interlocks & State-Machine Rules (Sections 2.3.7.3, 4.2, 4.2.1)

- **Two Separate Physical Buttons:**
  1. **Main Power / Arming Button (`Enerjilendirme Butonu`):** No subsystem may receive battery power before this button is activated.
  2. **Emergency Stop Button (`Acil Durdurma Butonu`):** Push-to-stop / twist-release; physically cuts main battery power and electrically cuts power to propulsion and control surfaces.
- **Button Logic Truth Table (Table 3):**

| Emergency Stop Button | Main Power / Arming Button | System State |
| :--- | :--- | :--- |
| `0` | `1` | Open / Armed (`Açık`) |
| `0` | `0` | Normal Off (`Normal Kapalı`) |
| `1` | `1` | Emergency Off (`Acil Kapalı`) |

- **Mandatory Arming Delay:** Motors must **not** activate until **at least 60 seconds after** the Main Power/Arming button is activated.
- **Re-Press Cutoff:** Pressing the Main Power/Arming button again after activation must **cut power to the entire system**.
- **Autonomous Ignition & Fail-Safes:** Rocket firing must be **100% autonomous** (no manual trigger). Firmware must enforce **multiple safety check steps and fail-safe mechanisms** to prevent accidental or out-of-zone firing.
- **No External Intervention:** Both stages are fully autonomous; no tether/cable control or external guidance is permitted during runs.

## 3. Mission Profiles & Control Logic (Sections 6.1 & 6.2)

### Stage 1: Autonomous Navigation & Return
- **Time Limit:** `3 minutes` (`300 pts` max; `≥ 150 pts` required to advance).
- **Sequence:**
  1. Submerge to `2 m` depth and travel `10 m` straight perpendicular from shore (timer starts at the `10 m` start/finish line).
  2. Cruise `≥ 50 m` perpendicular from shore while staying inside the safe zone.
  3. Autonomously turn and return to the `10 m` start/finish line.
  4. **Cut power** safely at the start/finish line and float on the surface with **positive buoyancy** for recovery.
- **Scoring:** Time score `150 × (fastest_time / team_time)` (`150 pts`) + safe power-cut & surface recovery (`90 pts`, only if navigation completes) + watertightness (`60 pts`).

### Stage 2: Autonomous Rocket Firing
- **Time Limit:** `1 minute` (`400 pts` max + `< 80` bonus pts; `≥ 300 pts` required for prize ranking).
- **Sequence:**
  1. Travel `30 m` straight perpendicular from shore to reach the safe firing zone.
  2. Execute pitch-up maneuver and surface at a **pitch angle > +30°** perpendicular to shore.
  3. Detect that the target pitch angle and surface/target conditions are satisfied.
  4. Open nose/body mechanism and **autonomously fire** the model rocket within the target zone while keeping electronics watertight.
- **Scoring:** Reach safe firing zone (`100 pts`) + safe surface exit at required angle (`100 pts`) + rocket launch at target (`150 pts`) + watertightness (`50 pts`). Bonus time points (if `400 pts` achieved): proportional to remaining seconds out of `60 s`.

## 4. Suggested Prompt Header for Your AI Code Review

> "This code is the embedded flight, navigation, and safety-interlock software for an autonomous underwater rocket vehicle (SARA) competing in TEKNOFEST 2026. Using the attached `sara_spec_for_code_review.md` as the requirements spec, perform an architecture and sanity check: verify state transitions, the 60s arming delay, 10s pinger lead time, emergency-stop/re-press cutoffs, Stage 1 & 2 navigation triggers, >+30° pitch detection, and autonomous firing fail-safes."
