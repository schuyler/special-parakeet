# Book design: "Flight by Wire"

This is the **authoring document** for the tutorial book being written in `wiki/`. It records
what we're writing, for whom, in what order, and — most importantly — *why* the structure is
the way it is, so that work can continue across many sessions without re-litigating decisions.
The reader never sees this file. Keep it current: update the **Status** section at the end of
every working session.

## What this is

A multi-chapter tutorial on aerospace engineering and orbital mechanics, using Kerbal Space
Program + the kOS mod as a hands-on laboratory. Markdown chapters in wiki format (`wiki/`,
flat pages, relative links) so it can later be transformed into an ebook if that seems worth
the effort.

## Audience

KSP players who want to learn the math and science. They are game-literate (know the VAB/SPH,
have flown to the Mun by instinct) but are not assumed to know physics beyond algebra, or any
programming. The emotional register: "you are already a test pilot; this book makes you an
engineer."

## The three-part chapter contract

Every chapter does all three, no exceptions:

1. **Teaches the science** — real derivations, gently, with Kerbin numbers plugged in.
2. **Builds the library** — adds tested, reusable routines to `lib/`. Nothing is a throwaway
   example; the code accretes across the book. The library IS the book's spine.
3. **Flies a mission** — chapters end with flying something, and later missions are
   compositions of the library built so far.

## Pedagogical principles (decided, with reasons)

- **The destination is SSTO.** The book's central problem is single-stage-to-orbit spaceplane
  engineering — chosen because it is the hardest problem in the game, which makes every topic
  load-bearing rather than survey material. The rocket equation is the villain; air-breathing
  engines are the loophole; everything else is in service of the assault.
- **Rockets are lab instruments, not the subject.** Parts I–III fly simple uncrewed rockets
  because they are the "frictionless inclined plane" of the book: a minimal apparatus that
  isolates one phenomenon at a time. Two specific reasons this beats planes-from-chapter-1:
  (a) a rocket ascent is a legible demonstration of exactly the concepts being taught, where a
  spaceplane ascent entangles five subsystems the reader hasn't met; (b) some experiments are
  *unmeasurable* on a jet — notably measuring Tsiolkovsky's equation from the reader's own
  telemetry, which requires fixed Isp and no lift/intake-air confounds. The reader's identity
  is spaceplane engineer from page one; rockets are how we take measurements.
- **Measure, don't assume.** The telemetry library arrives in chapter 2 and everything after
  is scored against flight data: the rocket equation is measured, the drag polar is measured,
  the engine envelope is mapped empirically, and SSTO design iteration is judged by logged
  numbers. This is the book's method and its deepest habit.
- **Concepts enter when a mission demands them.** Airless landing enters when the surface base
  demands it; patched conics enter when the expedition demands it. Nothing is taught "because
  it's next in the textbook."
- **Precision is the real landing curriculum.** Powered descent is harder than any orbital
  transfer (no in-game scaffold like maneuver nodes; no closed-form math — numerical methods
  and feedback control; failures are terminal and fast). *Precision* powered descent is harder
  still, and it is what motivates surface bases. Difficulty ladder: Minmus landing (0.49 m/s²,
  gentlest classroom) → landing within sight of the first flag → Mun (real gravity) → optional
  Vall encore during the expedition.
- **The bases are load-bearing.** The Minmus/Mun outposts of Part IV are the fuel
  infrastructure (ISRU) that the Laythe expedition refuels at in Part VIII. Not a detour.
- **Uncrewed first.** The computer is the crew — that's the premise. Kerbals ride along once
  the software has earned their trust (roughly how NASA did it).
- **Full engineering scope.** Vehicle design (SPH/VAB) is in scope throughout: wing sizing,
  engine count per ton, CoM/CoL, intake area, thermal margins — with the library used to
  measure whether a design change worked.
- **Failure is data.** Honest iteration, wrong turns left in where instructive (the existing
  `ssto.ks`→`ssto4.ks` progression is the model for chapter 18).
- **"In the real world" sidebars** connect each technique to actual spaceflight history
  (Apollo AGC / Margaret Hamilton in ch. 1; Falcon boostback in Part IV; etc.).

## The arc (8 parts, ~25 chapters)

The reader-facing table of contents with per-chapter science/code columns lives in
`wiki/Home.md` — keep the two in sync. Authoring intent per part:

- **Part I — Ground School (1–3):** kOS basics; telemetry library; rocket equation derived
  *and measured*. Ch. 3 plants the seed: "here is why a single-stage spaceplane shouldn't be
  possible." Chapter 1 is drafted.
- **Part II — Getting to Orbit (4–6):** ascent problem, what an orbit is (vis-viva from energy
  conservation), maneuver nodes. Mission: probe to circular orbit, hands off.
- **Part III — Orbital Operations (7–10):** transfers, anomalies/timing (Kepler's equation),
  rendezvous, docking. Mission: fuel depot in LKO with automated fuel transfer.
- **Part IV — The Outpost (11–13):** powered descent (Minmus), precision landing (second
  landing within sight of the first flag), base + ISRU + Mun difficulty step.
- **Part V — Flight School (14–16):** lift/drag measured in flight, engine envelope mapped
  empirically, PID control and a cruise autopilot. Mission: autonomous cross-Kerbin flight.
- **Part VI — The SSTO Problem (17–19):** ascent corridor as energy management; telemetry-
  driven design iteration (the honest chapter, failures left in); circularizing on fumes,
  payload fraction as the only score. Mission: runway to orbit, single stage, with payload.
- **Part VII — The Logistics Company (20–22):** reentry energy management targeting KSC;
  approach/autoland; graduation flight = repeatable hands-off station resupply.
- **Part VIII — The Expedition (23–25):** patched conics/windows; Minmus springboard + Jool
  aerocapture; Laythe landing and return; optional Vall encore.
- **Appendices:** A. body constants; B. library reference by chapter; C. further reading
  (Braeunig; Bate/Mueller/White).

Chapter count may compress during drafting (e.g., 7+8 could merge); that's fine, but keep the
part structure and mission milestones.

## Repository layout

- `wiki/` — reader-facing chapters. Flat pages, `Chapter-NN-Title.md` naming, relative links,
  `Home.md` as front page/TOC. Wiki-portable, ebook-able later.
- `lib/` — the canonical library as it exists at the current frontier of the book. Routines
  are introduced by chapter; appendix B tracks which chapter introduced what.
- `missions/chNN/` — per-chapter mission scripts (the scripts the reader writes/runs in that
  chapter, at that chapter's level of sophistication).
- `reference/` — source material for the book; edit policy varies by subtree:
  - `reference/original/` — Schuyler's original working kOS scripts (formerly the root
    `*.ks` files). **Live, not frozen** — spikes he flies in the game, under active
    development. The book code is a fresh, pedagogically-ordered rebuild from these.
  - `reference/core/` — main_v2's shared kOS library, run by the active descent
    scripts. **Live, not frozen** — edit when the work calls for it.
  - `reference/landing_v2/`, `reference/wip/`, `reference/script/` —
    main_v2's draft library: Schuyler's first pass at Keplerian mechanics and precision
    landing with Claude's help. Treated as a draft of the trail the book now blazes
    deliberately; **frozen — mined, never edited.** Full commit history for all
    reference material lives on the `main` and `main_v2` branches.
  - `reference/variants/` — divergent versions of scripts that were independently modified
    on other branches: `next.ks` is the tutorial-branch refinement (auto-staging block
    removed, finer maneuver control); `land_at_periapsis.ks` is main's shorter
    pre-main_v2 version (131 lines vs. main_v2's 273-line rewrite). Kept because the
    progression between drafts is book material.

### Source-material map (scripts → chapters)

Unless otherwise noted, paths below are relative to `reference/original/`. Where
`reference/original/` and `reference/core/` cover the same topic, `core/` is the
later, better draft; the book can show the progression where instructive.

| Script(s) | Feeds chapter(s) | Notes |
|---|---|---|
| `telemetry.ks`, `resources.ks` | 2 | logging approach |
| `common.ks` (`burn_duration`, rocket eq.) | 3, 6 | has a "confirm this math" TBD — becomes an exercise |
| `launch.ks`, `launch_vacuum.ks`, `launch_correction.ks` | 4 | ascent profiles |
| `common.ks` (`orbital_speed` vis-viva), `orbital.ks` | 5, 8 | |
| `common.ks` (`execute_node`, `node_from_velocity`), `circularize.ks` | 6 | node execution incl. coordinate-frame rotation |
| `set_periapsis.ks`, `move_periapsis.ks` | 7 | |
| `set_inclination.ks` | 7 | plane-change maneuver; fits ch. 7 (orbital transfers) rather than ch. 9 (rendezvous) because inclination change is a purely Hohmann-adjacent maneuver with no phasing |
| `kepler.ks`, `orbital.ks` (anomalies) | 8 | `kepler.ks`'s original header quip ("don't need it, see orbit.ks" — since replaced with an accurate note; see git history) is itself a good pedagogical beat: derive by hand, then learn what the API gives you |
| `match_planes.ks`, `detune.ks`, `loiter.ks`, `transfer.ks`, `refine.ks`, `rendezvous.ks` (the closest-approach velocity match, formerly named `intercept.ks`), `meet.ks`, `next.ks`, `wait_for_launch.ks` | 9 | one script per step, each collapsible to a no-op: match planes → detune (fix the clock) → loiter (count laps; no burn) → transfer (fix the geometry) → refine node → fly → rendezvous burn. Supersedes the conflated `intercept.ks`/`phase.ks` pair (see git history) — each bundled two steps and a near-co-radial parking orbit fell between them. `meet.ks` orchestrates the whole pipeline, exiting for an alarm whenever the next wait exceeds its patience — the chapter's payoff: because every step collapses, resuming is just rerunning |
| `dock.ks`, `dock2.ks`, `dock3.ks`, `fuelxfer.ks` | 10 | `dock3.ks` is the propellant-budget lesson: a docking budget is single-digit m/s, cost is `2d/τ`, and time is the only lever. Pairs with the deadband — attitude is free to keep and costly to change, so stop paying for it |
| `deorbit.ks`, `deorbit_simple.ks`, `deorbit_node.ks`, `drop_periapsis.ks`, `common.ks` (`time_to_surface`, `landing_time` Newton iteration), `reference/variants/land_at_periapsis.ks` | 11–12 | the terrain-height Newton iteration is exactly the "numerical methods where closed form runs out" lesson |
| `reference/landing_v2/predict_datum_impact.ks`, `predict_terrain_impact.ks` | 11–12 | landing-site prediction: datum and terrain impact via Newton iteration |
| `boostback.ks` | 12 (divert/targeting), sidebar Falcon | |
| `aero.ks` | 14 | lift/drag computation |
| `ssto.ks`…`ssto4.ks` | 17–18 | the iteration story of ch. 18 |
| `reentry.ks`, `aerobrake.ks` | 20 | |
| `reference/core/kepler.ks`, `reference/core/test_kepler.ks` | 8, 11 | `time_to_altitude` and `free_fall_time` rewrites; `test_kepler.ks` is the companion test harness |
| `reference/core/maneuver.ks`, `reference/core/optimize.ks`, `reference/core/rocket.ks`, `reference/core/impact.ks` | 3, 6, 11–12 | maneuver planning and impact/landing math from the main_v2 draft |
| `reference/landing_v2/` (all files) | 11–12 | complete deorbit-burn calculation; datum/terrain impact prediction via Newton iteration; `minimize.ks`; `time_to_closest_approach.ks`; reworked landing state machine — this is the deeper draft of the ch. 11–12 material |
| `reference/wip/test_free_fall.ks` | 11 | test harness for `free_fall_time`; shows expected vs. measured values for the Newton-iteration approach |

## Style

- Voice target: **`schuyler-docs`** — direct, conversational, honest about limitations, dry
  humor that never crowds out technical content. Vendored into this repo at
  `.claude/skills/schuyler-docs/SKILL.md`, adapted for discursive tutorial prose (the global
  original targets READMEs/reference docs). TODO: restyle `wiki/Home.md` and Chapter 1,
  which were drafted before the skill was known.
- kOS code shown with trailing periods; terminal-typed commands shown as typed.
- Worked examples use Kerbin numbers (radius 600 km, μ = 3.5316×10¹² m³/s², g = 9.81 m/s²);
  compare to real-world values where it illuminates.
- Math level: algebra + gentle derivations; every derivation lands in a number the reader can
  check at the terminal.
- Chapters end with **exercises** (some load-bearing for later chapters) and a **What's next**
  hook.

## Drafting: process and voice

How chapter prose gets written. Adapted from the drafting conventions of Schuyler's theremin
tutorial wiki, which were developed against the same failure mode: prose composed *as a
document* goes turgid — define-first, nominal, stiff — no matter what the style guide says.
The fix is structural, not exhortative.

**Chapters are drafted collaboratively, a section at a time.** Propose the chapter's structure
first, then work section by section — draft, Schuyler reads and asks questions, refine, move
on. Don't draft a whole chapter cold and hand it over.

**Code before prose.** The lib/ routines and mission scripts a chapter presents are written
and tested first. The prose walks through working code; it never narrates code that doesn't
exist yet.

**The one instruction: write it the way you'd say it out loud** — explain the section to a
sharp friend across a table, then tidy that into prose. A clear spoken explanation and a
stiff page are the same content written two ways; the difference is whether it was said or
composed.

### Answer, don't author

The core protocol. **Never generate prose from an instruction containing "write the
section/chapter/draft"** — that phrasing triggers document register and the output stiffens
regardless of style instructions. Generate every section as a spoken answer instead. The
template, filled in per section:

> A reader has just finished [previous chapter/section] and asks: **"‹the question this
> section exists to answer›"**
>
> Below are the closing paragraphs of what they just read. Answer their question in ‹2–3›
> paragraphs, in the same voice, continuing directly from this opening sentence:
>
> **"‹one in-voice opening sentence, agreed in chat›"**
>
> ‹final 2–3 paragraphs of the previous chapter/section, pasted verbatim›
>
> No headings, no links, no closing summary. When you would stop talking, stop writing.

When a section presents code, paste the tested script (or excerpt) into the prompt as part
of the materials — the answer walks through it. Code blocks may appear in the answer;
headings and links may not.

Then two mechanical follow-ups, as separate turns — never merged into the generation:

1. **Say-aloud pass:** "Rewrite any sentence you wouldn't say out loud to a colleague.
   Change nothing else."
2. **Structure pass** (after approval): add headings, relative links, exercises,
   "In the real world" sidebars, and the "What's next" hook to the approved text without
   altering a sentence.

The question slot supplies the addressee, the pasted paragraphs and opening sentence prime
the register by continuation rather than instruction, and quarantining structure keeps the
"document" trigger out of the composition step entirely.

### The process

1. **Read the neighbors first.** Before drafting a line, read the previous chapter (all of
   it if practical; at minimum its back half) — the committed prose, not its TOC row. It carries what's
   already established and, just as much, the *voice* to match. Reconstructing the tone from
   this plan instead of from the actual chapters stiffens the prose every time.
2. **Anchor to the mission.** Say what the reader needs the chapter for in the build toward
   SSTO. That decides scope — keep what's load-bearing, cut the true-but-tangential.
3. **Draft by ear.** Each section: concrete scene first (a flight, a number from the
   terminal, a thing that just exploded), name the abstraction once it's visible, stop when
   the point is made.
4. **Tidy lightly.** Clean the spoken version into prose; don't recompose it into page voice.
5. **Read it back as a reader** — would I say this sentence to a person? If not, it's genre
   voice. Cut or rewrite.

### Diagnostics

For when a sentence clunks — not a pre-flight checklist. Drafting with this list in mind is
itself the self-consciousness that stiffens prose. Write by ear; reach for these only to
name a fault already felt:

- **Concrete before abstract.** Show an instance; name the concept after. Never open a
  paragraph by characterizing what an abstract thing *is*.
- **Only as deep as the job needs.** Knotted prose usually means discharging a subtlety the
  chapter doesn't require — cut the ambition and the sentence relaxes.
- **Don't narrate the prose, teach the subject.** No "this chapter does X," no "this unlocks
  Y later," no who-this-is-for openers, no teacherly signposting ("for now, just the
  framing"). Headings are the transitions — don't restate them. The tell: if a sentence is
  just as true with the subject swapped out, it's describing, not teaching.
- **Negation must clear a *real* misconception.** Correct a model the reader actually
  arrives with (more-boosters-fixes-everything ✓); don't invent one to swat. The tell: can
  you name someone who believed it?
- **Don't certify your own honesty or emphasis.** No "the honest picture," "to be clear,"
  "genuinely," "this matters." Earn it in the statement; don't assert it.
- **Defer with an inline link on a real claim,** not a standalone pointer. "That falloff is
  [the rocket equation](Chapter-03…), next chapter" works; "See Chapter 3 for more" doesn't.
- **Person splits by location.** *You* at the keyboard and in the game — the reader's
  actions on their own rocket in their own save ("you stage," "your log"). *We* at the
  whiteboard — the shared intellectual work of derivations and design reasoning ("we need
  momentum," "we can budget this burn"). Procedural imperatives stay imperative ("stage,"
  "lock steering to up"). What's banned in *both* registers is the promissory, teacherly
  address the theremin wiki's we-only rule was actually targeting: "you'll build," "you
  will learn," narrating the reader's future experience instead of teaching. (The we-only
  rule itself is not imported: the theremin wiki documents a shared bench, where "our hand
  near the antenna" is nearly literal; this book's reader is alone in the cockpit, and the
  spoken answers the drafting protocol produces naturally address a "you.")

## Chapter stubs

Every undrafted chapter at the frontier (the next one or two chapters) gets a stub page in
`wiki/`, linked from the TOC. A stub carries:

- **Position** — part and neighbors in the arc.
- **Scope** — the science/code/mission contract, from the TOC row, in a sentence or two.
- **Reader's question** *(provisional)* — the question the chapter exists to answer, posed
  by a reader who just finished the previous chapter. This fills the addressee slot in the
  answer-don't-author template.
- **Likely follow-ups** *(candidates)* — one fills the addressee slot per section at draft
  time; not required coverage.
- **Deferred here** — debts this chapter pays: claims and forward references from other
  chapters that land on this page for their justification.

Stubs roll forward as the frontier moves; a stub graduates by being drafted over. Don't stub
the whole TOC — reader's questions written twenty chapters ahead of the prose are
speculation, not planning.

## Working agreements (for future sessions)

- Work lands on `main`: sizable work happens on short-lived branches squash-merged in after
  Schuyler's review; small reviewed-in-conversation changes may commit to `main` directly.
  Push at natural checkpoints. (The old `claude/kerbal-aerospace-tutorial-q6gs9o` branch is
  retired — its content was squash-merged into `main` on 2026-07-03; kept frozen, don't
  build on it.)
- Workflow per chapter: stub → section-by-section drafting per "Drafting: process and voice"
  above → Schuyler reviews → revise. Don't mass-produce chapters ahead of review; voice
  calibration is still in progress.
- When a chapter introduces library code, add it to `lib/` and the mission scripts to
  `missions/chNN/` in the same commit as the chapter text.
- Keep `wiki/Home.md`'s TOC consistent with this document; if structure changes, update both
  and record the *reason* here.
- Update the Status section below before ending a session.

## Status

*Last updated: 2026-12-14*

### Where the code stands

- **Descent** — `reference/original/plan_doi.ks` places the DOI node;
  `reference/original/powered_descent.ks` flies the braking arc and terminal down from it.
  Design registers: `notes/doi-planner.md` (the planner) and
  `notes/powered-descent-invariants.md` (the flight controller, and the constants with
  what argues each). `notes/terrain-certification.md` holds the
  terrain analysis the planner currently defers to the pilot, and names where it would
  attach. `notes/apollo-powered-descent.md` and `notes/klumpp-guidance-derivation.md` stay
  working material until Part IV drafting reaches them; `notes/kos-facts.md` is the verified
  API reference.
- **Rendezvous** — one spike per step, each collapsible to a no-op: `match_planes` →
  `detune` (change period so the clock lines up) → `loiter` (count laps to the window;
  plans no burn) → `transfer` (the Kepler-frozen half-ellipse) → `refine` → `next` (fly
  it) → `rendezvous` (match at closest approach). `meet.ks` orchestrates the whole
  pipeline and exits for an alarm whenever the next wait exceeds its patience; resuming
  is just `run meet.` again, because every completed step collapses and the orbit is the
  only state. Shared policy: `reference/core/safety.ks` (per-body safe altitudes) and
  `reference/core/planning.ks` (every threshold used by two or more pipeline scripts).
  **Unflown.**
- **Docking** — two spikes fly the RCS approach down a target port's corridor.
  `reference/original/dock2.ks` uses fixed gains and keeps no log.
  `reference/original/dock3.ks` sizes the whole approach from a delta-v budget instead,
  because a light spaceplane's entire monopropellant load is worth single-digit m/s, and
  holds attitude in a deadband rather than continuously. `notes/docking-approach.md`
  registers the budgeted design and names the three signatures `dock_log.csv` has to
  show. `dock.ks` is the orientation-only ancestor of both. **dock3 unflown.**
- **Aircraft** — `reference/original/flight_control.ks` is the control law (heading
  cascade, TECS, attitude loops), lifted out of `autopilot.ks` so that `autopilot.ks`
  (waypoints) and `autoland.ks` (an approach) are guidance over one copy. It runs one
  pass per physics tick. `autoland.ks` levels off from any stable flight, flies to a fix
  on the KSC runway's extended centreline, lines up, descends a 3 deg slope and goes
  around at 60 m; it does not land. One whole approach has flown, to a line in clear air
  (`autoland_17548781.csv`). **The approach to the real runway, now the default, is
  unflown, and the last change to it — the fix placed by speed — is unreviewed.**
  Registers: `notes/autoland.md` (design, the KSC survey, each flight, open items) and
  `notes/autopilot-envelope-design.md` (the balance gain, the income limiter, the pitch
  loop at high dynamic pressure). Next: the log from the flight that did not oscillate
  at high dynamic pressure, to close that question; then the real approach; then the
  standing 13 m cross-track offset, which blocks a landing.
- **Book** — `wiki/Home.md` (front page + full TOC) and
  `wiki/Chapter-01-The-Flight-Computer.md` drafted.

### Pending

- **Targeting scripts** move to a `reference/target/` folder, bundled with three review
  findings: the duplicated report blocks in `detune`/`loiter` (split-by-bound + best-3
  selection sort), `refine` exporting its final separation so `meet` stops re-scanning for
  it, and switching the pipeline's `run common./run orbital.` to `runoncepath` (one `meet`
  pass currently reloads both libraries ~6×).
- **Two open findings in the descent code:** the ignition fallback `f_cmd = f_max`
  conflates `bisect`'s two bracket failures — safe either way, but the log cannot tell
  which happened — and `bisect`'s failure path prints four lines that would tear the
  fixed-row readout mid-burn.
- **Terrain certification, deferred by choice.** `plan_doi.ks` fixes `pdi_height` and hands
  clearance to the pilot's eye on the map. `notes/terrain-certification.md` is the design
  for putting it back in software — the chord bound for the arc, the walk for the coast,
  and `h_pdi` as the max of three demands — and names the attachment point.
  `reference/original/optimize_descent_angle.ks` is the working corridor sweep it would
  reuse; the script is orphaned meanwhile (its header says so) and kept for that reason.
- **Restyle** of `wiki/Home.md` and Chapter 1 against the vendored `schuyler-docs` skill.
  Partly structural, not just sentence-level: Chapter 1's "Mission briefing" opener is a
  learning-objective list in promissory "you will" address, banned twice over by the
  drafting conventions. Whether "Mission briefing" survives as a chapter convention is
  Schuyler's call at restyle time. The restyle must also add the front-matter AI
  disclosure the vendored skill's honesty principle calls for — no home for it exists yet.
- **Chapter 9's honesty box** wants the circularity audit: the planners lean on circular
  assumptions only for seeds and crossing-time proration (`ang/360·T`), warned at
  e > 0.02 and absorbed by `refine`; `angle_ahead`, `time_to_apsis` (mean anomaly, exact),
  `closest_approach`, `match_planes` and `rendezvous` are eccentricity-proof.
- **Drafting convention to revisit:** the answer-don't-author template puts the opening
  sentence before the pasted paragraphs, following the theremin source verbatim. A
  reviewer argued the reverse ordering. Revisit if chapter 2 drafting shows it matters.

### Next up

Chapters 2 (telemetry library — first real `lib/` code) and 3 (rocket equation, derived
and measured). Create `lib/` and `missions/` alongside.
