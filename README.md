# Kinematic Analysis of Planar Linkages & Mechanisms (MATLAB)

Kinematic analysis — **position, velocity, and acceleration** — of three classic planar
mechanisms, with live MATLAB animations of both the moving linkage and its instantaneous
motion values. Each mechanism is analysed under **Grashoffian and non‑Grashoffian**
conditions (i.e. whether it can fully rotate or only oscillate).

> Course project — *Kinematics of Machines*, under **Prof. Jayant Kumar Dutt** (Sep 2022 – Nov 2022).
> The 4‑bar and slider‑crank are the foundational building blocks of robotic manipulator
> linkages, so the analysis here maps directly onto robotics fundamentals.

---


## What this project does

For each mechanism you enter its link lengths and the crank's initial angle, angular
velocity, and angular acceleration. The program then:

1. **Sweeps the crank** through (up to) a full 360° rotation, one degree at a time.
2. **Solves the position** of every joint at each step (loop‑closure geometry).
3. **Solves the velocity and acceleration** of the moving links and joints at each step.
4. **Animates** the result in a MATLAB figure — the linkage drawn on the left, and the
   live numeric motion values printed on the right — updating frame by frame.

If the entered link lengths make a configuration geometrically impossible (e.g. the loop
cannot close, or the mechanism is **non‑Grashoffian** and the crank cannot complete a full
turn), the program detects this and either restricts the crank's travel to its valid range
or prints a message such as `NON Grashoffian` / `NOT POSSIBLE`.

---

## The three mechanisms

| Folder | Mechanism | What it models |
|--------|-----------|----------------|
| [`4r_4_bar/`](4r_4_bar/) | **4R four‑bar linkage** | Four rigid links joined by four revolute (pin) joints. The archetypal linkage — depending on link proportions it behaves as a crank‑rocker, double‑crank, double‑rocker, or rocker‑crank. |
| [`slider_crank/`](slider_crank/) | **Offset slider‑crank** | A rotating crank driving a slider through a coupler, with an optional perpendicular **offset `e`** between the slider path and the crank pivot. |
| [`quick_return/`](quick_return/) | **Quick‑return mechanism** | A crank‑driven slotted‑lever (Whitworth / shaper‑type) mechanism where the forward stroke is slower than the return stroke — used in shaping/slotting machines. Includes **Coriolis** acceleration analysis. |

---

## Folder structure & why

```
Kinetic analysis/
├── README.md                        ← this file
│
├── 4r_4_bar/                        ← 4-bar four-revolute linkage
│   ├── untitled.m                   ← MAIN script: run this. Inputs, Grashof
│   │                                  classification, position solve, animation.
│   └── velocity_analysis.m          ← FUNCTION: velocity + acceleration of the
│                                       coupler/follower (called each frame).
│
├── slider_crank/                    ← offset slider-crank
│   ├── slidercrank.m                ← MAIN script: run this. Inputs, position
│   │                                  solve, animation.
│   ├── velocity_analysis_of_slider_crank.m       ← FUNCTION: ω of coupler, v of slider.
│   └── accelaration_analysis_of_slider_crank.m   ← FUNCTION: α of coupler, a of slider.
│
└── quick_return/                    ← quick-return (slotted-lever) mechanism
    ├── quickreturn.m                ← MAIN script: run this. Inputs, position
    │                                  solve, animation.
    └── velocity_quickreturn.m       ← FUNCTION: velocity + acceleration, incl. Coriolis.
```

**Why it is organised this way**

- **One folder per mechanism** keeps each self‑contained study separate and easy to grasp.
- Inside each folder there is a **main "driver" script** (the one you run) and one or more
  **analysis functions** it calls. This is the standard MATLAB pattern:
  the script handles input, the loop, and the drawing; the functions do the pure math.
  Splitting them keeps the geometry/animation readable and the physics reusable.
- The driver script calls its analysis function **once per crank angle** inside the sweep
  loop, so the on‑screen velocity/acceleration numbers stay in sync with the drawn pose.

> **Note on the file name `untitled.m`** — this is the main script for the 4‑bar linkage
> (MATLAB's default unsaved‑file name). Run it just like the other main scripts. You may
> rename it to something like `four_bar.m` if you prefer; nothing else references it by name.

---

## Requirements

- **MATLAB** (any reasonably recent release).
- **Symbolic Math Toolbox** — required by the 4‑bar analysis
  ([`velocity_analysis.m`](4r_4_bar/velocity_analysis.m)), which uses `syms` / `solve`
  to solve the velocity and acceleration equations symbolically.
- The slider‑crank and quick‑return use only closed‑form formulas and need no extra toolbox.

---

## How to run

Each mechanism is run from its **main script**. In MATLAB:

1. Open MATLAB and `cd` into the mechanism's folder (so its function file is on the path).
   For example, for the 4‑bar:
   ```matlab
   cd '4r_4_bar'
   ```
2. Run the main script:

   | Mechanism | Command |
   |-----------|---------|
   | 4‑bar linkage | `untitled` |
   | Slider‑crank | `slidercrank` |
   | Quick‑return | `quickreturn` |

3. **Type the requested values** at the prompts that appear in the Command Window
   (see *Inputs* below). Press <kbd>Enter</kbd> after each.
4. A figure window opens and **animates** the mechanism. The left panel shows the moving
   linkage; the right panel shows the live velocity/acceleration readouts.

> Keep the units consistent (see *Units & conventions*). Angles are entered in **degrees**.

---

## Inputs and outputs

Below, "input" is what you type at the prompts; "output" is what you see in the animated
figure. All outputs are recomputed at every 1° step of the crank and shown live.

### 1) 4‑bar linkage — [`untitled.m`](4r_4_bar/untitled.m)

**Inputs (prompted):**

| Prompt | Symbol | Meaning |
|--------|--------|---------|
| `input len:` | crank / input link length | the driven link |
| `frame len:` | frame (fixed) link length | ground link between the two pivots |
| `fl len` (`fl:`) | follower length | output link |
| `coupler len` (`co:`) | coupler length | link joining input to follower |
| `initial crank angle:` | θ₀ (deg) | starting angle of the input link |
| `initial angular velocity of input:` | ω₂ | crank angular velocity |
| `initial angular accelaration:` | α₂ | crank angular acceleration |

**What it computes / outputs (left = animation, right = numbers):**
- The four links drawn and animated (input = magenta, coupler = blue, follower = cyan, frame = fixed).
- `w of coupler`, `w of follower` — angular velocities ω₃, ω₄.
- `v1`, `s1` — velocity (vector `i,j`) and speed of the coupler–follower joint (point B).
- `v2`, `s2` — velocity and speed of the crank–coupler joint (point A).
- `a1`, `a1_S` — acceleration (vector & magnitude) of point A.
- `a2`, `a3` — angular accelerations of coupler (α₃) and follower (α₄).
- `a4`, `a5` — acceleration (vector & magnitude) of point B.

**Grashof handling:** before sweeping, the script checks the extreme (limit) positions and
classifies the linkage (crank‑rocker, double‑crank, rocker‑crank, double‑rocker). It then
restricts the crank's angular range accordingly, and prints `NON Grashoffian` if a full
rotation is not physically possible.

### 2) Offset slider‑crank — [`slidercrank.m`](slider_crank/slidercrank.m)

**Inputs (prompted):**

| Prompt | Symbol | Meaning |
|--------|--------|---------|
| `length of input link:` | crank length (l₂) | the driven link |
| `coupler len:` | coupler / connecting‑rod length (l₃) | |
| `e=` | offset `e` | perpendicular offset of the slider path from the crank pivot (`0` = in‑line slider‑crank) |
| `initial crank angle:` | θ₀ (deg) | |
| `initial angular velocity of input:` | ω₂ | |
| `angular accelaration of input :` | α₂ | |

**What it computes / outputs:**
- Animated crank (magenta) + coupler (blue) driving the slider (marked by a small circle).
- `angular vel. of coupler` — ω₃ (from [`velocity_analysis_of_slider_crank.m`](slider_crank/velocity_analysis_of_slider_crank.m)).
- `velocity of slider` — linear velocity of the slider.
- `accelaration of slider` — from [`accelaration_analysis_of_slider_crank.m`](slider_crank/accelaration_analysis_of_slider_crank.m).
- `ang. accelaration of coupler` — α₃.
- Prints `NOT POSSIBLE` if the offset/lengths make the coupler unable to reach the slider path.

### 3) Quick‑return mechanism — [`quickreturn.m`](quick_return/quickreturn.m)

**Inputs (prompted):** link lengths `l1, l2, l4, l5, l6` (as defined on the course
slide/diagram), the initial crank angle, its angular velocity, and its angular acceleration.

| Prompt | Meaning |
|--------|---------|
| `l1:` | distance between the two fixed pivots (O₂–O₄) |
| `l2:` | crank length |
| `l4:` | slotted lever (rocker) length |
| `l5:` | connecting link to the slider (ram) |
| `l6:` | vertical offset of the slider (ram) line |
| `initial crank angle:` | θ₀ (deg) |
| `initial crank angular velocity:` | crank ω |
| `initial crank angular accelaration:` | crank α |

**What it computes / outputs** (via [`velocity_quickreturn.m`](quick_return/velocity_quickreturn.m)):
- Animated crank, slotted lever, and connecting link driving the ram.
- `slider velocity` and `accelaration of slider` — the ram's linear velocity/acceleration.
- `rocker angular velocity` and `ang. accl of rocker` — ω₄, α₄ of the slotted lever.
- `slider velocity along slot` and `slider accelaration along slot` — motion of the crank pin *within* the slot.
- `slider accl. prep. to slot` — the perpendicular acceleration, which includes the
  **Coriolis** term (`2·ω₄·v_slot`) plus the tangential term (`s₄·α₄`) — the hallmark of a
  slotted‑lever mechanism.

---

## How the results are obtained (method)

All three follow the same classical approach:

1. **Position analysis — loop‑closure.**
   The mechanism forms a closed vector loop. Writing the loop as a sum of link vectors and
   splitting into x‑ and y‑components gives equations that are solved for the unknown link
   angles (and slider position) at each crank angle. The 4‑bar solves this with the standard
   half‑angle (Freudenstein) substitution; the slider‑crank and quick‑return solve theirs in
   closed form with trig.

2. **Velocity analysis.**
   Differentiate the loop‑closure equations once. For the 4‑bar this is set up as a small
   linear system in ω₃, ω₄ and solved symbolically (`solve`); for the other two it reduces to
   direct closed‑form expressions. Joint velocities are found from `v = ω × r`.

3. **Acceleration analysis.**
   Differentiate again. This yields the angular accelerations (α₃, α₄) and joint
   accelerations, including **normal (`ω²r`), tangential (`αr`)**, and — for the quick‑return —
   **Coriolis** components arising from the pin sliding inside the moving slot.

4. **Animation.**
   The crank angle is stepped from θ₀ to θ₀ + 360° in 1° increments. At each step the joint
   coordinates are computed, the links are redrawn with `line`, and the numeric results are
   printed with `text`; `drawnow` produces the frame‑by‑frame animation.

---

## Units & conventions

- **Angles are entered and displayed in degrees.** (The code uses MATLAB's `sind/cosd/asind`
  degree‑based trig, plus `deg2rad` where radians are needed internally.)
- **Lengths are unitless** — use any consistent unit (mm, cm, m). Velocities and
  accelerations come out in the corresponding derived units per the input ω and α.
- **Coordinate frame:** the fixed pivot O₂ is placed at the origin `(0,0)`; the second fixed
  pivot lies along the x‑axis (4‑bar / slider) or below on the y‑axis (quick‑return).
- **Grashof check:** the 4‑bar compares `2·(longest + shortest)` against the sum of all four
  links to decide whether continuous rotation is possible, and selects the animation branch
  (crank‑rocker / double‑crank / rocker‑crank / double‑rocker) accordingly.

---

## Example (4‑bar crank‑rocker)

```
>> cd '4r_4_bar'
>> untitled
input len:2
frame len:4
fl len:4          % (prompt shows "fl len")
coupler len:5
initial crank angle:0
initial angular velocity of input: 10
initial angular accelaration:0
```
A figure opens showing the four‑bar rotating, with the coupler/follower angular velocities
and joint accelerations updating live beside it.

---

## Tips & troubleshooting

- **"Undefined function" when running a main script** → make sure you `cd` into that
  mechanism's folder first (so its analysis function is on the MATLAB path), or add the
  folder with `addpath`.
- **`NON Grashoffian` / `NOT POSSIBLE`** → the link lengths you entered cannot form the
  requested full‑rotation motion; try lengths that satisfy the Grashof condition, or a
  smaller offset `e` for the slider‑crank.
- **Animation runs very fast/slow** → adjust the crank step size (the `:1:` in the
  `theta = ...` line) or add a short `pause()` inside the loop.
- **Symbolic solve is slow (4‑bar)** → this is expected; the 4‑bar solves its velocity and
  acceleration equations symbolically every frame via the Symbolic Math Toolbox.
```
