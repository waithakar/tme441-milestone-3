# Mechanical Design and Calculations

TME 441 | Milestone 3: Object Manipulation | Team 2

This analysis checks whether the lifting structure, 28BYJ-48 stepper motor, and servo-driven gripper can support and manipulate the specified 3-inch cardboard cube. The calculations use measured component masses, dimensions extracted from our STEP models, and stated assumptions for quantities that were not measured.

## 1. Design inputs and assumptions

| Parameter | Value | Basis |
|---|---:|---|
| Maximum design payload | 50 g | Assignment upper limit |
| Cube side length | 76.2 mm | Assignment / `ref_cube_3in.step` |
| Gravitational acceleration | 9.81 m/s² | Standard approximation |
| Motor supply | 5 V | Team README |
| Printed material | SUNLU PLA+ 2.0 | Team-confirmed |
| Infill | 15% gyroid | Team-confirmed |
| Solid filament density | 1.21 g/cm³ | SUNLU product specification |
| Filament reference tensile strength | 46 ± 5 MPa | SUNLU product specification; not printed-part allowable strength |
| Filament reference flexural modulus | 2750 ± 200 MPa | SUNLU product specification; not printed-part stiffness |
| Effective elastic modulus for illustrative structural calculations | 500 MPa | Assumed; sensitivity at 250 and 1000 MPa |
| Design load/torque margin target | 2 | Assumed design target, not an assignment requirement |
| Jaw friction coefficient | 0.30 | Assumed; sensitivity 0.20–0.50 |
| String length | 130 cm | Team notes; not a mass measurement |

The CAD models describe the exterior solid geometry, not the internal 15% gyroid structure. Wall count, layer height, print orientation, and effective strength are not known. Nominal geometric stresses and illustrative deflections are calculated below; a verified material failure factor of safety cannot be established from the available data. Calculations use N, mm, N·mm and MPa (1 MPa = 1 N/mm²) unless otherwise stated.

## 2. Component masses and design lifting load

### Measured masses

| Component | Quantity | Total mass (g) | Load classification |
|---|---:|---:|---|
| 28BYJ-48 stepper motor | 1 | 32.31 | Fixed at top |
| Smraza S51 / SG90 servo with lead and horn | 1 | 10.06 | Moves with carriage |
| Rollers | 2 | 1.78 | Included in moving load conservatively |
| Pinion | 1 | 2.14 | Moves with carriage |
| Carriage | 1 | 34.14 | Moves vertically |
| Rack cover | 1 | 14.58 | Moves vertically |
| **Total measured components** | | **95.01** | Not all lifted |

The stepper motor and fixed frame do not lift their own weight. The measured moving subtotal, including both rollers, is:

$$
m_{\mathrm{measured,moving}}=10.06+1.78+2.14+34.14+14.58=62.70\ \mathrm{g}
$$

### Estimates for unweighed parts

The unweighed parts are estimated using their nominal solid CAD volumes and the filament density. This deliberately overestimates polymer mass relative to a part with 15% infill, assuming the printed exterior matches the CAD model. It does not include extra hardware.

$$
m_{\mathrm{solid}}=\rho V,\qquad \rho=0.00121\ \mathrm{g/mm^3}
$$

| Part / STEP file | CAD volume (mm³) | Solid-equivalent mass (g) |
|---|---:|---:|
| Left jaw | 10,905.45 | 13.20 |
| Right jaw | 10,515.45 | 12.72 |
| Spool | 14,699.21 | 17.79 |
| Top crossbar | 42,432.43 | 51.34 |
| Left upright | 52,448.64 | 63.46 |
| Right upright | 53,750.11 | 65.04 |

An additional 10 g is assumed for unweighed moving fasteners, string and miscellaneous hardware. This allowance is not a measured upper bound. The string length is known but its mass was never measured.

$$
m_{\mathrm{lift}}=62.70+13.20+12.72+10+50=148.62\ \mathrm{g}
$$

Round up to a preliminary design load of 150 g (100 g moving mechanism plus 50 g payload). The estimated complete moving mechanism mass has not been directly weighed.

$$
W=m_{\mathrm{lift}}g=(0.150)(9.81)=\boxed{1.4715\ \mathrm{N}}
$$

## 3. Stepper motor and spool torque

The spool is driven by the 5 V 28BYJ-48 geared stepper motor through the ULN2003 driver. The STEP model gives the following geometry:

| Spool parameter | Value |
|---|---:|
| Overall length | 137 mm |
| Main shaft diameter | 10 mm |
| Winding groove diameter | 16 mm |
| Bare winding radius | 8 mm |
| Flange radius | 11 mm |
| Groove center spacing | 104 mm |
| Groove width | 10 mm |

### Free-body model

```text
                  Driven spool
             O================O
             |                |
            T1               T2
             ↑                ↑
             +---- carriage ---+
                      ↓ W
```

With vertical strings and equal loading at constant lifting speed:

$$
\sum F_z=T_1+T_2-W=0
$$

$$
T_1=T_2=\frac{1.4715}{2}=\boxed{0.73575\ \mathrm{N}}
$$

The two strings share the weight but their torque contributions add:

$$
\tau_{\mathrm{lift}}=T_1r+T_2r=Wr
$$

At the bare groove radius:

$$
\tau_{8}=(1.4715)(8)=\boxed{11.77\ \mathrm{mN\,m}}
$$

For a larger effective radius of 11 mm (flange-radius screening case, assuming the string remains contained):

$$
\tau_{11}=(1.4715)(11)=\boxed{16.19\ \mathrm{mN\,m}}
$$

The Kiatronics datasheet gives in-traction torque greater than 34.3 mN·m at 120 Hz and pull-in torque of 300 gf·cm:

$$
\tau_{\mathrm{pull-in}}=300(9.80665\times10^{-5})=29.42\ \mathrm{mN\,m}
$$

These are geared output reference values; the 64:1 nominal internal reduction is not applied again.

| Winding radius | Ideal load torque (mN·m) | 2× torque target (mN·m) | In-traction reference / ideal torque | Pull-in reference / ideal torque |
|---|---:|---:|---:|---:|
| 8 mm | 11.77 | 23.54 | 2.91 | 2.50 |
| 11 mm | 16.19 | 32.37 | 2.12 | 1.82 |

The nominal in-traction reference exceeds the ideal load torque by more than a factor of two at both radii. The pull-in reference does not meet the assumed 2× target at the flange radius, although it exceeds the ideal load torque. The motor appears adequate for slow lifting, but start-up and actual operating speed must be validated. The datasheet does not establish available torque at every speed or with the actual ULN2003 voltage drop.

A more complete torque model is:

$$
\tau_{\mathrm{req}}=m(g+a)r+J_{\mathrm{spool}}\alpha+\tau_{\mathrm{friction}}
$$

Acceleration, guide friction, spool inertia and string winding variation were not measured. The 2× target provides a screening margin, not a measured allowance for these losses. The repository starter test uses 2048 steps/revolution and 10 RPM, equivalent to about 341 commanded steps/s; this is not evidence that the demonstration used the same speed, and the datasheet's 120 Hz test convention may differ.

At constant 8 mm radius, ideal string travel per revolution is:

$$
\Delta h=2\pi r=2\pi(8)=50.27\ \mathrm{mm/rev}
$$

At 10 RPM this corresponds to approximately 8.38 mm/s, if the motor completes every step. The full 130 cm string length is not the vertical lift travel because string is shared between winding, attachment and hanging sections.

## 4. Structural analysis

### 4.1 Loads and reactions

The upper structure supports the moving load, motor, spool, and crossbar. Use solid-equivalent masses for the unweighed upper parts:

$$
W_{\mathrm{top}}=1.4715+(0.03231+0.01779+0.05134)(9.81)=\boxed{2.467\ \mathrm{N}}
$$

For a symmetric load on two uprights, the ideal reaction is 1.233 N per upright. The motor is mounted off-center, so actual reactions are unequal. In general, with supports separated by L and downward loads P_i at x_i measured from the left support:

$$
R_B=\frac{\sum P_i x_i}{L},\qquad R_A=\sum P_i-R_B
$$

For screening, assign the entire upper load to one upright plus its own estimated weight. This is a deliberately severe vertical load-sharing case, not a proof for arbitrary overhangs or overturning.

### 4.2 Vertical upright compression, bending and buckling

The nominal upright height is 229 mm. CAD slices of the straight section (z = 150, 200 and 230 mm in the common coordinate system) give:

| Property | Value |
|---|---:|
| Nominal cross-sectional area A | 173.60 mm² |
| Weak-axis centroidal second moment I_x | 5003.21 mm⁴ |
| Other centroidal second moment I_y | 11713.04 mm⁴ |
| Fore-aft extreme fiber distance c | 11.2 mm |

These were obtained by intersecting the STEP solid with a thin 0.02 mm slab and dividing the slab volume and centroidal inertia by its thickness. The moments are about the model axes; buckling uses the smaller listed axis moment as a nominal approximation.

Using the heavier upright's solid-equivalent mass:

$$
P=2.467+(0.06504)(9.81)=3.105\ \mathrm{N}
$$

$$
\sigma_c=\frac{P}{A}=\frac{3.105}{173.60}=\boxed{0.0179\ \mathrm{MPa}}
$$

An assumed 100 mm fore-aft eccentricity of the entire upper load gives a deliberately simplified bending demand on one upright:

$$
M=2.467(100)=246.7\ \mathrm{N\,mm}
$$

$$
\sigma_b=\frac{Mc}{I_y}=\frac{246.7(11.2)}{11713.04}=0.236\ \mathrm{MPa}
$$

$$
\sigma_{\mathrm{combined}}=\sigma_c+\sigma_b=\boxed{0.254\ \mathrm{MPa}}
$$

The 100 mm eccentricity is a screening assumption, not an extracted load location. The real frame, guide loads and attachment stiffness determine the actual bending distribution.

For a fixed-free ideal column (effective length factor K = 2), using assumed effective modulus E = 500 MPa:

$$
P_{cr}=\frac{\pi^2EI_x}{(KL)^2}=\frac{\pi^2(500)(5003.21)}{(2\cdot229)^2}=\boxed{117.7\ \mathrm{N}}
$$

$$
\frac{P_{cr}}{P}=\frac{117.7}{3.105}=37.9
$$

This is an illustrative elastic buckling load ratio, not a verified printed-part safety factor. At E = 250 MPa the ratio becomes about 19.0; at E = 1000 MPa it becomes 75.8. Local wall buckling, layer separation and joint failure are not represented.

### 4.3 Upper crossbar bending and deflection

The crossbar overall width across the robot is 146 mm. Its central horizontal web is 22.4 mm wide and 8 mm deep in the vertical direction. The nominal second moment for vertical bending is:

$$
I=\frac{bh^3}{12}=\frac{22.4(8)^3}{12}=955.73\ \mathrm{mm^4}
$$

The CAD-derived central section gives the same result (955.74 mm⁴). As a simplified screening model, use the entire 146 mm overall length as an effective simply supported span, and place the entire upper load at its midpoint. This is not the actual frame load arrangement; the motor and shaft apply loads near the ends and local sections differ near attachments.

```text
               ↓ P = 2.467 N
    A  ▲──────────┼──────────▲  B
       ↑ RA      L/2         ↑ RB
       |<------ 146 mm ------>|
```

$$
M_{\max}=\frac{PL}{4}=\frac{2.467(146)}{4}=90.05\ \mathrm{N\,mm}
$$

$$
\sigma_b=\frac{M_{\max}c}{I}=\frac{90.05(4)}{955.74}=\boxed{0.377\ \mathrm{MPa}}
$$

$$
\delta_{\max}=\frac{PL^3}{48EI}=\frac{2.467(146)^3}{48(500)(955.74)}=\boxed{0.335\ \mathrm{mm}}
$$

At twice the screening load, nominal bending stress is 0.754 MPa and deflection is 0.670 mm. This calculation does not resolve mounting holes, reduced sections near the upright interfaces, torsion from eccentric loads, or actual joint stiffness.

### 4.4 Spool shaft bending and torsion

The spool is supported at its two ends. Its main shaft is 10 mm diameter and one reduced end is 7.9 mm diameter. The two grooves are located at y = ±52 mm in the STEP model. The crossbar shaft openings lie near y = ±69 mm; use an approximate 138 mm support-center span.

The shaft carries both string tension and its own weight. A simplified equivalent central load is used to screen main-shaft bending:

$$
P_s=W+(0.01779)(9.81)=1.646\ \mathrm{N}
$$

$$
M_s=\frac{P_s L_s}{4}=\frac{1.646(138)}{4}=56.79\ \mathrm{N\,mm}
$$

For a nominal solid circular section of diameter d = 10 mm:

$$
I=\frac{\pi d^4}{64}=490.87\ \mathrm{mm^4},\qquad J=\frac{\pi d^4}{32}=981.75\ \mathrm{mm^4}
$$

$$
\sigma_b=\frac{32M_s}{\pi d^3}=\boxed{0.578\ \mathrm{MPa}}
$$

Using the 11 mm winding-radius torque, 16.19 N·mm:

$$
\tau_s=\frac{16T}{\pi d^3}=\boxed{0.0824\ \mathrm{MPa}}
$$

A nominal equivalent-stress indicator (isotropic von Mises expression, not a validated printed-PLA failure criterion):

$$
\sigma_{\mathrm{eq}}=\sqrt{\sigma_b^2+3\tau_s^2}=0.596\ \mathrm{MPa}
$$

$$
\delta_s=\frac{P_sL_s^3}{48EI}=\boxed{0.367\ \mathrm{mm}}
$$

Using the same full bending moment and torque at the 7.9 mm reduced end gives nominal bending and shear stresses of 1.17 MPa and 0.167 MPa, respectively. This is a screening comparison, not the actual local stress at the end. The motor coupling cutout, string holes, print layers and diameter transitions can produce stress concentrations not included here.

### 4.5 Structural results and sensitivity

| Quantity | Nominal screening result | At 2× load |
|---|---:|---:|
| Upright compression plus assumed bending | 0.254 MPa | 0.508 MPa |
| Crossbar bending stress | 0.377 MPa | 0.754 MPa |
| Main shaft equivalent stress | 0.596 MPa | 1.19 MPa |
| Reduced shaft end nominal equivalent stress | 1.21 MPa | 2.42 MPa |

| Assumed effective modulus | Crossbar deflection | Shaft deflection | Upright buckling reference load |
|---|---:|---:|---:|
| 250 MPa | 0.669 mm | 0.734 mm | 58.9 N |
| 500 MPa | 0.335 mm | 0.367 mm | 117.7 N |
| 1000 MPa | 0.167 mm | 0.184 mm | 235.4 N |

The nominal stresses are small relative to the published filament tensile-strength reference. This supports the plausibility of the design under the modeled gravity loads, but dividing published tensile strength by these stresses would not give a defensible actual safety factor for a 15% infill part. No structural failure load, effective modulus, layer strength or joint strength was measured. The assumed stiffness values are sensitivity cases rather than guaranteed lower or upper bounds.

## 5. Servo and gripping force

The physical servo is identified as the Smraza S51 / SG90, and its product listing specifies stall torque of 1.9 kgf·cm at 6 V. The repository calls it a 5 g hobby servo; the physical scale measurement (10.06 g including lead and horn) and label are used for this analysis.

The pinion STEP model has 20 teeth and approximately 22 mm outside diameter. The 20 teeth were confirmed from the repeated tooth-tip geometry. Assuming standard full-depth gear proportions:

$$
m_g=\frac{d_o}{Z+2}=\frac{22}{20+2}=1\ \mathrm{mm}
$$

$$
r_p=\frac{m_g Z}{2}=\boxed{10\ \mathrm{mm}}
$$

The pitch radius is inferred from the standard gear geometry, not a directly dimensioned pitch circle. The following model assumes opposing racks share the pinion torque equally and each jaw contacts the cube.

```text
              friction ↑       ↑ friction
        left jaw  N → [ cube ] ← N  right jaw
                           ↓ Wp
              pinion drives both racks
```

### 5.1 Minimum normal force to prevent slipping

$$
W_p=m_pg=(0.050)(9.81)=0.4905\ \mathrm{N}
$$

For a friction-held cube, each jaw applies normal force N and provides up to μN of upward friction:

$$
2\mu N\ge W_p
$$

Using assumed μ = 0.30:

$$
N_{\min}=\frac{0.4905}{2(0.30)}=\boxed{0.8175\ \mathrm{N\ per\ jaw}}
$$

The 2× grip design target is 1.635 N per jaw. If the jaws mechanically support the cube from below, the friction-only calculation is not the actual load path.

### 5.2 Torque required at the servo

For ideal equal rack forces:

$$
T_{\mathrm{servo}}=2Nr_p
$$

$$
T_{\min}=2(0.8175)(10)=16.35\ \mathrm{mN\,m}
$$

Assuming an illustrative transmission efficiency of 70% and a 2× grip target:

$$
T_{\mathrm{design}}=\frac{2T_{\min}}{0.70}=\boxed{46.71\ \mathrm{mN\,m}}
$$

### 5.3 Available servo torque and comparison

$$
T_{\mathrm{stall,6V}}=1.9(0.0980665)=0.1863\ \mathrm{N\,m}
$$

The robot uses 5 V, not 6 V. A rough voltage-proportional estimate gives:

$$
T_{\mathrm{stall,5V}}\approx 0.1863\frac{5}{6}=155.3\ \mathrm{mN\,m}
$$

This is an unverified stall-torque estimate, not the continuous or actual gripping torque. For a screening case, assume only half this estimated stall torque is usable (77.6 mN·m); the assumed 70% efficiency then gives:

$$
N_{\mathrm{screen}}=\frac{0.70(77.6)}{2(10)}=\boxed{2.72\ \mathrm{N\ per\ jaw}}
$$

| Assumed friction μ | Minimum normal force per jaw (N) | Required servo torque with 2× grip and 70% efficiency (mN·m) |
|---|---:|---:|
| 0.20 | 1.226 | 70.07 |
| 0.30 | 0.818 | 46.71 |
| 0.50 | 0.491 | 28.03 |

The 77.6 mN·m screening case exceeds the calculated target for all three assumed friction values, but neither the actual torque nor the friction or efficiency was measured. The result supports feasibility rather than proving the servo can sustain that force.

### 5.4 Avoiding damage to the payload

The assignment requires the cardboard to remain undamaged. Gripping force must be high enough to prevent slip but low enough to avoid crushing or creasing the box. Average contact pressure is:

$$
p=\frac{N}{A_{\mathrm{contact}}}
$$

The actual contact area and cardboard crushing limit are unknown, so no allowable numerical pressure is claimed. The servo should close only far enough to maintain a secure grip; a stall-torque specification is not a recommended operating point. Visual inspection after gripping and lifting is needed to validate this requirement.

## 6. Flipping and validation considerations

The cube must rotate 90° about a horizontal axis. If it is tipped about a bottom edge while on a surface, the initial gravitational resisting moment for a uniform 50 g cube is:

$$
M_{\mathrm{edge}}=W_p\frac{s}{2}=0.4905(38.1)=18.69\ \mathrm{N\,mm}
$$

This is an illustrative edge-tipping model only, not the required motor torque for our actual flipping maneuver. The actual pivot, contact forces and actuator lever arm would be needed for that conversion.

The following checks complement the calculations. The supplied demonstration videos are evidence available to the team; the table does not claim that every check has been independently verified.

| Requirement / failure mode | Validation check |
|---|---|
| Lift the cube | Confirm lift from rest without missed steps, stalling or slipping |
| Drive while lifted | Confirm the cube remains secured during forward/backward travel |
| Flip the cube | Verify a different face ends on top after a 90° horizontal-axis rotation |
| Protect the cardboard | Inspect for creases, crushing or other damage after manipulation |
| Camera clearance | Confirm the HuskyLens view remains unobstructed in lifted position |
| Structure and spool | Check for excessive deflection, binding, loose joints and uneven winding |

## 7. Conclusion

For an estimated 150 g combined moving mass, the ideal lifting torque is 11.77–16.19 mN·m over the modeled winding-radius range. The stepper's 34.3 mN·m in-traction reference provides a nominal torque ratio of 2.12–2.91. Its pull-in reference provides 1.82–2.50, so the selected 2× start-up target is not met at the largest modeled radius. Actual lifting performance depends on operating speed and losses.

The nominal structural screening stresses and estimated deflections are small under the assumed loads, suggesting that the frame and spool are reasonable for the intended lightweight payload. The structural results are not a certification of the strength of the printed parts or joints.

For the gripper, the required force is 0.818 N per jaw at the assumed friction coefficient of 0.30. The corresponding servo torque target including the 2× margin and assumed efficiency is 46.71 mN·m. The servo's estimated capacity suggests it can grip the specified payload, subject to verification of actual force and cardboard damage. Overall, these calculations support the feasibility of the mechanical design, with experimental demonstration needed to validate the assumptions.

## References and data sources

- [Team 2 Milestone 3 repository](https://github.com/waithakar/tme441-milestone-3) — README, motor supply and starter code.
- [Kiatronics 28BYJ-48 5 V stepper motor datasheet, p. 1](https://www.mouser.com/datasheet/2/758/stepd-01-data-sheet-1143075.pdf) — torque and voltage specifications.
- [Smraza S51 / SG90 product listing](https://www.amazon.com/dp/B07L2SF3R4) — 6 V stall torque, as shown in the team's product screenshots.
- [SUNLU PLA+ 2.0 product specifications](https://www.sunlu.com/products/223) — filament density and reference mechanical properties; [additional manufacturer specifications](https://store.sunlu.com/collections/fdm-3d-printing/products/moq-6kg-pla-2-0-upgraded-pla-pla-plus-3d-printer-filament-1kg).
- TME 441 Milestone 3 assignment specifications supplied by the team — payload and manipulation requirements.
- Team scale photographs and STEP models (`upright_left.step`, `upright_right.step`, `crossbar_top.step`, `spool.step`, `carriage.step`, `rack_cover.step`, `jaw_left.step`, `jaw_right.step`, `roller.step`, `pinion.step`, `ref_cube_3in.step`) — measured masses and nominal geometry. Geometry evaluated using CadQuery/Open Cascade.
- Team-confirmed manufacturing settings: SUNLU PLA+ 2.0, 15% gyroid infill. Other print settings are unknown.
