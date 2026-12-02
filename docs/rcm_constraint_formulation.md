# Remote Center of Motion Constraint: Formulation and Implementation

This document derives the Remote Center of Motion (RCM) constraint used by the
`phantom_panda_teleop` ROS 2 package. It connects the physical trocar geometry to
the Cartesian tool-tip mapping, the commanded flange pose, the differential
constraint, and the residual monitored at runtime.

> [!IMPORTANT]
> The geometric mapping makes every **commanded** shaft line pass through the
> registered RCM. The physical shaft can still miss the RCM because of calibration,
> tool flex, transform error, controller tracking error, latency, or collision.
> Consequently, the measured residual and the downstream MoveIt Servo safety layer
> remain essential.

## 1. Physical idea

In laparoscopic manipulation, the instrument enters the trainer through a small
trocar. The instrument may:

1. pivot about the trocar in two angular directions;
2. translate along its own shaft (insertion/retraction); and
3. roll about its shaft.

The RCM geometry permits roll, but this position-only architecture does not command it;
the roll present when the clutch engages is preserved.

It may not translate laterally at the trocar. If the shaft centerline ceases to pass
through the trocar center, it pushes sideways on the port and can displace the box.
The RCM constraint removes those two lateral degrees of freedom at the port.

```mermaid
flowchart LR
    H["Haptic pose"] --> O["Clutch-relative offset"]
    O --> F["Deadband and low-pass filter"]
    F --> M["Construct a scaled Cartesian tip target"]
    M --> G["Construct an RCM-valid flange pose"]
    G --> C["Closed-loop Cartesian twist"]
    C --> S["MoveIt Servo"]
    S --> R["FR3 and tool"]
    R --> V["Measured shaft-line residual"]
    V -. "monitor" .-> G
```

## 2. Frames, vectors, and sign conventions

All positions and Cartesian command components below are expressed in the robot base
frame, `fr3_link0`, unless stated otherwise.

| Symbol | Meaning | Unit |
|---|---|---:|
| $\mathbf p_c$ | Fixed registered RCM/trocar-center position | m |
| $\mathbf p_e$ | Robot flange position (`fr3_link8`) | m |
| $\mathbf p_t$ | Tool-tip position (`biorob_tool_tip`) | m |
| $L$ | Flange-to-tip tool length | m |
| $\mathbf u$ | Unit shaft vector from the RCM toward the flange | 1 |
| $\mathbf z_e$ | Flange local $+Z$ axis, from flange toward tool tip | 1 |
| $\lambda_e$ | Distance from RCM to flange, outside the box | m |
| $r$ | Insertion depth from RCM to tip, inside the box | m |
| $\theta$ | Azimuth about the base-frame $+Z$ axis | rad |
| $\phi$ | Polar tilt measured down from base-frame $+Z$ | rad |

The implementation's two shaft directions have opposite signs:

$$
\boxed{\mathbf z_e=-\mathbf u}
$$

Thus $\mathbf u$ points outward from the trocar to the flange, while the flange
$+Z$ axis points inward from the flange through the trocar toward the tip.

```mermaid
flowchart TB
    E(("Flange p_e"))
    C(("RCM p_c"))
    T(("Tip p_t"))
    E -- "lambda_e; direction z_e = -u" --> C
    C -- "insertion r; direction -u" --> T
    E -. "fixed tool length L = lambda_e + r" .-> T
```

## 3. Position-level RCM constraint

### 3.1 Collinearity

The flange, RCM, and tip must lie on one shaft line. Parameterizing that line by a
unit vector $\mathbf u$ gives

$$
\boxed{\mathbf p_e=\mathbf p_c+\lambda_e\mathbf u}
$$

and

$$
\boxed{\mathbf p_t=\mathbf p_c-r\mathbf u}.
$$

Because the rigid tool length is the flange-to-tip distance,

$$
L=\lambda_e+r,
$$

so

$$
\lambda_e=L-r.
$$

Substitution gives the flange target used by this package:

$$
\boxed{\mathbf p_{e,d}=\mathbf p_c+(L-r)\mathbf u.}
$$

The tip target follows from the rigid transform along flange $+Z$:

$$
\begin{aligned}
\mathbf p_{t,d}
  &=\mathbf p_{e,d}+L\mathbf z_{e,d} \\
  &=\mathbf p_c+(L-r)\mathbf u-L\mathbf u \\
  &=\boxed{\mathbf p_c-r\mathbf u}.
\end{aligned}
$$

This proves that changing $r$ slides the tool along the shaft without changing the
trocar intersection.

### 3.2 Equivalent implicit constraints

The same line constraint can be written as a zero cross product:

$$
(\mathbf p_c-\mathbf p_e)\times\mathbf z_e=\mathbf 0.
$$

It can also be written with the projector onto the plane perpendicular to the shaft,

$$
\mathbf P_\perp=\mathbf I-\mathbf z_e\mathbf z_e^T,
$$

as

$$
\boxed{\mathbf P_\perp(\mathbf p_c-\mathbf p_e)=\mathbf 0.}
$$

Although these expressions contain three scalar components, only two are independent.
They remove lateral motion at the port while leaving insertion along the shaft free.

## 4. Cartesian tool-tip workspace

The haptic device does not directly command spherical angles. It commands a Cartesian
tool-tip point. Spherical coordinates remain useful only to describe the feasible RCM
workspace. A shaft direction can be written as

$$
\boxed{
\mathbf u(\theta,\phi)=
\begin{bmatrix}
\sin\phi\cos\theta\\
\sin\phi\sin\theta\\
\cos\phi
\end{bmatrix}.}
$$

Its norm is one because

$$
\|\mathbf u\|^2
=\sin^2\phi(\cos^2\theta+\sin^2\theta)+\cos^2\phi
=1.
$$

The feasible tool-tip set is

$$
\boxed{
\mathcal W_{tip}=\left\{
\mathbf p_c-r\mathbf u(\theta,\phi)\;\middle|\;
r_{min}\le r\le r_{max},\ 0\le\phi\le\phi_{max}
\right\}.}
$$

The default $\phi_{max}=0.52$ rad is approximately $30^\circ$. A requested Cartesian
point outside $\mathcal W_{tip}$ is projected to a feasible point before the flange
pose is reconstructed.

At $\phi=0$, azimuth is mathematically undefined because all values of $\theta$ map to
the same vertical vector. The Cartesian shaft vector remains well defined. The code
avoids constructing orientation from a cross product with a fixed reference vector and
instead transports the measured starting orientation with a shortest-arc quaternion.

### 4.1 Recovering the clutch-time tip position

When the clutch engages, the current flange pose becomes the reference. Let

$$
\mathbf d=\mathbf p_e-\mathbf p_c,
\qquad
\lambda_e=\|\mathbf d\|,
\qquad
\mathbf u=\frac{\mathbf d}{\|\mathbf d\|}.
$$

The insertion and ideal tip position at clutch engagement are

$$
\boxed{
r_0=L-\lambda_e,
\qquad
\mathbf p_{t,0}=\mathbf p_c-r_0\mathbf u.}
$$

The geometry is rejected if the flange and RCM coincide, the quantities are non-finite,
the tool length is invalid, the starting tilt exceeds $\phi_{max}$, or the resulting
insertion lies outside its configured range.

## 5. Mapping haptic position to Cartesian tip position

### 5.1 Clutch-relative displacement

At each transition into `ACTIVE`, the node captures the current stylus position
$\mathbf p_{h,0}$ and robot state. Subsequent hand motion is relative:

$$
\Delta\mathbf p_h=\mathbf p_h-\mathbf p_{h,0}.
$$

This is the clutch invariant: releasing and re-engaging the deadman changes the hand
origin without commanding a robot jump.

### 5.2 Radial deadband and filtering

For deadband radius $d_b$, the implemented continuous radial deadband is

$$
\Delta\mathbf p_{db}=
\begin{cases}
\mathbf 0, & \|\Delta\mathbf p_h\|<d_b,\\[4pt]
\left(1-\dfrac{d_b}{\|\Delta\mathbf p_h\|}\right)\Delta\mathbf p_h,
& \text{otherwise}.
\end{cases}
$$

Unlike simply zeroing small samples, the second branch subtracts the deadband radius,
so the output does not jump by $d_b$ at the boundary. A minimum-phase first-order
low-pass filter then produces $\Delta\mathbf p_f$. The configured default deadband is
$0.4$ mm and the default cutoff is $12$ Hz; acceleration/jerk limiting after geometry
generation provides output smoothing without stacking another RCM-path filter.

The displacement is rotated from haptic coordinates into robot-base coordinates,
then scaled independently on the robot-base axes:

$$
\Delta\mathbf p_{r,s}=
\operatorname{diag}(s_x,s_y,s_z)\,{}^{r}\!\mathbf R_h\,\Delta\mathbf p_f.
$$

For the current physical device convention, the fixed rotation gives

$$
\begin{bmatrix}\Delta x_r\\\Delta y_r\\\Delta z_r\end{bmatrix}
=
\begin{bmatrix}
0&0&-1\\
-1&0&0\\
0&1&0
\end{bmatrix}
\begin{bmatrix}\Delta x_h\\\Delta y_h\\\Delta z_h\end{bmatrix}.
$$

### 5.3 Free Cartesian tip target

The position-only target before enforcing RCM limits is

$$
\boxed{\mathbf p_{t,free}=\mathbf p_{t,0}+\Delta\mathbf p_{r,s},}
$$

where `tip_position_scale_x`, `tip_position_scale_y`, and
`tip_position_scale_z` set $s_x,s_y,s_z$. Their default value $0.2$ makes
10 mm of mapped hand translation request 2 mm of tool-tip translation on that
robot-base axis. `tip_position_scale` remains a startup compatibility default
for older parameter files. No component of haptic orientation appears in this
expression.

### 5.4 Projection into the RCM cone

Define the desired inward vector

$$
\mathbf v_d=\mathbf p_c-\mathbf p_{t,free}.
$$

A feasible inward vector lies inside the solid cone about robot-base $+Z$:

$$
\mathcal K=\left\{\mathbf v:\sqrt{v_x^2+v_y^2}\le v_z\tan\phi_{max},\ v_z\ge0\right\}.
$$

Let $\rho=\sqrt{v_x^2+v_y^2}$, $z=v_z$, $\alpha=\phi_{max}$, and
$b=\rho\sin\alpha+z\cos\alpha$. The Euclidean projection onto the infinite cone is

$$
\Pi_{\mathcal K}(\mathbf v_d)=
\begin{cases}
\mathbf v_d,
&z\ge0\ \text{and}\ \rho\cos\alpha\le z\sin\alpha,\\[4pt]
\mathbf0,&b\le0,\\[4pt]
b\begin{bmatrix}
\sin\alpha\,v_x/\rho\\
\sin\alpha\,v_y/\rho\\
\cos\alpha
\end{bmatrix},&\text{otherwise}.
\end{cases}
$$

The projected vector is then radially limited to $[r_{min},r_{max}]$. If it is zero,
the clutch-time shaft direction is retained because a point exactly at the RCM cannot
define an orientation. Otherwise,

$$
r=\|\mathbf v\|,
\qquad
\mathbf u=\frac{\mathbf v}{\|\mathbf v\|},
\qquad
\mathbf p_{t,d}=\mathbf p_c-r\mathbf u.
$$

To prevent an orientation discontinuity at the cone apex, the node blends the complete
projected shaft direction from its clutch-time direction $\mathbf u_0$ over
`tip_direction_transition_depth`:

$$
\beta=\operatorname{clamp}\left(
\frac{r}{d_{transition}},0,1\right),
\qquad
\mathbf u_d=
\frac{(1-\beta)\mathbf u_0+\beta\mathbf u_{projected}}
{\|(1-\beta)\mathbf u_0+\beta\mathbf u_{projected}\|}.
$$

With the default 20 mm transition, tiny lateral commands at zero insertion cannot
request an immediate shaft tilt or azimuth change. Cartesian following becomes fully
available once the projected insertion reaches 20 mm.

```mermaid
flowchart TD
    H["Clutch-relative haptic position"]
    F["Deadband, filter, and frame rotation"]
    T["Free tip: p_t,0 + scale Delta p_r"]
    C["Project point into RCM cone"]
    I["Clamp insertion interval"]
    U["Derive r and shaft direction u"]
    P["Flange: p_e,d = p_c + (L-r)u"]
    Q["Orientation: z_e,d = -u"]
    H --> F --> T --> C --> I --> U
    U --> P
    U --> Q
```

## 6. RCM-determined orientation

Constraining position alone is insufficient: a flange located on the correct sphere
could still point the shaft away from the trocar. The required shaft alignment is

$$
\boxed{\mathbf z_{e,d}=-\mathbf u.}
$$

This fixes two orientation degrees of freedom. Rotation about $\mathbf z_{e,d}$ remains
mathematically free; tool-tip position cannot determine axial roll. The implementation
freezes that remaining degree of freedom at its clutch-time value rather than reading
stylus orientation.

Let $\mathbf q_0$ be the measured flange orientation at clutch engagement and
$\mathbf z_0=\mathbf R(\mathbf q_0)\mathbf e_z$. The implementation computes a
shortest-arc quaternion that transports the starting tool axis to the target axis:

$$
\mathbf q_a=\operatorname{FromTwoVectors}(\mathbf z_0,\mathbf z_{e,d}),
$$

and commands

$$
\boxed{\mathbf q_d=\mathbf q_a\otimes\mathbf q_0.}
$$

This parallel-transports the registered tool orientation to the RCM-required shaft
direction while preserving initial roll. Rotating the haptic stylus has no effect on
the robot in either RCM or direct Cartesian mode.

## 7. From a valid pose target to a Servo twist

The teleoperation node sends velocity commands, not pose commands. It compares the
RCM-valid pose target $(\mathbf p_d,\mathbf q_d)$ with the measured flange pose
$(\mathbf p,\mathbf q)$.

The translational error is

$$
\mathbf e_p=\mathbf p_d-\mathbf p.
$$

The shortest quaternion error is

$$
\mathbf q_e=\mathbf q_d\otimes\mathbf q^{-1}.
$$

Because $\mathbf q_e$ and $-\mathbf q_e$ encode the same rotation, the implementation
chooses the sign with nonnegative scalar part. If
$\mathbf q_e=[w,\mathbf v]^T$, its rotation-vector error is

$$
\mathbf e_R=
\begin{cases}
\mathbf 0,&\|\mathbf v\|\approx0,\\[4pt]
2\operatorname{atan2}(\|\mathbf v\|,w)\dfrac{\mathbf v}{\|\mathbf v\|},
&\text{otherwise}.
\end{cases}
$$

The nominal proportional command is

$$
\boxed{
\mathbf v_c=k_p^p\mathbf e_p,
\qquad
\boldsymbol\omega_c=k_p^R\mathbf e_R.}
$$

Linear and angular commands are low-pass filtered, norm-limited, and passed through
acceleration and jerk limiters before publication as `TwistStamped` in `fr3_link0`.
MoveIt Servo then performs differential IK and applies its collision, singularity, and
joint-limit handling.

```mermaid
sequenceDiagram
    participant H as Haptic device
    participant T as Teleop node
    participant M as MoveIt Servo
    participant F as FR3 controller
    H->>T: Pose and deadman state
    T->>T: Build RCM-valid pose target
    T->>T: Pose error to bounded twist
    T->>M: TwistStamped in robot base frame
    M->>F: Bounded joint trajectory
    F-->>T: Joint and flange feedback
    T->>T: Recompute tracking and RCM residuals
```

## 8. Differential form of the RCM constraint

The package enforces RCM by geometrically generating valid pose targets. A velocity-level
form is nevertheless useful for analysis and for comparing null-space or constrained-IK
controllers.

Let $s=\|\mathbf p_c-\mathbf p_e\|=\lambda_e$ and write the fixed trocar point as

$$
\mathbf p_c=\mathbf p_e+s\mathbf z_e.
$$

Differentiating while $\dot{\mathbf p}_c=\mathbf0$ and using
$\dot{\mathbf z}_e=\boldsymbol\omega\times\mathbf z_e$ gives

$$
\boxed{
\mathbf0=\mathbf v_e+\dot{s}\mathbf z_e
+s(\boldsymbol\omega\times\mathbf z_e).}
$$

Projection along the shaft yields the allowed insertion velocity:

$$
\dot{s}=-\mathbf z_e^T\mathbf v_e.
$$

Projection perpendicular to the shaft yields the two RCM constraints:

$$
\boxed{
\mathbf P_\perp
\left(\mathbf v_e+s(\boldsymbol\omega\times\mathbf z_e)\right)=\mathbf0.}
$$

With robot geometric Jacobians
$\mathbf v_e=\mathbf J_v(\mathbf q)\dot{\mathbf q}$ and
$\boldsymbol\omega=\mathbf J_\omega(\mathbf q)\dot{\mathbf q}$, and the skew matrix
$[\mathbf z_e]_\times\mathbf a=\mathbf z_e\times\mathbf a$, this becomes

$$
\boxed{
\mathbf P_\perp
\left(\mathbf J_v-s[\mathbf z_e]_\times\mathbf J_\omega\right)
\dot{\mathbf q}=\mathbf0.}
$$

This equation could be imposed as an equality in constrained differential IK. That is
not the mechanism currently used here: the current pipeline gives MoveIt Servo a twist
that tracks an RCM-valid pose and independently monitors the realized shaft geometry.

## 9. Registration and initialization

Registration turns a physical alignment into the fixed point $\mathbf p_c$:

1. Mark the shaft circumferentially at the configured distance $r_{reg}=80$ mm from
   the distal tool tip.
2. Before launching ROS 2 control, manually guide and insert the tool until the band
   center coincides with the physical trocar plane, then release manual control.
3. The node reads both the flange and explicit tool-tip transforms.
4. It measures $L=\|\mathbf p_t-\mathbf p_e\|$ and reconstructs the trocar as

   $$\boxed{\mathbf p_c=\mathbf p_t-r_{reg}\mathbf z_e.}$$

5. It verifies that the flange-to-tip vector agrees with flange local $+Z$ within
   $1^\circ$.
6. Simulation captures automatically after the stationary interval. Physical hardware
   remains in `REGISTRATION` until Button 2 or the registration service confirms capture.
7. On entry to `ACTIVE`, it requires the current tool axis to agree with the expected
   RCM direction within $5^\circ$, requires $r$ to be within bounds, and captures the
   clutch-relative initial state.

At perfect inserted-tool registration,

$$
\mathbf p_t=\mathbf p_c-r_{reg}\mathbf u,
\qquad
\mathbf p_e=\mathbf p_c+(L-r_{reg})\mathbf u.
$$

The 80 mm starting depth is a conservative compromise for the current 250 mm shaft:
170 mm remains outside the trocar, the 20 mm apex-direction transition is already
complete, and the $30^\circ$ cone permits a lateral radius
$r_{reg}\sin30^\circ=40$ mm around the shaft axis.

```mermaid
stateDiagram-v2
    [*] --> REGISTRATION: Tool already inserted to marker
    REGISTRATION --> CLUTCHED: Automatic simulation capture
    REGISTRATION --> CLUTCHED: Confirmed physical capture
    CLUTCHED --> ACTIVE: Deadman pressed and preflight passes
    ACTIVE --> CLUTCHED: Deadman released
    ACTIVE --> SAFETY_HALT: Invalid or stale state
    CLUTCHED --> SAFETY_HALT: Safety anomaly
```

## 10. Measuring physical RCM error

The most useful runtime residual is the shortest distance from the registered RCM point
to the **measured** shaft line. Let the measured shaft line be

$$
\ell(\alpha)=\mathbf p_e+\alpha\hat{\mathbf a},
$$

where $\hat{\mathbf a}$ is the normalized measured flange $+Z$ axis. The closest point
on the line is

$$
\mathbf p_{closest}
=\mathbf p_e+
\left((\mathbf p_c-\mathbf p_e)^T\hat{\mathbf a}\right)\hat{\mathbf a}.
$$

The residual is

$$
\boxed{
e_{rcm}
=\|\mathbf p_c-\mathbf p_{closest}\|
=\left\|
(\mathbf I-\hat{\mathbf a}\hat{\mathbf a}^T)
(\mathbf p_c-\mathbf p_e)
\right\|.}
$$

Equivalently,

$$
e_{rcm}=\| (\mathbf p_c-\mathbf p_e)\times\hat{\mathbf a}\|.
$$

The sign of the shaft axis does not affect this distance. The node publishes the value
in metres on `/phantom_panda_teleop_node/rcm_error`. With the current default
`rcm_warning_error = 0.002`, it warns and changes the RViz indication above $2$ mm.

> [!WARNING]
> In the current implementation, crossing `rcm_warning_error` produces a throttled
> warning and red visualization; it does **not** itself transition to `SAFETY_HALT`.
> Treat it as monitoring, not as a hard physical interlock. A production safety policy
> should define persistence, hysteresis, and a controlled stop threshold using measured
> hardware behavior.

## 11. Degrees of freedom

A free rigid-body tool pose has six degrees of freedom. Enforcing shaft passage through
a fixed point removes two lateral degrees of freedom:

| Motion | Allowed under RCM? | Coordinate |
|---|---:|---|
| Pivot in first direction | Yes | $\theta$ |
| Pivot in second direction | Yes | $\phi$ |
| Insert/retract along shaft | Yes | $r$ |
| Roll about shaft | Yes | $\psi$ |
| Translate shaft laterally at trocar | No | two constrained directions |

The geometric RCM task has four independent degrees of freedom, but this position-only
teleoperation architecture commands three: Cartesian tip position determines
$(\theta,\phi,r)$, while roll $\psi$ is held at its clutch-time value. The FR3's seven
joints still provide kinematic redundancy, which MoveIt Servo can use while respecting
joint, collision, and singularity limits.

## 12. Numerical example

Take

$$
\mathbf p_c=
\begin{bmatrix}0.400&0.000&0.200\end{bmatrix}^T\text{ m},
\quad L=0.250\text{ m},
$$

with $\theta=30^\circ$, $\phi=20^\circ$, and $r=0.080$ m. Then

$$
\mathbf u\approx
\begin{bmatrix}0.2962&0.1710&0.9397\end{bmatrix}^T,
\qquad
\lambda_e=L-r=0.170\text{ m}.
$$

The flange target is

$$
\mathbf p_{e,d}
=\mathbf p_c+0.170\mathbf u
\approx
\begin{bmatrix}0.4504&0.0291&0.3597\end{bmatrix}^T\text{ m}.
$$

The desired flange axis is $\mathbf z_{e,d}=-\mathbf u$, and the tip is

$$
\mathbf p_{t,d}
=\mathbf p_{e,d}+0.250\mathbf z_{e,d}
\approx
\begin{bmatrix}0.3763&-0.0137&0.1248\end{bmatrix}^T\text{ m}.
$$

Also,

$$
\mathbf p_{t,d}=\mathbf p_c-0.080\mathbf u,
$$

so the tip is exactly $80$ mm inside the trocar along the shaft, while the shaft line
continues to intersect $\mathbf p_c$.

## 13. Invariants and verification checklist

For every commanded RCM state, numerical tests should verify:

$$
\|\mathbf u\|=1,
$$

$$
\|\mathbf p_{e,d}-\mathbf p_c\|=L-r,
$$

$$
\mathbf z_{e,d}=-\mathbf u,
$$

$$
\mathbf p_{t,d}=\mathbf p_{e,d}+L\mathbf z_{e,d}
=\mathbf p_c-r\mathbf u,
$$

and

$$
e_{rcm}(\mathbf p_{e,d},\mathbf z_{e,d})\approx0
$$

to floating-point tolerance. The package unit tests cover feasible Cartesian targets,
cone projection, the zero-insertion fallback direction, insertion clamping, geometric
reconstruction, and point-to-line lateral distance. System-level validation should
additionally test clutch continuity, the near-apex direction transition, Cartesian axis
correspondence, quaternion continuity, stale-data handling, bounded twist dynamics, and
measured RCM error under realistic controller latency.

## 14. Safety interpretation

The RCM formulation is a kinematic constraint, not a force guarantee. Safe operation
also depends on:

- accurate registration of the physical trocar center and tool-tip transform;
- a rigid, correctly measured shaft aligned with flange $+Z$;
- low-latency transforms and robot feedback;
- conservative tilt, insertion, velocity, acceleration, and jerk limits;
- MoveIt Servo collision, joint-limit, and singularity safeguards;
- immediate zero-velocity behavior when the deadman is released or data becomes invalid;
- monitoring the measured line residual rather than trusting only the desired pose; and
- stopping before lateral port loads can approach the competition's 20 mm box-displacement
  failure limit.

The central geometric invariant is concise:

$$
\boxed{
\mathbf p_{e,d}=\mathbf p_c+(L-r)\mathbf u,
\qquad
\mathbf z_{e,d}=-\mathbf u.}
$$

Together, these equations make the desired rigid shaft pass through the registered RCM
for every feasible Cartesian tip target while preserving the clutch-time axial roll.

## 15. Relevant implementation files

- `src/phantom_panda_teleop/include/phantom_panda_teleop/rcm_geometry.hpp` — Cartesian
  tip projection, RCM reconstruction, legacy spherical conversion, and point-to-line
  residual functions.
- `src/phantom_panda_teleop/src/phantom_panda_teleop_node.cpp` — registration, clutch
  mapping, position-only Cartesian tip control, orientation transport, twist control,
  and runtime monitoring.
- `src/phantom_panda_teleop/config/teleop_params.yaml` — current geometry, mapping,
  filtering, and safety parameters.
- `src/phantom_panda_teleop/test/test_rcm_geometry.cpp` — core geometric unit tests.
