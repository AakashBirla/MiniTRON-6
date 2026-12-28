"""Write the engineering chapter with direct links and values from the current solve."""
from model import *

def table(head,rows):
    line=lambda row:'| '+' | '.join(str(x) for x in row)+' |'
    return '\n'.join([line(head.split('|')),line(['---']*len(head.split('|'))),*map(line,rows)])

def vec(z,n=2):
    return ', '.join(f'{t:.{n}f}' for t in z)

def write(d,L,f):
    M=d['mass']
    S=d['stat']['stand']
    Q=d['stat']['crouch']
    W=d['structure']
    F=M*g/2
    C=motor['continuous_A']
    H=motor['peak_A']
    K=drive['knee']
    U=drive['wheel']
    kt=motor['kt']
    jm=motor['inertia']
    c=d['effort_c']
    Uc=c['wheel']-U['friction']
    qlim=d['hold_limits'][str(C)]
    deficit=Q['torque'][1]+K['friction']-c['knee']
    hspeed=d['max_sweep_velocity']
    beta=D['poses']['stand'][0]
    xarm=A*sin(beta)
    approximate=F*xarm
    hipsum=sum(L['left_'+link]['mass'] for link in names)
    blocks=[]
    def add(t):
        blocks.append(t.strip())
    add(f"""
# MiniTRON-6 engineering report

## What the hardware can support

The A0 design has two serial legs, each with an independently driven hip, knee and wheel. The six BLDC motors share one candidate frame size. No arm, camera axis, hip roll or hidden seventh actuator is assumed. Treat this as a tethered balance prototype. Static load support looks plausible in a narrow region. Powered jumps, flips and autonomous recovery are outside this hardware release.

| Decision | Calculated result | Consequence |
|---|---|---|
| Mass and nominal envelope | {M:.3f} kg, {vec(S['bounds_mm'],1)} mm in X, Y, Z | Taller and wider than a simple scale copy |
| Untrimmed balance | COM lies {abs(S['com'][0])*1000:.1f} mm {'behind' if S['com'][0]<0 else 'ahead of'} the axle line | Start near {np.degrees(S['trim']):+.2f}° pitch for static alignment |
| Loaded knee | {S['torque'][1]:.3f} Nm standing, {Q['torque'][1]:.3f} Nm in deep crouch | Provisional continuous limit {c['knee']:.3f} Nm before friction |
| Rolling | {d['vlim']:.2f} m/s governed | Initial encoder latency and phase error constrain speed |
| Launch | {hspeed:.3f} m/s maximum sampled COM speed on the symmetric path | A 50 mm ballistic rise needs 0.990 m/s |
| Critical modification | 6 mm aluminium hip, thigh and shank plates | The long lateral lever made the ABS thigh plate too flexible |

**Evidence labels.** Vendor specifications refer to a published product or seller sheet. Model values come from public simulation descriptions or the supplied reference files. Calculations use this revision of design.json and the CAD mass ledger. Estimates include electrical and thermal constants, load paths and print allowables. The finite-element results are numerical experiments on individual plates. No hardware performance or learned policy is represented by these numbers.

**Workshop note.** Pehle ek actuator ko jig par test karo. Encoder zero, phase current, belt slip aur temperature record karo. Sirf motor ka KV dekhkar jump decide nahi hota.

## Reference geometry and mechanism evidence

[LimX TRON 1](https://www.limxdynamics.com/en/products/tron1) has interchangeable foot options. The [published specifications](https://www.limxdynamics.com/en/products/tron1/spec) give a maximum 845 mm envelope height, up to 20 kg and 3 m/s in wheeled mode. The [older manual](https://support.limxdynamics.com/file/TRON-1-User-manual-V1.0.pdf) and newer table differ on drive and battery data. Their ratings do not size this machine.

The supplied TRON1 reference archive contains the WF_TRON1A model, joint tables and assembled visual geometry. Its zero-pose assembly measures 926.1 mm high and 391 mm wide, while its modeled mass is 22.273 kg. The nominal upper and lower sagittal lengths are each sqrt(150² + 259.81²) = 300 mm. Knee centres sit behind the hips. The model has a hip roll axis on each side in addition to the three locomotion axes kept here. The [official model repository](https://github.com/limxdynamics/tron1-robot-description) and [stack overview](https://github.com/limxdynamics/limxdynamics/blob/main/doc/quickstart.md) describe the separation of description, simulation and deployment.

| Relative dimension | WF model, zero pose | Half scale | MiniTRON standing |
|---|---|---|---|
| Overall height, mm | 926.1 | 463.1 | {S['bounds_mm'][2]:.1f} |
| Width, mm | 391 | 195.5 | {S['bounds_mm'][1]:.1f} |
| Hip axis to roof, mm | 276.7 | 138.4 | {G['top']*1000:.1f} |
| Projected upper link, mm | 300 | 150 | {A*1000:.1f} |
| Knee setback, mm | 150 | 75 | {xarm*1000:.1f} |
| Collision wheel diameter, mm | 254 | 127 | {r*2000:.1f} |
| Tyre track, mm | 311.14 | 155.6 | {G['wheel_y']*2000:.1f} |
| Wheel diameter / height | 0.274 | 0.274 | {2*r*1000/S['bounds_mm'][2]:.3f} |

The paired links, low axle, chamfered torso, top rails, front slit, rear vents and high-contrast covers carry the visual reference. The wide drive stack, shallower standing bend, opposite-panel widths and smaller relative wheel are substantial departures. Half-scale tyre spacing would cut through the motor modules. Matching the 30° reference bend would increase the simple standing knee moment from {approximate:.2f} to {F*A*.5:.2f} Nm. The extra 43 mm or so over the initial 450 mm target keeps the two belt spans and actuator envelope clear. Adopting the 30° bend would reduce height to {(G['top']+r+(A+B)*cos(pi/6))*1000:.1f} mm at greater load.

**Beni by Mondo Robotics** is the maker's spelling. The [product page](https://www.mondorobotics.com/en-gb/pages/beni-camera-robot) describes 24.9 km/h and controlled obstacle jumping. [Open-Beni](https://github.com/Mondo-Robotics/open-beni) exposes four leg commands, two wheel commands and a separate head-yaw action in its [robot configuration](https://github.com/Mondo-Robotics/open-beni/blob/main/python/beni_rl/beni_robot.py). Its 1.375, 3.6 and 0.6 Nm software caps belong to that simulation. The [actuator code](https://github.com/Mondo-Robotics/open-beni/blob/main/python/beni_rl/actuator.py) adds a nonlinear knee spring before the final clamp. The supplied Beni notes report 70 and 75 mm projected links, a 38 mm model wheel radius and about 1.677 kg in the model. The design takes the six locomotion axes, compact reduction and differential steering idea. It omits head motion and the uncharacterized spring. No retail reduction, winding, drive current or controller bandwidth has been inferred.

Video evidence is qualitative. The [LimX terrain demonstration](https://www.youtube.com/watch?v=kkkHy5dqPDI), [Mondo introduction](https://www.youtube.com/watch?v=rBETwu7ssVw) and [teardown listing](https://www.youtube.com/watch?v=p3SAWH4o9yc) identify relevant demonstrations. Video listings and the supplied teardown summary were available, with no frame-calibrated measurements. [Ascento](https://arxiv.org/abs/2005.11435) is comparative evidence for designing wheel-leg mechanisms around jumping. [BENI Parkour](https://arxiv.org/abs/2612.19655) treats obstacle selection with simulated depth and learned skills. [Force-guided recovery research](https://arxiv.org/abs/2606.14270) motivates separate recovery metrics. None establishes the capability of a smaller printed structure.
""")
    add(f"""
## Architecture trade study

Hold the motor, wheel radius and number of controlled axes fixed. At nominal stance a point-mass load demands {approximate:.3f} Nm knee moment per leg. These comparisons use that simple load before refined link weights. Costs use hardware counts and fabrication steps as proxies. No quotes for discarded mechanisms are implied.

| Layout per leg | Approximate static demand | Cost and moving mass | Service, impact and simulation |
|---|---|---|---|
| Serial hip, knee and wheel | Hip near zero for axial load, knee {approximate:.2f} Nm | Two leg motors, one wheel drive, two reduction stages per leg axis | Accessible belts, tree dynamics, distal motor mass penalizes landing |
| Parallel absolute-angle drives | Two equal opposing moments about {approximate:.2f} Nm at symmetric posture | Move one 92 g motor to body, add torque transfer, bearings and longer path | Less swing inertia, more coupled calibration, body interference |
| Five-bar endpoint | Symmetric 1:1 virtual lever example {approximate:.2f} Nm per actuator | At least two added links and three additional pivots versus two serial bars | Additional branch singularities, better potential force sharing, difficult preload control |
| Four-bar knee transmission | At 1.5 torque gain, {approximate/1.5:.2f} Nm input and 1.5 times input travel | Add two bars and pin joints, retain independent hip | Gain varies with pose, impact can overload pins, closure required |
| Body-mounted remote belt | Ideally {approximate:.2f} Nm at output, {approximate/.9:.2f} Nm before added 90% stage | One extra belt and two pulleys per remote axis | Backdrivable with flex and tension drift, backlash must be measured under load |
| Coaxial shafts | Same absolute-angle demand as parallel arrangement | Two concentric outputs need bearing fits and metal hubs | Compact frontal view, wider nests, difficult repairs, coupled friction |

The parallel estimate uses independent absolute angles a = hip and b = hip + knee. Virtual work gives actuator moments T_a = T_hip − T_knee and T_b = T_knee. Five-bar values are illustrative for a coaxial rhombus with equal projected links. A different pivot spacing needs its own closure Jacobian. Moving a distal 92 g motor inward by a full {A*1000:.0f} mm radius would save at most {motor['mass']*A*A:.5f} kg m² about the hip. The actual thigh motor sits closer to the hip, so this is an upper bound. Extra pivots and motion coupling increase model error from belt compliance, printed fit and friction.

| Transmission | Rated-current screen | Reflected rotor inertia | Assessment |
|---|---|---|---|
| Direct drive | {C*kt:.3f} Nm | {jm:.6f} kg m² | Simple, too little leg torque |
| 6:1 quasi-direct drive | {6*.87*C*kt:.3f} Nm | {36*jm:.6f} kg m² | Low backlash potential, little load reserve |
| 9:1 planetary | {9*.83*C*kt:.3f} Nm | {81*jm:.6f} kg m² | Compact, metal teeth, concentric ring and carrier need sourced precision parts |
| 16:1 timing belts | {c['knee']:.3f} Nm | {jm*K['ratio']**2:.6f} kg m² | More space and inertia, modular mounting, belt compliance softens shocks |

Ratios.csv data are in torque_calculations/ratio_sweep.csv. The selected 16:1 offers two identical 4:1 stages and adequate static margin in the preferred posture. A 25:1 alternative has {(25/16)**2:.2f} times the reflected inertia and {16/25:.2f} times the governed speed. It makes jumping harder. The selected transmission is a belt reduction. No planetary sun, ring or carrier is used. The serial mechanism allows an exact rigid open chain with six actions. Belts, flex and lost motion still need identification.

## Kinematics and mass verification

Use X forward, Y left and Z up. With nominally vertical zero links, positive rotation about Y puts the first link behind its joint. Define h as hip pitch and k as relative knee pitch. Angles in the model are radians.

- x = −A sin(h) − B sin(h+k), z = −A cos(h) − B cos(h+k). Add the signed lateral offsets from design.json.
- Inverse solution uses c = (x²+z²−A²−B²)/(2AB). Reject values outside ±1 before numerical clamping. Select k = −acos(c), then h = atan2(−x,−z) − atan2(B sin k,A+B cos k). Check limits and collision exclusions.
- Jacobian row X is [z, −B cos(h+k)]. Row Z is [−x, B sin(h+k)]. Determinant magnitude is AB times abs(sin k). Straight and fully folded poses are singular.
- Hip range {vec(D['limits']['hip'])}, knee {vec(D['limits']['knee'])}, wheels continuous. Over 1,295 samples, x runs from {d['work_min'][2]*1000:.1f} to {d['work_max'][2]*1000:.1f} mm and z from {d['work_min'][3]*1000:.1f} to {d['work_max'][3]*1000:.1f} mm. The largest sampled Jacobian condition number is {d['work_max'][4]:.1f}. This rectangle is kinematic only. Avoid the extension edge and inspect the collision report before commanding any pose.

{table('Pose|Hip and knee, rad|Envelope XYZ, mm|Hip z, mm|COM XYZ, mm|Pitch trim',[
[p,vec(D['poses'][p][:2]),vec(v['bounds_mm'],1),f"{v['hip_z']*1000:.1f}",vec(v['com']*1000,1),f"{np.degrees(v['trim']):+.2f}°"] for p,v in d['stat'].items()])}

Dimensions and COM use level CAD with tyre bottoms on Z = 0 and axle line at X = 0. One leg carries {hipsum:.3f} kg of moving links. The torso carries {L['base_link']['mass']:.3f} kg or {100*L['base_link']['mass']/M:.1f}% of the total. Nominal left and right vertical reactions are {vec(S['grf'])} N.

{table('Rigid body|kg|Local COM in mm|Ixx, Iyy, Izz in kg m²',[
[key,f"{v['mass']:.4f}",vec(1000*np.array(v['com']),2),vec(np.diag(v['inertia']),7)] for key,v in L.items()])}

For {d['parts']} CAD occurrences, the generator computes volume and inertia from solids, assigning either a measured-class component mass estimate or a material density. Purchased internals use uniform mass over their envelopes. The calculation re-sums component masses and parallel-axis terms. Each tensor at the body COM contributes R I Rᵀ + m[(d·d)1 − d dᵀ] to the system tensor. Whole-body pitch inertia at stand is {S['inertia'][1,1]:.6f} kg m². All six independent entries per link are in the workbook and mass_properties/links.json. Full system tensors at the three poses are in results.json. These quantities need weighing and a pendulum check before transfer.

## Force balance and motion

Static pitch trim equals atan2(−x_COM, z_COM − wheel radius). The vertical load split follows lateral COM. For each joint the applied motor moment cancels the ground force moment and gravity of every distal link. A nearly zero hip lever in the symmetric geometry can still require torque from those off-centre masses.

{table('Trimmed pose|Hip Nm|Knee Nm|Knee A incl. friction|Jacobian condition',[
[p,f"{v['torque'][0]:.3f}",f"{v['torque'][1]:.3f}",f"{v['current'][1]:.2f}",f"{v['cond']:.2f}"] for p,v in d['stat'].items()])}

The sampled symmetric sweep stays inside the {C} A current screen to hip angle {qlim[0]:.3f} rad and hip height {qlim[3]*1000:.1f} mm. Reserve margin before this endpoint. At the full crouch, the deficit against the continuous limit including friction is {deficit:.3f} Nm. A counterbalance spring would need at least that much assistance there plus an engineering margin. Zero it away from the standing region. Adding one changes the torque law and requires a revised model.

With 1 m/s² forward acceleration, a translated rigid posture requires approximately {vec(d['dyn_roll'][0][2:],3)} Nm at left hip, knee and wheel. This screen includes distal mass acceleration and wheel angular acceleration. Actual balance needs pitch adjustment, approximately atan(1/g) = {np.degrees(np.arctan(1/g)):.1f}° forward for a quasi-steady accelerating mass. The steady force cannot simply be applied at a fixed pitch forever.

At 1 m/s, wheel speed is {1/r:.2f} rad/s or {30/(pi*r):.0f} rpm, requiring {30*U['ratio']/(pi*r):.0f} motor rpm. Combined tyre force cannot exceed μmg = {d['traction']:.1f} N in the nominal dry model. At zero speed the sustained drive force after Coulomb friction is {2*Uc/r:.1f} N. Including wheel inertia and reflected rotor inertia gives {d['meff']:.3f} kg effective rolling mass. With rolling resistance estimated as 0.03 mg, drive-only acceleration ceilings are {d['acceleration_cont']:.2f} m/s² continuous and {d['acceleration_peak']:.2f} m/s² transient. Body pitch, available leg torque, slip and latency will reduce both.

Differential steering uses wheel speeds (v ± yaw_rate × half_track)/r. Combining 1 m/s with 1 rad/s asks for {vec(d['turn_w'])} rad/s and exceeds the outer-wheel cap. Scale both commands by {U['speed']/max(d['turn_w']):.3f} or less. The side-tip approximation g times half-track / COM height is {d['tip_accel']:.2f} m/s² on level ground. A single supporting wheel would have a gravity roll moment near {M*g*G['wheel_y']:.2f} Nm with no active lateral axis.
""")
