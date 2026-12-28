"""Kinematics, linkage, spring, gears and the calculation workbook."""
import json, math
import numpy as np, openpyxl, pytest
from common import ROOT, cfg, G, GB, fk, pins, Ry
import model as m, sizing
RNG = np.random.default_rng(0); L = cfg['limits']


def poses(n=200):
    out = []
    while len(out) < n:
        h, k = RNG.uniform(*L['hip']), RNG.uniform(*L['knee'])
        if L['shin'][0] <= h+k <= L['shin'][1]: out.append((h, k))
    return out


def test_ik_inverts_fk():
    for h, k in poses(): assert np.allclose(m.leg_ik(*m.leg_fk(h, k)), (h, k), atol=1e-9)


def test_jacobian_matches_differences():
    e = 1e-6
    for h, k in poses(50):
        n = np.c_[(m.leg_fk(h+e, k)-m.leg_fk(h-e, k))/2/e, (m.leg_fk(h, k+e)-m.leg_fk(h, k-e))/2/e]; assert np.allclose(m.jac(h, k), n, atol=1e-8)


def test_no_singularity_inside_limits():
    assert min(abs(np.linalg.det(m.jac(h, k))) for h, k in poses(500)) > .004


def test_robot_is_left_right_symmetric():
    F = fk([.4, -1., .3])
    for l in ('thigh', 'shank', 'wheel'): assert np.allclose(F['left_'+l][1]*[1, -1, 1], F['right_'+l][1]) and np.allclose(F['left_'+l][0], F['right_'+l][0])


def test_rods_keep_their_length():
    """Both rods must stay exactly one centre distance long: that is what makes the linkage a parallelogram."""
    lever, drive = pins(); xk = np.array([G['knee_motor_x'], 0, 0])
    for h, k in poses(50):
        S = Ry(h+k); knee = Ry(h)@[0, 0, -G['thigh']]
        assert np.linalg.norm((xk+S@drive)-S@drive) == pytest.approx(G['knee_motor_x']); assert np.linalg.norm((knee+S@lever)-S@lever) == pytest.approx(G['thigh'])


def test_rod_never_near_dead_centre():
    """Angle between crank and rod stays above 25 deg over the whole range, so the linkage cannot lock or flip."""
    lever, drive = pins(); worst = 180.
    for h, k in poses(800):
        S = Ry(h+k)
        for pin, rod in ((S@drive, np.array([1., 0, 0])), (S@lever, Ry(h)@[0, 0, -1.])): worst = min(worst, math.degrees(math.asin(min(1, np.linalg.norm(np.cross(pin/np.linalg.norm(pin), rod))))))
    assert worst > 25


def test_spring_work_equals_torque_integral():
    """Energy stored between two knee angles, once as force over length and once as torque over angle."""
    K = np.linspace(.35, 2.1, 4000); L_ = np.array([m.spring_len(x) for x in K]); F = np.array([m.spring_force(x) for x in K]); T = np.array([m.spring_torque(x) for x in K])
    assert np.trapezoid(F, L_) == pytest.approx(np.trapezoid(T, K), rel=1e-4) and T.min() > 0


def test_planetary_can_be_assembled():
    s, p, r, n = GB['sun'], GB['planet'], GB['ring'], GB['planets']
    assert r == s+2*p and (s+r) % n == 0 and 1+r/s == cfg['drive']['hip']['ratio']
    assert (s+p)*GB['module_mm']*math.sin(math.pi/n) > GB['module_mm']*(p+2*GB['planet_addendum'])


def test_gear_contact_ratio_and_strength():
    g = sizing.planetary(GB['sun'], GB['planet'], GB['module_mm'], GB['face_mm'], GB['planets'], 15., backlash=GB['backlash_mm'], tip=GB['planet_addendum'])
    assert g['contact_ratio_sun'] > 1.2 and g['contact_ratio_ring'] > 1.2 and g['planet_MPa'] < 33/3


def test_current_and_torque_are_inverse():
    for i in (1, 4, 10, 15): assert m.current('hip', m.torque('hip', i)) == pytest.approx(i, rel=2e-3)


def test_design_effort_matches_motor_model():
    for a in ('hip', 'knee', 'wheel'): assert cfg['drive'][a]['effort'] == pytest.approx(m.torque(a, cfg['drive'][a]['peak_A']), rel=2e-3)


def test_standing_is_inside_the_continuous_rating():
    s = m.static(cfg['poses']['stand']); assert max(s['i_A'], s['i_B']) < cfg['motor']['continuous_A']


def test_calculation_workbook_matches_model():
    rows = json.loads((ROOT/'engineering/torque_calculations/workbook_map.json').read_text())['row']; ws = openpyxl.load_workbook(ROOT/'engineering/MiniTRON_calculations.xlsx', data_only=True)['Statics']
    for c, n in zip('BCD', ('stand', 'crouch', 'extend')):
        s = m.static(cfg['poses'][n])
        for key, want in (('Th', s['hip']), ('Tk', s['knee']), ('Ts', s['spring']), ('TA', s['motor_A']), ('TB', s['motor_B']), ('iA', s['i_A']), ('iB', s['i_B'])): assert ws[f'{c}{rows[key]}'].value == pytest.approx(want, abs=3e-3)


def test_results_are_current():
    r = json.loads((ROOT/'engineering/results.json').read_text()); assert r['revision'] == cfg['revision'] and r['mass_kg'] == pytest.approx(m.MASS, abs=1e-6)
