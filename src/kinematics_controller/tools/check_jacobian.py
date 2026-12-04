#!/usr/bin/env python3
"""
Verificacion del modelo cinematico del manipulador movil (sin simulacion).

  1. sympy  vs numpy : cinematica directa y J_ext coinciden (dos implementaciones independientes:
                       sympy deriva la posicion, numpy usa productos cruz).
  2. numpy  vs diferencias finitas : J_ext @ u = movimiento real del efector al aplicar u
                       durante un dt muy pequeno (incluye la base: ruedas -> chasis -> P).
  3. numpy  vs KDL (URDF) : cinematica directa y jacobiano de columna + brazo coinciden con el
                       robot descrito en la URDF (medidas del montaje, giro de 180 grados, tool0).

Uso (con ROS cargado, para xacro):  python3 check_jacobian.py [N]
"""
import os
import subprocess
import sys
import numpy as np

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
from kinematics_controller import mobile_manipulator_model as mm  # noqa: E402
import derive_jacobian as dj  # noqa: E402

TOL = 1e-6
rng = np.random.default_rng(1)


def random_state(p):
    th_c, th_p = rng.uniform(-np.pi, np.pi, 2)
    x_P, y_P = rng.uniform(-5, 5, 2)
    d = rng.uniform(p['mount']['d_min'], p['mount']['d_max'])
    q = rng.uniform(-np.pi, np.pi, 6)
    return th_c, x_P, y_P, th_p, d, q


def vee_log(Rm):
    """Vector de rotacion (eje*angulo) de una matriz de rotacion pequena."""
    c = np.clip((np.trace(Rm) - 1) / 2, -1, 1)
    ang = np.arccos(c)
    w = np.array([Rm[2, 1] - Rm[1, 2], Rm[0, 2] - Rm[2, 0], Rm[1, 0] - Rm[0, 1]]) / 2
    return w if ang < 1e-12 else w * ang / np.sin(ang)


def report(name, err):
    ok = err < TOL
    print(f"  {'OK   ' if ok else 'FALLA'} {name:58s} error max {err:.2e}")
    return ok


def check_sympy(p, N):
    print('1) sympy vs numpy')
    s = dj.build()
    J_sym = dj.lambdify_J_ext(s, p)
    fk_sym = dj.lambdify_fk(s, p)
    e_fk = e_J = 0.0
    worst_col = np.zeros(10)
    for _ in range(N):
        th_c, x_P, y_P, th_p, d, q = random_state(p)
        e_fk = max(e_fk, np.abs(np.array(fk_sym(x_P, y_P, th_p, d, *q), float) - mm.fk(p, x_P, y_P, th_p, d, q)).max())
        D = np.abs(np.array(J_sym(th_c, x_P, y_P, th_p, d, *q), float) - mm.jacobian_ext(p, th_c, x_P, y_P, th_p, d, q))
        worst_col = np.maximum(worst_col, D.max(axis=0))
        e_J = max(e_J, D.max())
    ok = report('cinematica directa T_WE', e_fk)
    ok &= report('J_ext (6x10)', e_J)
    if not ok:
        print('     error por columna:', np.array2string(worst_col, precision=1))
    return ok


def step_base(p, x_C, y_C, th_c, phi, u, dt):
    """Integra la base un dt (punto medio) desde las velocidades de las ruedas y la torreta."""
    R, d2 = p['base']['R'], p['base']['d2']
    v = R * (u[0] + u[1]) / 2
    w = R * (u[1] - u[0]) / d2
    th_m = th_c + w * dt / 2
    return x_C + v * dt * np.cos(th_m), y_C + v * dt * np.sin(th_m), th_c + w * dt, phi + u[2] * dt


def pose_from(p, x_C, y_C, th_c, phi, d, q):
    x_P, y_P = mm.p_from_chassis(p, x_C, y_C, th_c)
    return mm.fk(p, x_P, y_P, th_c + phi, d, q)


def check_fd(p, N):
    print('2) numpy vs diferencias finitas (aplicando u durante +-dt)')
    dt = 1e-6
    e = 0.0
    worst_col = np.zeros(10)
    for _ in range(N):
        th_c, x_P, y_P, th_p, d, q = random_state(p)
        d = np.clip(d, 1e-3, p['mount']['d_max'] - 1e-3)
        x_C, y_C = x_P - p['base']['d1'] * np.cos(th_c), y_P - p['base']['d1'] * np.sin(th_c)
        phi = th_p - th_c
        J = mm.jacobian_ext(p, th_c, x_P, y_P, th_p, d, q)
        for k in range(10):                     # una entrada cada vez -> error por columna
            u = np.zeros(10)
            u[k] = 1.0
            poses = []
            for sgn in (+1, -1):
                xc, yc, tc, ph = step_base(p, x_C, y_C, th_c, phi, u, sgn * dt)
                poses.append(pose_from(p, xc, yc, tc, ph, d + sgn * dt * u[3], q + sgn * dt * u[4:]))
            Tp, Tm = poses
            twist = np.r_[(Tp[:3, 3] - Tm[:3, 3]) / (2 * dt), vee_log(Tp[:3, :3] @ Tm[:3, :3].T) / (2 * dt)]
            err = np.abs(twist - J[:, k]).max()
            worst_col[k] = max(worst_col[k], err)
            e = max(e, err)
    ok = report('J_ext @ u = twist real del efector', e)
    if not ok:
        print('     error por columna:', np.array2string(worst_col, precision=1))
    return ok


def kdl_chain(urdf_xml, root, tip):
    """Cadena KDL root->tip construida a mano desde la URDF (no hay kdl_parser_py)."""
    import xml.etree.ElementTree as ET
    import PyKDL as kdl
    joints = {j.find('child').get('link'): j for j in ET.fromstring(urdf_xml).findall('joint')}
    path, link = [], tip
    while link != root:
        j = joints[link]
        path.append(j)
        link = j.find('parent').get('link')
    chain, names = kdl.Chain(), []
    for j in reversed(path):
        o = j.find('origin')
        xyz = [float(v) for v in (o.get('xyz', '0 0 0') if o is not None else '0 0 0').split()]
        rpy = [float(v) for v in (o.get('rpy', '0 0 0') if o is not None else '0 0 0').split()]
        chain.addSegment(kdl.Segment(j.get('name') + '_origin', kdl.Joint(kdl.Joint.Fixed),
                                     kdl.Frame(kdl.Rotation.RPY(*rpy), kdl.Vector(*xyz))))
        t = j.get('type')
        if t in ('revolute', 'continuous', 'prismatic'):
            axis = [float(v) for v in j.find('axis').get('xyz').split()]
            assert axis == [0, 0, 1], j.get('name')
            jt = kdl.Joint(j.get('name'), kdl.Joint.TransZ if t == 'prismatic' else kdl.Joint.RotZ)
            chain.addSegment(kdl.Segment(j.get('name'), jt, kdl.Frame.Identity()))
            names.append(j.get('name'))
    return chain, names


def check_kdl(p, N):
    print('3) numpy vs KDL (URDF real, top_base_link -> ur10_tool0)')
    import PyKDL as kdl
    xacro_file = subprocess.check_output(['ros2', 'pkg', 'prefix', 'mob_rob_arm_description'], text=True).strip()
    xacro_file = os.path.join(xacro_file, 'share', 'mob_rob_arm_description', 'urdf', 'mob_rob_arm.urdf.xacro')
    urdf = subprocess.check_output(['xacro', xacro_file, 'use_arm:=true'], text=True)
    chain, names = kdl_chain(urdf, 'top_base_link', p['ee_frame'])
    assert names == [p['column_joint']] + p['arm_joints'], names
    fk_s, jac_s = kdl.ChainFkSolverPos_recursive(chain), kdl.ChainJntToJacSolver(chain)
    h = p['base']['h_T']
    e_fk = e_J = 0.0
    for _ in range(N):
        _, _, _, _, d, q = random_state(p)
        qk = kdl.JntArray(7)
        for i, v in enumerate([d, *q]):
            qk[i] = v
        F, Jk = kdl.Frame(), kdl.Jacobian(7)
        fk_s.JntToCart(qk, F)
        jac_s.JntToJac(qk, Jk)
        T_kdl = np.eye(4)
        T_kdl[:3, :3] = [[F.M[r, c] for c in range(3)] for r in range(3)]
        T_kdl[:3, 3] = [F.p[0], F.p[1], F.p[2] + h]         # top_base_link esta a h_T del suelo
        e_fk = max(e_fk, np.abs(T_kdl - mm.fk(p, 0, 0, 0, d, q)).max())
        J_kdl = np.array([[Jk[r, c] for c in range(7)] for r in range(6)])   # [v; w], punto = efector
        e_J = max(e_J, np.abs(J_kdl - mm.jacobian_virtual(p, 0, 0, 0, d, q)[:, 3:]).max())
    ok = report('cinematica directa (posicion y orientacion de tool0)', e_fk)
    ok &= report('jacobiano columna + UR10 (6x7)', e_J)
    return ok


def main():
    N = int(sys.argv[1]) if len(sys.argv) > 1 else 300
    p = mm.load_params()
    print(f'Verificando con {N} configuraciones aleatorias\n')
    ok = check_sympy(p, N)
    ok &= check_fd(p, N)
    ok &= check_kdl(p, N)
    th = np.array([0, -np.pi / 2, 0, -np.pi / 2, 0, 0])
    print('\nEfector en home (torreta en el origen, d=0):', mm.fk(p, 0, 0, 0, 0.0, th)[:3, 3].round(4))
    print('\nRESULTADO:', 'TODO OK' if ok else 'HAY FALLAS')
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
