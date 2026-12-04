#!/usr/bin/env python3
"""
Derivacion SIMBOLICA (sympy) del jacobiano extendido del manipulador movil mob_rob_arm.

Pasos (los mismos que en papel):
  1. Matrices A_i de la tabla DH del UR10 (sin desfases: q_i = angulos de /joint_states).
  2. Cadena T_WE = T_WT(x_P, y_P, theta_p) * T_T0(d) * A_1 ... A_6.
  3. Jacobiano geometrico respecto a [x_P_dot, y_P_dot, theta_p_dot, d_dot, q_dot]:
       - parte lineal: DERIVANDO la posicion p_E (sp.diff), no con productos cruz,
         para que sea independiente del modelo numerico (mobile_manipulator_model.py);
       - parte angular: ejes z de cada junta.
  4. J_ext = J_v * blockdiag(M(theta_c), I_7).

Uso:
  python3 derive_jacobian.py        -> escribe output/jacobiano_ext.{tex,md} (estructura por bloques)
                                       y output/anexo_jacobiano_ext.{tex,md} (J_ext completo + ejemplo)
La funcion build() la reutiliza check_jacobian.py (expresiones sin simplificar + lambdify).
"""
import os
import sys
import time
import sympy as sp

HERE = os.path.dirname(os.path.realpath(__file__))
sys.path.insert(0, os.path.join(HERE, '..'))
from kinematics_controller.mobile_manipulator_model import load_params  # noqa: E402

# ------------------------------------------------------------------ simbolos
x_P, y_P, th_c, th_p, d = sp.symbols('x_P y_P theta_c theta_p d', real=True)
q = sp.symbols('q1:7', real=True)
R, d1, d2, h_T = sp.symbols('R d_1 d_2 h_T', positive=True)
x_K, z_K, z_m = sp.symbols('x_K z_K z_m', real=True)       # montaje columna / UR10
d0, a1, a2, d3, d4, d5 = sp.symbols('d_0 a_1 a_2 d_3 d_4 d_5', positive=True)
pi = sp.pi

# tabla DH con la notacion de los apuntes (a, alpha, d), theta = q_i
DH = [(0, pi / 2, d0), (-a1, 0, 0), (-a2, 0, 0), (0, pi / 2, d3), (0, -pi / 2, d4), (0, 0, d5)]


def A(a, alpha, dd, theta):
    ct, st, ca, sa = sp.cos(theta), sp.sin(theta), sp.cos(alpha), sp.sin(alpha)
    return sp.Matrix([[ct, -st * ca, st * sa, a * ct],
                      [st, ct * ca, -ct * sa, a * st],
                      [0, sa, ca, dd],
                      [0, 0, 0, 1]])


def Tz(t):
    return sp.Matrix([[sp.cos(t), -sp.sin(t), 0, 0], [sp.sin(t), sp.cos(t), 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]])


def Tr(x, y, z):
    return sp.Matrix([[1, 0, 0, x], [0, 1, 0, y], [0, 0, 1, z], [0, 0, 0, 1]])


def build():
    """Construye todas las expresiones (sin simplificar)."""
    s = {}
    s['A'] = [A(*row, qi) for row, qi in zip(DH, q)]
    # UR10 en su frame 0
    T0 = [sp.eye(4)]
    for Ai in s['A']:
        T0.append(T0[-1] * Ai)
    s['T06'] = T0[-1]
    p0E = T0[-1][:3, 3]
    J_ur = sp.zeros(6, 6)
    for i in range(6):
        J_ur[:3, i] = p0E.diff(q[i])          # lineal: derivada de la posicion
        J_ur[3:, i] = T0[i][:3, 2]            # angular: eje z_{i-1}
    s['p0E'] = p0E
    s['J_ur0'] = J_ur

    # torreta -> frame 0 del UR10 (montaje girado pi en z)
    s['T_T0'] = Tr(x_K, 0, z_K + d + z_m) * Tz(pi)
    s['T_WT'] = Tr(x_P, y_P, h_T) * Tz(th_p)
    T_W0 = s['T_WT'] * s['T_T0']
    T_WE = T_W0 * s['T06']
    pE = T_WE[:3, 3]
    s['T_WE'] = T_WE

    # jacobiano respecto a las velocidades virtuales
    v = [x_P, y_P, th_p, d] + list(q)
    J_v = sp.zeros(6, 10)
    for k, var in enumerate(v):
        J_v[:3, k] = pE.diff(var)
    J_v[5, 2] = 1                                         # giro de la torreta: w = z
    J_v[3:, 4:] = T_W0[:3, :3] * J_ur[3:, :]              # ejes del brazo en el mundo
    s['J_v'] = J_v

    # base: matriz M de los apuntes (fila 3 con +1)
    s['M'] = sp.Matrix([
        [R * sp.cos(th_c) / 2 + R * d1 * sp.sin(th_c) / d2, R * sp.cos(th_c) / 2 - R * d1 * sp.sin(th_c) / d2, 0],
        [R * sp.sin(th_c) / 2 - R * d1 * sp.cos(th_c) / d2, R * sp.sin(th_c) / 2 + R * d1 * sp.cos(th_c) / d2, 0],
        [-R / d2, R / d2, 1]])
    G = sp.eye(10)
    G[:3, :3] = s['M']
    s['J_ext'] = J_v * G
    s['vars'] = (th_c, x_P, y_P, th_p, d, q)
    return s


def numeric_subs(p):
    """Sustituciones simbolo -> valor desde mobile_manipulator.yaml."""
    b, m, dh = p['base'], p['mount'], p['ur10_dh']
    return {R: b['R'], d1: b['d1'], d2: b['d2'], h_T: b['h_T'],
            x_K: m['column_x'], z_K: m['column_z'], z_m: m['mount_z'],
            d0: dh[0][2], a1: -dh[1][0], a2: -dh[2][0], d3: dh[3][2], d4: dh[4][2], d5: dh[5][2]}


def lambdify_J_ext(s, p):
    """Funcion numerica f(theta_c, x_P, y_P, theta_p, d, q1..q6) -> J_ext (6x10)."""
    J = s['J_ext'].subs(numeric_subs(p))
    return sp.lambdify([th_c, x_P, y_P, th_p, d, *q], J, 'numpy')


def lambdify_fk(s, p):
    T = s['T_WE'].subs(numeric_subs(p))
    return sp.lambdify([x_P, y_P, th_p, d, *q], T, 'numpy')


# ------------------------------------------------------------------ informe
def simp(M):
    return M.applyfunc(lambda e: sp.trigsimp(sp.simplify(e)))


_IDX = {th_c: 'c', th_p: 'p', **{qi: str(i + 1) for i, qi in enumerate(q)}}


def abbreviate(expr):
    """Notacion compacta de robotica: sin(q2+q3) -> s_{23}, cos(theta_p) -> c_p, etc."""
    def name(f, arg):
        terms = sp.Add.make_args(arg)
        if all(t in _IDX for t in terms):
            idx = ''.join(sorted((_IDX[t] for t in terms), key=lambda k: (k.isdigit(), k)))
            return sp.Symbol(('s' if f is sp.sin else 'c') + '_{' + idx + '}')
        return None
    rep = {}
    for f in (sp.sin, sp.cos):
        for e in expr.atoms(f):
            n = name(f, e.args[0])
            if n is not None:
                rep[e] = n
    return expr.xreplace(rep)


def write_annex(s, p, out):
    """Anexo: J_ext completo elemento por elemento + ejemplo numerico en home."""
    import numpy as np
    from kinematics_controller import mobile_manipulator_model as mm
    t0 = time.time()
    print('Anexo: simplificando los 60 elementos de J_ext (~1 min)...', flush=True)
    J = s['J_ext'].applyfunc(sp.simplify)

    # comprobacion: la forma simplificada sigue siendo igual al modelo numerico
    f = sp.lambdify([th_c, x_P, y_P, th_p, d, *q], J.subs(numeric_subs(p)), 'numpy')
    rng = np.random.default_rng(7)
    err = 0.0
    for _ in range(100):
        tc, tp = rng.uniform(-np.pi, np.pi, 2)
        dd = rng.uniform(0, 0.32)
        qq = rng.uniform(-np.pi, np.pi, 6)
        err = max(err, np.abs(np.array(f(tc, 0.0, 0.0, tp, dd, *qq), float)
                              - mm.jacobian_ext(p, tc, 0.0, 0.0, tp, dd, qq)).max())
    assert err < 1e-9, f'J_ext simplificado no coincide con el modelo numerico ({err})'
    print(f'  simplificado en {time.time() - t0:.0f} s, comprobado contra numpy (error {err:.1e})', flush=True)

    cols = [r'\dot\alpha_L', r'\dot\alpha_R', r'\dot\phi', r'\dot d'] + [rf'\dot q_{i}' for i in range(1, 7)]
    rows = [r'v_x', r'v_y', r'v_z', r'\omega_x', r'\omega_y', r'\omega_z']
    L = sp.latex
    tex, md = [], []

    def both(t, m=None):
        tex.append(t)
        md.append(m if m is not None else t)

    both(r'\section*{Anexo: jacobiano extendido $J_{ext}$ completo (6$\times$10)}',
         '# Anexo: jacobiano extendido $J_{ext}$ completo (6x10)')
    nz = sum(1 for e in J if e != 0)
    intro = (r'$\dot x_E = [v_x, v_y, v_z, \omega_x, \omega_y, \omega_z]^T = J_{ext}\,u$, con '
             r'$u = [\dot\alpha_L, \dot\alpha_R, \dot\phi, \dot d, \dot q_1 \dots \dot q_6]^T$. '
             rf'De los 60 elementos, {nz} son distintos de cero. '
             r'Notacion: $s_{i} = \sin q_i$, $c_{23} = \cos(q_2+q_3)$, $s_{234} = \sin(q_2+q_3+q_4)$, '
             r'$s_c = \sin\theta_c$, $c_p = \cos\theta_p$, $s_{p1} = \sin(\theta_p + q_1)$, etc. '
             r'Parametros: base $R, d_1, d_2$; montaje $x_K$; UR10 $d_0, a_1, a_2, d_3, d_4, d_5$. '
             r'$J_{ext}$ no depende de $x_P, y_P$ (solo de la posicion relativa efector--torreta).')
    both(intro)
    for j in range(10):
        both(rf'\subsection*{{Columna {j + 1}: ${cols[j]}$}}', rf'## Columna {j + 1}: ${cols[j]}$')
        zeros = []
        for i in range(6):
            e = J[i, j]
            if e == 0:
                zeros.append(f'J_{{{i + 1},{j + 1}}}')
                continue
            body = rf'J_{{{i + 1},{j + 1}}} \;({rows[i]}) = {L(abbreviate(e))}'
            both(rf'\begin{{dmath*}}{body}\end{{dmath*}}', rf'$${body}$$')
        if zeros:
            both(rf'${", ".join(zeros)} = 0$')

    # ejemplo numerico en home
    th_home = [0, -np.pi / 2, 0, -np.pi / 2, 0, 0]
    Jn = mm.jacobian_ext(p, 0.0, 0.0, 0.0, 0.0, 0.0, th_home)
    Jn[np.abs(Jn) < 5e-10] = 0.0
    both(r'\section*{Ejemplo numerico: $J_{ext}$ en la pose home}', '# Ejemplo numerico: $J_{ext}$ en la pose home')
    both(r'$\theta_c = \theta_p = 0$ (chasis y torreta mirando a $+x$), $d = 0$, '
         r'$q = [0, -\pi/2, 0, -\pi/2, 0, 0]$ (brazo vertical). Efector en $p_E = ['
         + ', '.join(f'{v:.3f}' for v in mm.fk(p, 0, 0, 0, 0.0, th_home)[:3, 3]) + r']$ m.')
    hdr = ' & '.join(f'${c}$' for c in cols)
    body = r' \\ '.join(f'${rows[i]}$ & ' + ' & '.join(f'{v:.4f}' for v in Jn[i]) for i in range(6))
    both(r'\begin{center}\begin{tabular}{r|' + 'r' * 10 + r'}' + r' & ' + hdr + r' \\ \hline ' + body
         + r'\end{tabular}\end{center}',
         '| | ' + ' | '.join(f'${c}$' for c in cols) + ' |\n|' + '---|' * 11 + '\n'
         + '\n'.join(f'| ${rows[i]}$ | ' + ' | '.join(f'{v:.4f}' for v in Jn[i]) + ' |' for i in range(6)))
    both(r'Lectura rapida: la columna $\dot d$ es $[0,0,1,0,0,0]^T$ (la columna solo sube el efector); '
         r'las ruedas y $\dot\phi$ no generan $v_z$ ni $\omega_x, \omega_y$; '
         r'$\dot\phi$ mueve el efector tangencialmente alrededor del eje de la torreta '
         r'($v = \omega_z \times r$) y lo hace girar ($\omega_z = 1$).')

    with open(os.path.join(out, 'anexo_jacobiano_ext.tex'), 'w') as fo:
        fo.write('\\documentclass{article}\n\\usepackage{amsmath,amssymb,breqn}\n'
                 '\\usepackage[margin=1.5cm,landscape]{geometry}\n\\begin{document}\n\\small\n'
                 + '\n\n'.join(tex) + '\n\\end{document}\n')
    with open(os.path.join(out, 'anexo_jacobiano_ext.md'), 'w') as fo:
        fo.write('\n\n'.join(md) + '\n')
    print('Escrito:', os.path.join(out, 'anexo_jacobiano_ext.tex'), 'y .md')


def main():
    t0 = time.time()
    s = build()
    print('Simplificando (puede tardar ~1 min)...', flush=True)
    p0E = simp(s['p0E'])
    J_ur0 = simp(s['J_ur0'])
    # bloque de la base en forma compacta: J_P con r = p_E - p_P
    rx, ry = sp.symbols('r_x r_y', real=True)
    J_P = sp.Matrix([[1, 0, -ry], [0, 1, rx], [0, 0, 0], [0, 0, 0], [0, 0, 0], [0, 0, 1]])
    r_xy = simp((s['T_WE'][:2, 3] - sp.Matrix([x_P, y_P])))
    R_W0 = simp((s['T_WT'] * s['T_T0'])[:3, :3])
    print(f'Listo en {time.time() - t0:.0f} s', flush=True)

    L = sp.latex
    parts = []
    parts.append(r'\section*{Jacobiano extendido de mob\_rob\_arm (generado con sympy)}')
    parts.append(r'Coordenadas: $x_P, y_P$ (eje de la torreta), $\theta_c$ (chasis), $\theta_p=\theta_c+\phi$ (torreta), '
                 r'$d$ (columna), $q_1\dots q_6$ (UR10). Entradas $u=[\dot\alpha_L,\dot\alpha_R,\dot\phi,\dot d,\dot q_1\dots\dot q_6]^T$.')
    parts.append(r'\subsection*{1. Matrices DH del UR10, $A_i = R_z(q_i)\,T_z(d_i)\,T_x(a_i)\,R_x(\alpha_i)$}')
    for i, Ai in enumerate(s['A'], 1):
        parts.append(rf'\[A_{i} = {L(Ai)}\]')
    parts.append(r'\subsection*{2. Posicion del efector en el frame 0 del UR10}')
    parts.append(rf'\[{{}}^{{0}}p_E = {L(p0E)}\]')
    parts.append(r'\subsection*{3. Montaje torreta $\to$ frame 0 del UR10 y torreta en el mundo}')
    parts.append(rf'\[T_{{T0}}(d) = {L(s["T_T0"])},\qquad T_{{WT}} = {L(s["T_WT"])}\]')
    parts.append(rf'\[R_{{W0}} = {L(R_W0)}\]')
    parts.append(r'\subsection*{4. Matriz de la base}')
    parts.append(rf'\[\begin{{bmatrix}}\dot x_P\\ \dot y_P\\ \dot\theta_p\end{{bmatrix}} = M(\theta_c)\begin{{bmatrix}}\dot\alpha_L\\ \dot\alpha_R\\ \dot\phi\end{{bmatrix}},\quad M = {L(s["M"])}\]')
    parts.append(r'\subsection*{5. Jacobiano extendido por bloques}')
    parts.append(r'\[J_{ext} = \Big[\; J_P\,M(\theta_c)\;\Big|\; J_d \;\Big|\; \bar R_{W0}\;{}^{0}J_{UR10}(q) \;\Big]_{6\times 10},'
                 r'\qquad \bar R_{W0} = \mathrm{diag}(R_{W0}, R_{W0})\]')
    parts.append(rf'\[J_P = {L(J_P)},\qquad \begin{{bmatrix}} r_x\\ r_y\end{{bmatrix}} = p_{{E,xy}} - p_{{P}} = {L(r_xy)}\]')
    parts.append(r'\[J_d = \begin{bmatrix}0&0&1&0&0&0\end{bmatrix}^T\]')
    parts.append(r'\subsection*{6. Jacobiano geometrico del UR10 en su frame 0 (columnas $q_1\dots q_6$)}')
    for i in range(6):
        parts.append(rf'\[{{}}^{{0}}J_{{{i + 1}}} = {L(J_ur0[:, i])}\]')
    tex = '\n\n'.join(parts)

    out = os.path.join(HERE, 'output')
    os.makedirs(out, exist_ok=True)
    with open(os.path.join(out, 'jacobiano_ext.tex'), 'w') as f:
        f.write('\\documentclass{article}\n\\usepackage{amsmath,amssymb}\n\\usepackage[margin=1.5cm,landscape]{geometry}\n'
                '\\begin{document}\n\\small\n' + tex + '\n\\end{document}\n')
    md = tex.replace(r'\[', '$$').replace(r'\]', '$$').replace(r'\section*{', '# ').replace(r'\subsection*{', '## ')
    md = '\n'.join(line[:-1] if line.startswith('#') and line.endswith('}') else line for line in md.split('\n'))
    with open(os.path.join(out, 'jacobiano_ext.md'), 'w') as f:
        f.write(md + '\n')
    print('Escrito:', os.path.join(out, 'jacobiano_ext.tex'), 'y .md')
    write_annex(s, load_params(), out)


if __name__ == '__main__':
    main()
