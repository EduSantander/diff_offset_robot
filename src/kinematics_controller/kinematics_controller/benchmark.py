#!/usr/bin/env python3
"""
Banco de pruebas estandar del control de cuerpo completo (whole_body_controller).

Ejecuta una suite fija de objetivos del efector (config/benchmark/<suite>.yaml), siempre desde la
misma pose de inicio ("casa"), graba todo y calcula las mismas metricas en cada ejecucion. Asi se
pueden comparar resultados entre etapas del proyecto.

Uso (con la simulacion ya lanzada, desde la carpeta del workspace):
  ros2 run kinematics_controller benchmark --label baseline
  ros2 run kinematics_controller benchmark --label baseline_hybrid --mode hybrid
  ros2 run kinematics_controller benchmark --label rapido --reps 1 --only cerca_abajo,pilares

Resultados en benchmark_results/<fecha>_<etiqueta>/:
  meta.yaml            commit de git, parametros reales del controlador, suite, modo
  summary.csv          una fila por prueba (todas las metricas)
  summary_by_goal.csv  media y desviacion por objetivo
  trials/*.csv         series temporales (debug del controlador y pose real por TF)
"""
import argparse
import csv
import re
import datetime
import math
import os
import subprocess
import sys
import time
import xml.etree.ElementTree as ET
from types import SimpleNamespace

import numpy as np
import yaml
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.time import Time
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Empty, String, Float64MultiArray
from rcl_interfaces.srv import ListParameters, GetParameters, SetParameters
from rcl_interfaces.msg import Parameter as ParamMsg, ParameterValue, ParameterType
from tf2_ros import Buffer, TransformListener
from ament_index_python.packages import get_package_share_directory

from kinematics_controller import mobile_manipulator_model as mm
from kinematics_controller.whole_body_controller import DEBUG_FIELDS, quat_to_R, yaw_of, pose_angle

CTRL = '/whole_body_controller'
EE_FRAME, TURRET_FRAME, MAP = 'ur10_tool0', 'top_base_link', 'map'
F = {n: i for i, n in enumerate(DEBUG_FIELDS)}
U = [F[f'u{i}'] for i in range(10)]
GROUPS = {'base': [0, 1, 2], 'column': [3], 'arm': [4, 5, 6, 7, 8, 9]}
PHASES = {1: 'recoger', 2: 'traslado', 3: 'aprox'}

SUMMARY_FIELDS = [
    'suite', 'label', 'mode', 'rep', 'goal', 'category', 'success', 'result',
    't_total_s', 't_pre_track_s', 't_recoger_s', 't_traslado_s', 't_aprox_s',
    'err_pos_mm', 'err_ori_deg',
    'ee_track_rms_mm', 'ee_track_max_mm', 'ee_ori_track_max_deg',
    'base_track_rms_mm', 'base_track_max_mm', 'base_yaw_track_max_deg',
    'path_planned_m', 'path_driven_m',
    'effort_base', 'effort_column', 'effort_arm', 'share_base_pct', 'share_column_pct', 'share_arm_pct',
    'share_base_traslado_pct', 'share_base_aprox_pct',
    'sat_pct', 'slow_pct', 'pause_s', 'replans', 'scan_min_m', 'manip_min',
    'joint_margin_min_deg', 'column_margin_min_mm',
    'start_x', 'start_y', 'start_th_p_deg', 'start_th_c_deg']
# metricas que se agregan (media y desviacion) por objetivo
AGG_FIELDS = ['t_total_s', 'err_pos_mm', 'err_ori_deg', 'ee_track_rms_mm', 'ee_track_max_mm',
              'base_track_rms_mm', 'base_track_max_mm', 'path_driven_m', 'share_base_pct',
              'share_arm_pct', 'sat_pct', 'pause_s', 'manip_min', 'joint_margin_min_deg']


def quat_from_rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = (math.cos(r / 2), math.sin(r / 2), math.cos(p / 2),
                              math.sin(p / 2), math.cos(y / 2), math.sin(y / 2))
    return (sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy, cr * cp * cy + sr * sp * sy)


def param_value(v):
    return {ParameterType.PARAMETER_BOOL: lambda: v.bool_value,
            ParameterType.PARAMETER_INTEGER: lambda: v.integer_value,
            ParameterType.PARAMETER_DOUBLE: lambda: v.double_value,
            ParameterType.PARAMETER_STRING: lambda: v.string_value,
            ParameterType.PARAMETER_BOOL_ARRAY: lambda: list(v.bool_array_value),
            ParameterType.PARAMETER_INTEGER_ARRAY: lambda: list(v.integer_array_value),
            ParameterType.PARAMETER_DOUBLE_ARRAY: lambda: list(v.double_array_value),
            ParameterType.PARAMETER_STRING_ARRAY: lambda: list(v.string_array_value),
            }.get(v.type, lambda: None)()


def git_info(path):
    def run(*a):
        try:
            return subprocess.run(['git', '-C', path, *a], capture_output=True, text=True,
                                  timeout=5).stdout.strip()
        except Exception:
            return ''
    commit = run('rev-parse', '--short', 'HEAD')
    dirty = [ln for ln in run('status', '--porcelain', '--untracked-files=no').splitlines() if ln]
    return {'commit': commit or 'desconocido', 'branch': run('rev-parse', '--abbrev-ref', 'HEAD'),
            'subject': run('log', '-1', '--format=%s'), 'uncommitted_changes': dirty}


def fmt(v):
    if isinstance(v, float):
        return '' if math.isnan(v) else f'{v:.4g}'
    return v


class Bench(Node):
    def __init__(self):
        super().__init__('benchmark', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.status = ''
        self.status_n = 0
        self.debug = []            # filas de /whole_body/debug mientras se graba
        self.pose = []             # filas (t, x, y, yaw torreta, ee x, y, z) por TF
        self.cmd = []              # filas (t, grupo, |u|/lim sumado) de los comandos reales
        self.last_debug = None
        self.recording = False
        self.limits = {}
        self.create_subscription(String, '/whole_body/status', self.status_cb, 10)
        self.create_subscription(Float64MultiArray, '/whole_body/debug', self.debug_cb, 100)
        for topic, grp in (('/wheel_controller/commands', 'wheels'), ('/platform_controller/commands', 'phi'),
                           ('/arm_velocity_controller/commands', 'arm')):
            self.create_subscription(Float64MultiArray, topic, lambda m, g=grp: self.cmd_cb(g, m), 50)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(String, '/robot_description', self.urdf_cb, qos)
        self.pub_goal = self.create_publisher(PoseStamped, '/ee_goal', 10)
        self.pub_home = self.create_publisher(PoseStamped, '/whole_body/home', 10)
        self.pub_cancel = self.create_publisher(Empty, '/ee_goal/cancel', 10)
        self.tf = Buffer()
        self.tfl = TransformListener(self.tf, self)
        self.create_timer(0.1, self.sample_pose)

    # ------------------------------------------------------------------ entradas
    def status_cb(self, m):
        self.status = m.data
        self.status_n += 1

    def debug_cb(self, m):
        row = list(m.data)
        if len(row) != len(DEBUG_FIELDS):
            return
        self.last_debug = row
        if self.recording:
            self.debug.append(row)

    def cmd_cb(self, grp, m):
        if self.recording:
            self.cmd.append((self.now(), grp, list(m.data)))

    def urdf_cb(self, m):
        try:
            for j in ET.fromstring(m.data).iter('joint'):
                lim = j.find('limit')
                if lim is not None and 'lower' in lim.attrib and 'upper' in lim.attrib:
                    self.limits[j.attrib['name']] = (float(lim.attrib['lower']), float(lim.attrib['upper']))
        except ET.ParseError:
            pass

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def ee_pose_tf(self):
        try:
            t = self.tf.lookup_transform(MAP, EE_FRAME, Time()).transform
        except Exception:
            return None
        T = np.eye(4)
        T[:3, :3] = quat_to_R(t.rotation)
        T[:3, 3] = [t.translation.x, t.translation.y, t.translation.z]
        return T

    def sample_pose(self):
        if not self.recording:
            return
        try:
            tt = self.tf.lookup_transform(MAP, TURRET_FRAME, Time()).transform
        except Exception:
            return
        T = self.ee_pose_tf()
        e = T[:3, 3] if T is not None else [math.nan] * 3
        self.pose.append((self.now(), tt.translation.x, tt.translation.y, yaw_of(tt.rotation), *e))

    # ------------------------------------------------------------------ utilidades
    def spin_for(self, sec, cond=None):
        end = time.time() + sec
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.02)
            if cond is not None and cond():
                return True
        return False

    def call(self, srv_type, name, req, timeout=5.0):
        cli = self.create_client(srv_type, name)
        if not cli.wait_for_service(timeout_sec=timeout):
            return None
        fut = cli.call_async(req)
        self.spin_for(timeout, lambda: fut.done())
        self.destroy_client(cli)
        return fut.result() if fut.done() else None

    def controller_params(self):
        r = self.call(ListParameters, CTRL + '/list_parameters', ListParameters.Request())
        if r is None:
            return {}
        names = list(r.result.names)
        g = GetParameters.Request()
        g.names = names
        v = self.call(GetParameters, CTRL + '/get_parameters', g)
        return {} if v is None else {n: param_value(x) for n, x in zip(names, v.values)}

    def set_mode(self, mode):
        req = SetParameters.Request()
        req.parameters = [ParamMsg(name='mode', value=ParameterValue(type=ParameterType.PARAMETER_STRING,
                                                                     string_value=mode))]
        r = self.call(SetParameters, CTRL + '/set_parameters', req)
        return r is not None and r.results[0].successful

    def send(self, pub, x, y, z, q):
        m = PoseStamped()
        m.header.frame_id = MAP
        m.header.stamp = self.get_clock().now().to_msg()
        m.pose.position.x, m.pose.position.y, m.pose.position.z = float(x), float(y), float(z)
        m.pose.orientation.x, m.pose.orientation.y, m.pose.orientation.z, m.pose.orientation.w = q
        pub.publish(m)

    def goal_id(self):
        mt = re.search(r'objetivo #(\d+)', self.status)
        return int(mt.group(1)) if mt else -1

    def run_motion(self, pub, x, y, z, q, timeout):
        """Publica una orden y espera a que el controlador la termine. Devuelve (exito, resultado)."""
        self.spin_for(10.0, lambda: pub.get_subscription_count() > 0)
        self.spin_for(10.0, lambda: self.goal_id() >= 0)
        id0 = self.goal_id()
        self.send(pub, x, y, z, q)
        # termina cuando el controlador ya trabajo esta orden (id nuevo) y esta en IDLE o HOLD
        done = lambda: self.goal_id() > id0 and self.status.startswith(('IDLE', 'HOLD'))  # noqa: E731
        if not self.spin_for(timeout, done):
            self.pub_cancel.publish(Empty())
            self.spin_for(1.0)
            return False, f'FALLO: tiempo maximo ({timeout:.0f} s)'
        res = self.status.split('ultimo: ', 1)[1] if 'ultimo: ' in self.status else self.status
        return res.startswith('LLEGO'), res


# ---------------------------------------------------------------------- metricas
def integrate(t, y):
    if len(t) < 2:
        return 0.0
    return float(np.sum(np.diff(t) * np.asarray(y)[:-1]))


def compute_metrics(bench, D, P, C, goal_T, err_tf, lim, joint_names, d_lim, t_pub, t_end):
    m = {k: math.nan for k in SUMMARY_FIELDS}
    m['t_total_s'] = t_end - t_pub
    m['err_pos_mm'], m['err_ori_deg'] = err_tf
    if len(P) > 1:
        P = np.asarray(P)
        m['path_driven_m'] = float(np.sum(np.linalg.norm(np.diff(P[:, 1:3], axis=0), axis=1)))
    # esfuerzo normalizado (|u| / limite) a partir de los comandos que de verdad recibieron los motores
    eff = {'base': 0.0, 'column': 0.0, 'arm': 0.0}
    for grp, idx in (('wheels', [0, 1]), ('phi', [2]), ('arm', list(range(3, 10)))):
        rows = [(t, u) for t, g, u in C if g == grp]
        if len(rows) < 2:
            continue
        t = np.array([r[0] for r in rows])
        u = np.abs(np.array([r[1] for r in rows])) / lim[idx]
        if grp == 'arm':
            eff['column'] += integrate(t, u[:, 0])
            eff['arm'] += integrate(t, u[:, 1:].sum(axis=1))
        else:
            eff['base'] += integrate(t, u.sum(axis=1))
    tot = sum(eff.values())
    for g in eff:
        m[f'effort_{g}'] = eff[g]
        m[f'share_{g}_pct'] = 100 * eff[g] / tot if tot > 0 else math.nan
    if len(D) == 0:
        return m
    D = np.asarray(D)
    t = D[:, F['t']]
    track = D[:, F['state']] == 4
    first = t[track][0] if track.any() else t[0]
    m['t_pre_track_s'] = first - t_pub
    dt = np.r_[np.diff(t), 0.0]
    for code, name in PHASES.items():
        sel = track & (D[:, F['phase']] == code)
        m[f't_{name}_s'] = float(dt[sel].sum())
    Dt, dtt = D[track], dt[track]
    if len(Dt):
        ep = np.linalg.norm(Dt[:, [F['ep_x'], F['ep_y'], F['ep_z']]], axis=1)
        m['ee_track_rms_mm'] = 1000 * float(np.sqrt(np.mean(ep ** 2)))
        m['ee_track_max_mm'] = 1000 * float(ep.max())
        m['ee_ori_track_max_deg'] = math.degrees(float(Dt[:, F['eo_ang']].max()))
        moving = Dt[:, F['phase']] == 2
        sel = moving if moving.any() else np.ones(len(Dt), bool)
        eb = np.linalg.norm(Dt[sel][:, [F['eb_x'], F['eb_y']]], axis=1)
        m['base_track_rms_mm'] = 1000 * float(np.sqrt(np.mean(eb ** 2)))
        m['base_track_max_mm'] = 1000 * float(eb.max())
        m['base_yaw_track_max_deg'] = math.degrees(float(np.abs(Dt[sel][:, F['eb_th']]).max()))
        un = np.abs(Dt[:, U]) / lim
        m['sat_pct'] = 100 * float(np.mean(un.max(axis=1) > 0.98))
        m['slow_pct'] = 100 * float(np.mean(Dt[:, F['scale']] < 0.99))
        m['pause_s'] = float(dtt[Dt[:, F['blocked']] > 0.5].sum())
        m['replans'] = int(Dt[:, F['replans']].max())
        sc = Dt[:, F['scan_min']]
        sc = sc[sc > 0]
        m['scan_min_m'] = float(sc.min()) if len(sc) else math.nan
        m['manip_min'] = float(np.nanmin(Dt[:, F['manip']]))
        m['path_planned_m'] = float(Dt[:, F['path_len']].max())
        for code, name in ((2, 'traslado'), (3, 'aprox')):
            s = Dt[:, F['phase']] == code
            if s.any():
                e = {g: float(np.sum(un[s][:, idx].sum(axis=1) * dtt[s])) for g, idx in GROUPS.items()}
                tot = sum(e.values())
                m[f'share_base_{name}_pct'] = 100 * e['base'] / tot if tot > 0 else math.nan
        # margen a los limites articulares
        q = Dt[:, [F[f'q{i}'] for i in range(1, 7)]]
        margins = []
        for k, jn in enumerate(joint_names[1:]):
            if jn in bench.limits:
                lo, hi = bench.limits[jn]
                margins.append(np.minimum(q[:, k] - lo, hi - q[:, k]).min())
        if margins:
            m['joint_margin_min_deg'] = math.degrees(float(min(margins)))
        d = Dt[:, F['d']]
        m['column_margin_min_mm'] = 1000 * float(np.minimum(d - d_lim[0], d_lim[1] - d).min())
    return m


def write_csv(path, fields, rows):
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        for r in rows:
            w.writerow({k: fmt(r.get(k, '')) for k in fields})


def by_goal(rows, goals):
    out = []
    for g in goals:
        rs = [r for r in rows if r['goal'] == g['name']]
        if not rs:
            continue
        o = {'goal': g['name'], 'category': g['category'], 'n': len(rs),
             'success_pct': 100.0 * sum(r['success'] for r in rs) / len(rs)}
        ok = [r for r in rs if r['success']]
        for k in AGG_FIELDS:
            v = np.array([r[k] for r in ok if not (isinstance(r[k], float) and math.isnan(r[k]))], float)
            o[f'{k}_mean'] = float(v.mean()) if len(v) else math.nan
            o[f'{k}_std'] = float(v.std(ddof=1)) if len(v) > 1 else math.nan
        out.append(o)
    return out


# ---------------------------------------------------------------------- programa
def main():
    sys.stdout.reconfigure(line_buffering=True)        # que el avance se vea aunque se redirija a un archivo
    ap = argparse.ArgumentParser(description='Banco de pruebas estandar del control de cuerpo completo.')
    ap.add_argument('--suite', default='almacen_v1', help='nombre (config/benchmark/<nombre>.yaml) o ruta')
    ap.add_argument('--label', required=True, help='etiqueta de esta ejecucion (p. ej. baseline)')
    ap.add_argument('--mode', choices=['whole_body', 'hybrid'], help='cambia el modo del controlador')
    ap.add_argument('--reps', type=int, help='repeticiones (por defecto, las de la suite)')
    ap.add_argument('--only', help='solo estos objetivos, separados por comas')
    ap.add_argument('--out', default=os.path.join(os.getcwd(), 'benchmark_results'),
                    help='carpeta de resultados (por defecto ./benchmark_results)')
    args = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])

    suite_path = args.suite if os.path.isfile(args.suite) else os.path.join(
        get_package_share_directory('kinematics_controller'), 'config', 'benchmark', args.suite + '.yaml')
    with open(suite_path) as f:
        suite = yaml.safe_load(f)
    goals = suite['goals']
    if args.only:
        keep = args.only.split(',')
        goals = [g for g in goals if g['name'] in keep]
        if not goals:
            sys.exit(f'--only: ningun objetivo coincide con {keep}')
    reps = args.reps or suite['repetitions']

    rclpy.init()
    b = Bench()
    print('Esperando al controlador, TF y /robot_description...')
    b.spin_for(15.0, lambda: b.limits and b.ee_pose_tf() is not None)
    if b.ee_pose_tf() is None:
        sys.exit('Sin TF map -> ur10_tool0: lanza la simulacion primero.')
    if args.mode and not b.set_mode(args.mode):
        sys.exit(f'No se pudo poner el modo {args.mode} (el controlador debe estar en IDLE o HOLD).')
    params = b.controller_params()
    if not params:
        sys.exit('No respondio /whole_body_controller (lanza la simulacion primero).')
    mode = params.get('mode', '?')
    lim = np.r_[params['max_wheel_speed'], params['max_wheel_speed'], params['max_phi_speed'],
                params['max_column_speed'], [params['max_joint_speed']] * 6]
    p = mm.load_params()
    joint_names = [p['column_joint']] + p['arm_joints']
    d_lim = (p['mount']['d_min'], p['mount']['d_max'])

    stamp = datetime.datetime.now().strftime('%Y-%m-%d_%H%M')
    out = os.path.join(args.out, f'{stamp}_{args.label}')
    os.makedirs(os.path.join(out, 'trials'), exist_ok=True)
    gi = git_info(os.getcwd())
    meta = {'label': args.label, 'date': datetime.datetime.now().isoformat(timespec='seconds'),
            'suite': suite['suite'], 'suite_file': suite_path, 'mode': mode, 'repetitions': reps,
            'goals': [g['name'] for g in goals], 'git': gi, 'controller_params': params,
            'command': ' '.join(sys.argv)}
    with open(os.path.join(out, 'meta.yaml'), 'w') as f:
        yaml.safe_dump(meta, f, sort_keys=False, allow_unicode=True)
    if gi['uncommitted_changes']:
        print('AVISO: hay cambios sin commitear; el resultado no corresponde exactamente a un commit.')
    print(f'Suite {suite["suite"]} | modo {mode} | {len(goals)} objetivos x {reps} repeticiones | '
          f'commit {gi["commit"]}\nResultados en {out}\n')

    hx, hy, hth = suite['home']
    hq = quat_from_rpy(0, 0, math.radians(hth))
    rows = []
    total, k = reps * len(goals), 0
    t_run = time.time()
    try:
        for rep in range(1, reps + 1):
            for g in goals:
                k += 1
                name = g['name']
                print(f'[{k}/{total}] rep {rep} | {name} ({g["category"]})')
                # 1. a casa
                for attempt in (1, 2):
                    ok, res = b.run_motion(b.pub_home, hx, hy, 0.0, hq, suite['timeout_s'])
                    if ok:
                        break
                    print(f'    casa: {res} (intento {attempt})')
                if not ok:
                    print('    No se pudo volver a casa: se detiene el banco de pruebas.')
                    raise KeyboardInterrupt
                b.spin_for(suite['settle_s'])
                s0 = b.last_debug
                # 2. objetivo
                x, y, z, rr, pp, yy = g['pose']
                gq = quat_from_rpy(*(math.radians(a) for a in (rr, pp, yy)))
                T_goal = np.eye(4)
                T_goal[:3, 3] = [x, y, z]
                T_goal[:3, :3] = quat_to_R(SimpleNamespace(x=gq[0], y=gq[1], z=gq[2], w=gq[3]))
                b.debug, b.pose, b.cmd = [], [], []
                b.recording = True
                t_pub = b.now()
                ok, res = b.run_motion(b.pub_goal, x, y, z, gq, suite['timeout_s'])
                t_end = b.now()
                errs = []
                if ok:              # error final real (TF), promediado en una ventana en HOLD
                    end = time.time() + suite['final_window_s']
                    while time.time() < end:
                        b.spin_for(0.05)
                        T = b.ee_pose_tf()
                        if T is not None:
                            errs.append((1000 * np.linalg.norm(T[:3, 3] - T_goal[:3, 3]),
                                         math.degrees(pose_angle(T[:3, :3], T_goal[:3, :3]))))
                b.recording = False
                err_tf = tuple(np.mean(errs, axis=0)) if errs else (math.nan, math.nan)
                m = compute_metrics(b, b.debug, b.pose, b.cmd, T_goal, err_tf, lim, joint_names, d_lim,
                                    t_pub, t_end)
                m.update({'suite': suite['suite'], 'label': args.label, 'mode': mode, 'rep': rep,
                          'goal': name, 'category': g['category'], 'success': ok, 'result': res})
                if s0 is not None:
                    m.update({'start_x': s0[F['x_P']], 'start_y': s0[F['y_P']],
                              'start_th_p_deg': math.degrees(s0[F['th_p']]),
                              'start_th_c_deg': math.degrees(s0[F['th_c']])})
                rows.append(m)
                tag = f'{name}_r{rep}'
                write_csv(os.path.join(out, 'trials', f'{tag}_debug.csv'), DEBUG_FIELDS,
                          [dict(zip(DEBUG_FIELDS, r)) for r in b.debug])
                write_csv(os.path.join(out, 'trials', f'{tag}_pose.csv'),
                          ['t', 'x_P', 'y_P', 'th_p', 'ee_x', 'ee_y', 'ee_z'],
                          [dict(zip(['t', 'x_P', 'y_P', 'th_p', 'ee_x', 'ee_y', 'ee_z'], r)) for r in b.pose])
                write_csv(os.path.join(out, 'summary.csv'), SUMMARY_FIELDS, rows)
                print(f'    {res} | {m["t_total_s"]:.0f} s | final {m["err_pos_mm"]:.1f} mm '
                      f'{m["err_ori_deg"]:.2f} deg | seguimiento max {m["ee_track_max_mm"]:.0f} mm, '
                      f'base max {m["base_track_max_mm"]:.0f} mm')
    except KeyboardInterrupt:
        print('\nInterrumpido: se guardan las pruebas hechas.')
        b.pub_cancel.publish(Empty())
        b.spin_for(0.5)
    agg = by_goal(rows, goals)
    if agg:
        write_csv(os.path.join(out, 'summary_by_goal.csv'), list(agg[0].keys()), agg)
    print(f'\nTerminado en {(time.time() - t_run) / 60:.1f} min. Resumen por objetivo:')
    print(f'{"objetivo":16s} {"exito":>6s} {"tiempo s":>9s} {"error mm":>9s} {"error deg":>9s} '
          f'{"segui. max mm":>13s} {"base max mm":>11s}')
    for o in agg:
        print(f'{o["goal"]:16s} {o["success_pct"]:5.0f}% {o["t_total_s_mean"]:9.1f} {o["err_pos_mm_mean"]:9.1f} '
              f'{o["err_ori_deg_mean"]:9.2f} {o["ee_track_max_mm_mean"]:13.0f} {o["base_track_max_mm_mean"]:11.0f}')
    print(f'\nResultados: {out}\nGraficas:   python3 src/kinematics_controller/tools/plot_benchmark.py {out}')
    b.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
