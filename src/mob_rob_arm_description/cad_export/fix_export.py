#!/usr/bin/env python3
"""Uso: python3 fix_export.py <urdf_exportado> <xacro_salida> <nombre_del_paquete>"""
import re
import sys

COLUMN_JOINT = "column_joint"
TURRET_JOINT = "top_base_joint"
SWIVEL_LINK, CASTER_LINK = "body_wheel_link", "caster_wheel_link"
SWIVEL_JOINT, CASTER_JOINT = "body_wheel_joint", "caster_wheel_joint"
MIN_SWIVEL_MASS, MIN_CASTER_MASS = 0.6, 0.4   # kg

src, dst, pkg = sys.argv[1], sys.argv[2], sys.argv[3]
s = open(src, encoding="utf-8").read().replace("\r\n", "\n")

# 1) Cabecera xacro
s, n = re.subn(r'<robot\s+name="([^"]+)">',
               r'<robot xmlns:xacro="http://www.ros.org/wiki/xacro" name="\1">', s, count=1)
assert n == 1, "No encontre la etiqueta <robot name=...>"

# 2) Rutas de las mallas
s = re.sub(r"package://[^/]+/", f"package://{pkg}/", s)

# 3) Quitar <axis xyz="0 0 0"/>
s = re.sub(r'\n\s*<axis\s+xyz="0 0 0"\s*/>', "", s)

# 4) Columna prismatica
pat = re.compile(r'(<joint\s+name="%s"\s+type="prismatic">.*?)(</joint>)' % COLUMN_JOINT, re.S)
m = pat.search(s)
assert m, f"No encontre la junta prismatica '{COLUMN_JOINT}'"
body = re.sub(r'effort="[^"]*"', 'effort="${column_effort}"', m.group(1))
body = re.sub(r'velocity="[^"]*"', 'velocity="${column_velocity}"', body)
body += '  <dynamics damping="${column_damping}" friction="${column_friction}" />\n  '
s = s[:m.start()] + body + m.group(2) + s[m.end():]

# 5) Torreta continua
pat = re.compile(r'(<joint\s+name="%s"\s+type="continuous">.*?)(</joint>)' % TURRET_JOINT, re.S)
m = pat.search(s)
assert m, f"No encontre la junta continua '{TURRET_JOINT}'"
body = m.group(1) + '  <dynamics damping="${turret_damping}" friction="${turret_friction}" />\n  '
s = s[:m.start()] + body + m.group(2) + s[m.end():]

# 5c) Rueda loca (pivote + rueda)
def raise_mass(txt, link, min_mass):
    m = re.search(r'<link\s+name="%s">.*?</link>' % link, txt, re.S)
    if not m:
        print(f"AVISO: no encontre el link {link}")
        return txt
    blk = m.group(0)
    mm = re.search(r'<mass\s+value="([^"]+)"', blk)
    m0 = float(mm.group(1))
    if m0 >= min_mass:
        return txt
    k = min_mass / m0
    blk = blk.replace(mm.group(0), '<mass value="%g"' % min_mass)
    blk = re.sub(r'\b(ixx|ixy|ixz|iyy|iyz|izz)="([^"]+)"',
                 lambda mo: '%s="%.6g"' % (mo.group(1), float(mo.group(2)) * k), blk)
    print(f"{link}: masa {m0:.3f} -> {min_mass} kg (inercia x{k:.1f})")
    return txt[:m.start()] + blk + txt[m.end():]

def add_dynamics(txt, joint, damping, friction):
    pat = re.compile(r'(<joint\s+name="%s"\s+type="continuous">.*?)(</joint>)' % joint, re.S)
    m = pat.search(txt)
    if not m:
        print(f"AVISO: no encontre la junta {joint}")
        return txt
    body = m.group(1) + '  <dynamics damping="%s" friction="%s" />\n  ' % (damping, friction)
    return txt[:m.start()] + body + m.group(2) + txt[m.end():]

s = raise_mass(s, SWIVEL_LINK, MIN_SWIVEL_MASS)
s = raise_mass(s, CASTER_LINK, MIN_CASTER_MASS)
s = add_dynamics(s, SWIVEL_JOINT, "${caster_swivel_damping}", "${caster_swivel_friction}")
s = add_dynamics(s, CASTER_JOINT, "${caster_wheel_damping}", "0.0")

pat = re.compile(r'(<link\s+name="%s">.*?<collision>.*?<geometry>)(.*?)(</geometry>)' % CASTER_LINK, re.S)
m = pat.search(s)
if m:
    s = s[:m.start(2)] + '\n        <cylinder radius="${caster_wheel_radius}" length="${caster_wheel_width}" />\n      ' + s[m.end(2):]

# 6) Propiedades ajustables
props = '''
  <!-- ===== Parametros ajustables (fix_export.py) ===== -->
  <xacro:property name="column_effort" value="2000"/>
  <xacro:property name="column_velocity" value="0.1"/>
  <xacro:property name="column_damping" value="200"/>
  <xacro:property name="column_friction" value="5"/>
  <xacro:property name="turret_damping" value="20"/>
  <xacro:property name="turret_friction" value="1"/>
  <!-- Rueda loca -->
  <xacro:property name="caster_swivel_damping" value="0.5"/>
  <xacro:property name="caster_swivel_friction" value="0.05"/>
  <xacro:property name="caster_wheel_damping" value="0.02"/>
  <xacro:property name="caster_wheel_radius" value="0.025"/>   <!-- TODO: radio real de la rueda loca (CAD) -->
  <xacro:property name="caster_wheel_width" value="0.04"/>     <!-- TODO: ancho real -->
'''
s = re.sub(r'(<robot [^>]*>\n)', lambda mm: mm.group(1) + props, s, count=1)
open(dst, "w", encoding="utf-8").write(s)
print(f"OK -> {dst}")