#!/usr/bin/env python3
"""Dumps every object of the scene loaded in CoppeliaSim (path, type, pose, parent) and the source of every
script, to an output directory. Read-only on the simulator. Local-only (Art. V): needs a running simulator.
Usage: dock_scene_inspect.py OUTDIR [port]
"""
import os
import sys

from coppeliasim_zmqremoteapi_client import RemoteAPIClient

out = sys.argv[1]
port = int(sys.argv[2]) if len(sys.argv) > 2 else 23000
os.makedirs(os.path.join(out, "scripts"), exist_ok=True)
sim = RemoteAPIClient(port=port).require("sim")
print("version:", sim.getInt32Param(sim.intparam_program_full_version), "scene:",
      sim.getStringParam(sim.stringparam_scene_path_and_name))
type_names = {getattr(sim, n): n for n in dir(sim) if n.startswith("sceneobject_") or n.startswith("object_") and n.endswith("_type")}
lines = []
for h in sim.getObjectsInTree(sim.handle_scene, sim.handle_all, 0):
    alias = sim.getObjectAlias(h, 1)
    t = sim.getObjectType(h)
    try:
        p = sim.getObjectPosition(h, sim.handle_world)
        pos = "(%.3f,%.3f,%.3f)" % tuple(p)
    except Exception:
        pos = "-"
    par = sim.getObjectParent(h)
    lines.append(f"{h}\t{alias}\t{type_names.get(t, t)}\t{pos}\tparent={sim.getObjectAlias(par, 1) if par != -1 else '-'}")
with open(os.path.join(out, "objects.tsv"), "w") as f:
    f.write("\n".join(lines) + "\n")
print(len(lines), "objects ->", os.path.join(out, "objects.tsv"))
n = 0
for h in sim.getObjectsInTree(sim.handle_scene, sim.sceneobject_script, 0):
    alias = sim.getObjectAlias(h, 1)
    try:
        txt = sim.getScriptStringParam(h, sim.scriptstringparam_text)
        lang = sim.getScriptStringParam(h, sim.scriptstringparam_lang) if hasattr(sim, "scriptstringparam_lang") else "?"
        stype = sim.getScriptInt32Param(h, sim.scriptintparam_type)
        enabled = sim.getScriptInt32Param(h, sim.scriptintparam_enabled)
        attached = sim.getObjectAlias(sim.getObjectParent(h), 1) if sim.getObjectParent(h) != -1 else "-"
    except Exception as e:
        txt, lang, stype, enabled, attached = f"-- error {e}", "?", "?", "?", "?"
    fn = f"{h}_" + alias.replace("/", "_").lstrip("_") + ".txt"
    with open(os.path.join(out, "scripts", fn), "w") as f:
        f.write(f"-- alias={alias} handle={h} type={stype} enabled={enabled} lang={lang} attached_to={attached}\n{txt}\n")
    n += 1
    print(f"script {h} {alias} type={stype} enabled={enabled} attached_to={attached} len={len(txt)}")
print(n, "scripts")
