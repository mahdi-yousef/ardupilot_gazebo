#!/usr/bin/env python3
"""Prepare two independent launchers for one instrumented Tarot recording."""
import argparse
import json
from pathlib import Path
import secrets
import shlex
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent
GZ = ROOT.parent
HOME = Path.home()
RUNS = HOME / "sitl-runs/tarot-liftdrag-telemetry"

def shell(path, text):
    path.write_text("#!/usr/bin/env bash\nset -eu\n" + text)
    path.chmod(0o755)

def prepare(runs):
    if not (ROOT/"build/libtarot_telemetry.so").is_file():
        raise ValueError("Build the Tarot telemetry plugin first.")
    for folder in ("logs", "gz_logs", "sessions"):
        (runs/folder).mkdir(exist_ok=True, parents=True)
    run_id = secrets.randbelow(2**32-1)+1
    session = runs/"sessions"/str(run_id)
    session.mkdir()
    source = GZ/"models/tarot_x8_with_ardupilot"
    name = "tarot_liftdrag_telemetry"
    model = ET.parse(source/"model.sdf")
    node = model.find("model")
    node.set("name", name)
    counts = [0]*8
    for plugin in node.findall("plugin[@name='gz::sim::systems::LiftDrag']"):
        link = plugin.findtext("link_name")
        rotor = [f"tarot_x8::rotor_{i}" for i in range(8)].index(link)
        plugin.set("filename","tarot_telemetry")
        plugin.set("name","gz::sim::systems::TarotLiftDrag")
        ET.SubElement(plugin,"telemetry_rotor").text=str(rotor)
        ET.SubElement(plugin,"telemetry_blade").text=str(counts[rotor])
        counts[rotor]+=1
    if counts != [2]*8:
        raise ValueError(f"Expected two LiftDrag systems per rotor, found {counts}")
    reporter=ET.SubElement(node,"plugin",filename="tarot_telemetry",name="tarot_telemetry::Reporter")
    ET.SubElement(reporter,"publish_rate").text="0"
    ET.SubElement(reporter,"body_link").text="tarot_x8::base_link"
    modeldir=session/"models"/name
    modeldir.mkdir(parents=True)
    model.write(modeldir/"model.sdf",encoding="utf-8",xml_declaration=True)
    cfg=ET.parse(source/"model.config")
    cfg.find("name").text=name
    cfg.write(modeldir/"model.config",encoding="utf-8",xml_declaration=True)
    world=ET.parse(GZ/"worlds/tarot_runway.sdf")
    uri=next(u for u in world.findall(".//include/uri") if u.text=="model://tarot_x8_with_ardupilot")
    uri.text="model://"+name
    world.write(session/"world.sdf",encoding="utf-8",xml_declaration=True)
    fit=ET.parse(GZ/"models/tarot_x8_fitted/model.sdf")
    fitted={}
    for rotor in fit.findall(".//plugin[@name='tarot::FittedRotor']"):
        fitted[rotor.findtext("link_name")] = [float(rotor.findtext(k)) for k in ("kf","kq")]
    (session/"fit.json").write_text(json.dumps(fitted,indent=2))
    body=runs/"gz_logs"/f"pending-{run_id}.csv"
    q=lambda p:shlex.quote(str(p))
    env=f'export RLS_GZ_RUN={run_id}\n'
    shell(session/"gazebo.sh", env + f"""mkdir {q(session/'gazebo-started')} || {{ echo "Prepare a new recording before restarting Gazebo."; exit 1; }}
export RLS_GZ_CSV={q(body)}
export TAROT_BLADE_CSV={q(session/'blades.csv')}
export GZ_PARTITION=tarot_{run_id}
export GZ_SIM_RESOURCE_PATH={q(session/'models')}:{q(GZ/'models')}:{q(GZ/'worlds')}:${{GZ_SIM_RESOURCE_PATH:-}}
export GZ_SIM_SYSTEM_PLUGIN_PATH={q(ROOT/'build')}:{q(GZ/'build')}:${{GZ_SIM_SYSTEM_PLUGIN_PATH:-}}
exec gz sim -r -v 3 "$@" {q(session/'world.sdf')}
""")
    pair=q(HOME/"rotor_telemetry/tools/pair_iris_logs.py")
    shell(session/"sitl.sh",env+f"""finish() {{ python3 {pair} {q(runs)}; }}
trap finish EXIT
cd "$HOME/ardupilot"
./Tools/autotest/sim_vehicle.py -v ArduCopter -f gazebo-iris --model JSON --use-dir {q(runs)} \\
  --add-param-file "$HOME/ardupilot/Tools/autotest/default_params/copter.parm" \\
  --add-param-file {q(GZ/'config/tarot-octax.parm')} --console --map "$@"
""")
    return session

if __name__=="__main__":
    import subprocess
    subprocess.run(["python3",HOME/"rotor_telemetry/tools/pair_iris_logs.py",RUNS],check=True)
    session=prepare(RUNS)
    print(f"Terminal 1 (Gazebo)\n{session}/gazebo.sh\n\nTerminal 2 (ArduPilot)\n{session}/sitl.sh")

