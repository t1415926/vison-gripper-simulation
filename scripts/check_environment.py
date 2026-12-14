"""Check exact critical versions and local source origins, without creating a scene."""
from pathlib import Path
import json,sys,importlib.metadata as md
root=Path(__file__).resolve().parents[1]
import mujoco,numpy,robosuite,libero
expected={'mujoco':'3.3.0','robosuite':'1.5.2','numpy':'1.26.4'}
actual={'mujoco':mujoco.__version__,'robosuite':robosuite.__version__,'numpy':numpy.__version__}
checks={name:actual[name]==version for name,version in expected.items()}
checks['python_3_11']=sys.version_info[:2]==(3,11)
checks['robosuite_from_bundle']=Path(robosuite.__file__).resolve().is_relative_to(root)
checks['libero_from_bundle']=Path(libero.__file__).resolve().is_relative_to(root)
print(json.dumps({'state':'passed' if all(checks.values()) else 'failed','versions':actual,'python':sys.version,'checks':checks},indent=2))
raise SystemExit(0 if all(checks.values()) else 1)
