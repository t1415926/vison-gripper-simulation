from pathlib import Path
import os,tempfile,yaml
root=Path(__file__).resolve().parents[1];base=root/'third_party/LIBERO/libero/libero'
config={'benchmark_root':str(base),'assets':str(base/'assets'),'bddl_files':str(base/'bddl_files'),
        'init_states':str(base/'init_files'),'datasets':str(base.parent/'datasets')}
out=root/'.local/libero';out.mkdir(parents=True,exist_ok=True)
fd,temp=tempfile.mkstemp(dir=out,prefix='config-',suffix='.tmp')
with os.fdopen(fd,'w') as f:yaml.safe_dump(config,f)
os.replace(temp,out/'config.yaml')
