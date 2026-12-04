"""Read the actual ASCII OpenFOAM initial fields after solver startup."""
from pathlib import Path
import re
root=Path(__file__).resolve().parent

def read_values(path):
    text=path.read_text()
    text=re.sub(r'/\*.*?\*/|//[^\n]*', '', text, flags=re.S)
    uniform=re.search(r'\binternalField\s+uniform\s+([^;]+);', text)
    if uniform:
        return float(uniform[1])
    field=re.search(r'\binternalField\s+nonuniform\s+List<scalar>\s+(\d+)\s*\((.*?)\)\s*;',text,re.S)
    if not field:
        raise SystemExit(f'Cannot parse ASCII scalar internal field: {path}')
    values=[float(v) for v in field[2].split()]
    if len(values)!=int(field[1]):
        raise SystemExit(f'Field length mismatch: {path}')
    return values

try:
    volumes=read_values(root/'0/cellVolume')
    rho=read_values(root/'0/rho')
except FileNotFoundError:
    raise SystemExit('0/cellVolume is written by solver startup. Run the initial solver check first.')
if isinstance(volumes,float):
    if isinstance(rho,float):
        raise SystemExit('Both fields uniform; cell count is needed.')
    volumes=[volumes]*len(rho)
if isinstance(rho,float):
    rho=[rho]*len(volumes)
if len(volumes)!=len(rho):
    raise SystemExit('Volume/density cell counts differ.')
people=sum(v*r for v,r in zip(volumes,rho))
print(f'Actual initial population = {people:.12g}')
print(f'Cell count = {len(rho)}; min/max rho = {min(rho):.8g}, {max(rho):.8g}')
if abs(people-15)>1e-5:
    raise SystemExit('Population differs from 15: stop and investigate before interpreting results.')
print('Initial population check passed (absolute tolerance 1e-5 people).')
