"""Run all 20 PX4 SITL missions in new subdirectories. Always simulator-only."""
from batch import batch,Path
import sys, json
trim=json.loads(Path(__file__).with_name("calibrated.json").read_text())
def cases(root):
    for group,extra in [('project',{}),('calibrated',trim)]:
        for wind in [0,4]:
            for r in range(1,6):
                yield (root/f'{group}_w{wind}_r{r}',wind,830+r,extra)
if __name__=='__main__':
    p=Path(sys.argv[1])
    p.mkdir(exist_ok=False)
    batch(list(cases(p))[:10],jobs=4,speed=1,stagger=1.5)
    batch(list(cases(p))[10:],jobs=5,speed=1,offset=2,stagger=1.5)
    if any(not (s[0]/'events.log').is_file() or not (s[0]/'events.log').read_text().rstrip().endswith('end') for s in cases(p)):
        raise SystemExit('Some runs incomplete, inspect logs.')
