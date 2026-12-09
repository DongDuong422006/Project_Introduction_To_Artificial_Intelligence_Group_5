"""Keep the algorithm engine independent of presentation and research tooling."""
import ast
from pathlib import Path

def test_core_is_independent_of_reporting():
    forbidden = {'experiments','scripts','notebooks','web','pandas','numpy','matplotlib','IPython','jupyter'}
    for p in (Path(__file__).resolve().parents[1]/'dynpath').rglob('*.py'):
        for n in ast.walk(ast.parse(p.read_text(encoding='utf-8'))):
            if isinstance(n,ast.Import):
                names={a.name.split('.')[0] for a in n.names}
            elif isinstance(n,ast.ImportFrom) and not n.level:
                names={(n.module or '').split('.')[0]}
            else:
                continue
            assert not names & forbidden, (p,names)
