import ast
from pathlib import Path

path = Path(r'c:\Users\ialec\Desktop\lavoro\Rocket_Optimization_System\gui.py')
src = path.read_text(encoding='utf-8')

try:
    ast.parse(src)
    print('AST OK')
except SyntaxError as e:
    print('SYNTAX_ERROR')
    print('line', e.lineno, 'offset', e.offset, 'msg', e.msg)
    lines = src.splitlines()
    start = max(1, (e.lineno or 1) - 5)
    end = min(len(lines), (e.lineno or 1) + 5)
    for i in range(start, end + 1):
        marker = '>>' if i == e.lineno else '  '
        print(f'{marker} {i}: {lines[i-1]}')
