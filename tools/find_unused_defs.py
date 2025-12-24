"""
Find top-level function and class definitions that appear unused across the project via static AST analysis.

This is a conservative detector:
- It only flags top-level (module-level) defs (not nested inside functions/classes).
- It marks a def as unused if its name does not appear as a Name node elsewhere in the project.
- It skips dunder names and names listed in __all__ in the defining module.
- It prints candidates but does not modify files.

Run from repo root:
  python tools\find_unused_defs.py

"""
from pathlib import Path
import ast
import sys

ROOT = Path('.')
EXCLUDE_DIRS = {'.git', '__pycache__', 'venv', '.venv', 'outputs'}


def is_excluded(path: Path):
    return any(part in EXCLUDE_DIRS for part in path.parts)


def collect_defs(py_path: Path):
    src = py_path.read_text(encoding='utf-8')
    try:
        tree = ast.parse(src)
    except Exception as e:
        print(f"Failed to parse {py_path}: {e}")
        return []
    defs = []
    module_all = set()
    # find __all__ if present
    for node in tree.body:
        if isinstance(node, ast.Assign):
            for target in node.targets:
                if isinstance(target, ast.Name) and target.id == '__all__':
                    # try to evaluate simple list/tuple of strings
                    try:
                        val = ast.literal_eval(node.value)
                        if isinstance(val, (list, tuple)):
                            module_all.update(val)
                    except Exception:
                        pass
    for node in tree.body:
        if isinstance(node, ast.FunctionDef):
            defs.append(('function', node.name, py_path, node.lineno))
        elif isinstance(node, ast.ClassDef):
            defs.append(('class', node.name, py_path, node.lineno))
    return defs, module_all


def collect_all_names():
    names = {}
    defs_by_file = {}
    for p in ROOT.rglob('*.py'):
        if is_excluded(p):
            continue
        defs, module_all = collect_defs(p)
        defs_by_file[p] = (defs, module_all)
    # collect all Name occurrences across files
    name_usage = {}
    for p in ROOT.rglob('*.py'):
        if is_excluded(p):
            continue
        src = p.read_text(encoding='utf-8')
        try:
            tree = ast.parse(src)
        except Exception:
            continue
        for node in ast.walk(tree):
            if isinstance(node, ast.Name):
                name_usage.setdefault(node.id, set()).add(p)
            elif isinstance(node, ast.Attribute):
                # attribute.attr; count attr name
                name_usage.setdefault(node.attr, set()).add(p)
    return defs_by_file, name_usage


def main():
    defs_by_file, name_usage = collect_all_names()
    candidates = []
    for p, (defs, module_all) in defs_by_file.items():
        for kind, name, filep, lineno in defs:
            # skip dunder
            if name.startswith('__') and name.endswith('__'):
                continue
            # if exported via __all__, skip
            if name in module_all:
                continue
            # if used somewhere else (including same file) then it's referenced; require used only in its own def (definition)
            uses = name_usage.get(name, set())
            # Remove the defining file occurrence: we expect the defining file to contain the name; we care about other files
            other_uses = {x for x in uses if x != p}
            # If there are no other uses, but maybe used only within same file outside definition? infer by counting occurrences
            total_occurrences = len(uses)
            if not other_uses and total_occurrences <= 1:
                candidates.append((p, kind, name, lineno))
    if not candidates:
        print('No unused top-level defs detected.')
        return
    print('Candidates for removal (conservative):')
    for p, kind, name, lineno in sorted(candidates):
        print(f"{p}:{lineno} - {kind} {name}")
    print('\nNote: This is conservative detection. Review manually before deleting. Dynamic uses (getattr, reflection, string references) are not detected.')


if __name__ == '__main__':
    main()

