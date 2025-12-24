"""
Safe fixer to add missing `self.` prefixes to instance attribute references.

Usage:
  # Dry-run: show proposed fixes
  python tools/fix_self_prefixes.py --dry-run

  # Apply fixes (will create .bak backups of modified files)
  python tools/fix_self_prefixes.py --apply

Notes:
- This tool requires `libcst` (pip install libcst). It uses a conservative heuristic:
  * Only modifies Name nodes inside instance methods (methods whose first parameter is named `self`).
  * Skips names that are parameters or assigned to in the method body (locals).
  * Skips names already used as attributes (e.g., self.x) or other attribute accesses.
- Always run with --dry-run first and review the diff list before using --apply.

"""
from __future__ import annotations
import argparse
from pathlib import Path
import sys

try:
    import libcst as cst
    from libcst import matchers as m
except Exception:
    print("libcst is required. Install with: python -m pip install libcst", file=sys.stderr)
    sys.exit(2)

EXCLUDE_DIRS = {".venv", "venv", "__pycache__", "outputs", ".git"}


class SelfPrefixTransformer(cst.CSTTransformer):
    """Transformer that prefixes certain Name loads with self.<name> inside methods.

    Heuristic:
    - Only operate inside functions where first parameter is named 'self'.
    - Track parameter names and local assigned names in the function to avoid prefacing those.
    - Only replace Name nodes in Load context that are not part of Attribute nodes.
    """

    def __init__(self):
        # runtime state while visiting a particular FunctionDef
        self.in_instance_method = False
        self.param_names = set()
        self.local_assigned = set()
        self.changes = 0

    def leave_Module(self, original_node: cst.Module, updated_node: cst.Module) -> cst.Module:
        # reset any state (defensive)
        self.in_instance_method = False
        self.param_names.clear()
        self.local_assigned.clear()
        return updated_node

    def visit_FunctionDef(self, node: cst.FunctionDef) -> None:
        # Determine if this is an instance method: first param named 'self'
        params = node.params.params
        if params and isinstance(params[0].name, cst.Param) is False:
            pass
        self.in_instance_method = False
        self.param_names = set()
        self.local_assigned = set()
        if params:
            first = params[0]
            if isinstance(first.name, cst.Name) and first.name.value == "self":
                self.in_instance_method = True
                # collect param names
                for p in node.params.params:
                    if isinstance(p.name, cst.Name):
                        self.param_names.add(p.name.value)

        # collect simple assignment targets inside function to detect locals
        # we perform this by scanning the function body nodes for Assign/AnnAssign/For targets
        # NOTE: libcst Transformer visits top-down; we'll collect locals in a second pass via metadata if needed
        return None

    def leave_FunctionDef(self, original_node: cst.FunctionDef, updated_node: cst.FunctionDef) -> cst.FunctionDef:
        # after finishing the function, reset state
        self.in_instance_method = False
        self.param_names.clear()
        self.local_assigned.clear()
        return updated_node

    def visit_Assign(self, node: cst.Assign) -> None:
        if not self.in_instance_method:
            return
        # collect simple name targets
        for t in node.targets:
            target = t.target
            names = self._collect_target_names(target)
            self.local_assigned.update(names)

    def visit_AnnAssign(self, node: cst.AnnAssign) -> None:
        if not self.in_instance_method:
            return
        target = node.target
        names = self._collect_target_names(target)
        self.local_assigned.update(names)

    def visit_For(self, node: cst.For) -> None:
        if not self.in_instance_method:
            return
        names = self._collect_target_names(node.target)
        self.local_assigned.update(names)

    def _collect_target_names(self, target: cst.BaseExpression):
        names = []
        if isinstance(target, cst.Name):
            names.append(target.value)
        elif isinstance(target, (cst.Tuple, cst.List)):
            for elt in target.elements:
                if isinstance(elt.value, cst.Name):
                    names.append(elt.value.value)
        # skip attributes (self.x) intentionally
        return names

    def leave_Name(self, original_node: cst.Name, updated_node: cst.Name) -> cst.BaseExpression:
        if not self.in_instance_method:
            return updated_node
        # if it's a parameter or local assigned, skip
        name = original_node.value
        if name in self.param_names or name in self.local_assigned:
            return updated_node
        # if it's a builtin literal-like name, skip
        if name in {"True", "False", "None"}:
            return updated_node
        # ensure parent is not an Attribute (we don't want to change attribute names)
        parent = self.get_metadata(cst.metadata.ParentNodeProvider, original_node, None)
        # the above approach using metadata is optional; but to keep minimal, we try matching pattern
        # safer: if updated_node is part of an Attribute value/attr, do not change
        # libcst provides a matcher to check parents but metadata may not be configured; we'll do a best-effort
        # Instead, rely on context: if the Name appears as a simple expression or as part of Call/Compare/etc.
        # We'll transform only when the immediate parent is not Attribute and not Attribute access target.
        # Note: leave_Name is invoked for many node positions; use matchers to check if node is a child of Attribute.
        # To be conservative, require that the node's parent is not cst.Attribute.
        # We attempt to get parent via internal stack (not public API) — if unavailable, skip.
        try:
            parent_node = self._get_parent_node(original_node)
            if isinstance(parent_node, cst.Attribute):
                return updated_node
        except Exception:
            # cannot determine parent reliably, skip to avoid unsafe changes
            return updated_node

        # Now create self.name attribute node
        self.changes += 1
        new_node = cst.Attribute(value=cst.Name("self"), attr=cst.Name(name))
        return cst.ensure_type(new_node, cst.BaseExpression)

    # helper to access internal parent stack (best-effort; libcst doesn't expose parent stack in simple Transformer)
    def _get_parent_node(self, node: cst.CSTNode):
        # unsafe internal access: rely on Transformer._stack which exists in current libcst versions
        stack = getattr(self, "_stack", None)
        if not stack:
            raise RuntimeError("Parent stack unavailable")
        # stack is list of tuples (node, metadata)
        # find the last tuple whose node is the parent of given node
        for n, _ in reversed(stack[:-1]):
            if node in cst.helpers.get_children(n):
                return n
        raise RuntimeError("Parent node not found")


def find_python_files(root: Path):
    for p in root.rglob("*.py"):
        if any(part in EXCLUDE_DIRS for part in p.parts):
            continue
        yield p


def run_on_file(path: Path, dry_run: bool) -> tuple[bool, int]:
    src = path.read_text(encoding="utf-8")
    try:
        module = cst.parse_module(src)
    except Exception as e:
        print(f"Failed to parse {path}: {e}")
        return False, 0

    wrapper = cst.metadata.MetadataWrapper(module)
    transformer = SelfPrefixTransformer()
    try:
        new_mod = wrapper.visit(transformer)
    except Exception as e:
        print(f"Transformer failed on {path}: {e}")
        return False, 0

    if transformer.changes == 0:
        return True, 0

    new_src = new_mod.code
    if dry_run:
        print(f"{path}: would change {transformer.changes} place(s)")
        return True, transformer.changes

    # backup original
    bak = path.with_suffix(path.suffix + ".bak")
    path.replace(bak)
    path.write_text(new_src, encoding="utf-8")
    print(f"{path}: applied {transformer.changes} change(s); original backed up as {bak.name}")
    return True, transformer.changes


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--root", default=".")
    parser.add_argument("--apply", action="store_true")
    parser.add_argument("--dry-run", action="store_true")
    args = parser.parse_args()

    if not args.dry_run and not args.apply:
        print("Specify --dry-run to preview or --apply to write changes", file=sys.stderr)
        parser.print_help()
        sys.exit(2)

    root = Path(args.root)
    total_changes = 0
    for p in find_python_files(root):
        ok, changes = run_on_file(p, dry_run=args.dry_run)
        if not ok:
            print(f"Skipping {p} due to parse/transform error", file=sys.stderr)
            continue
        total_changes += changes

    print(f"Total changes (reported): {total_changes}")


if __name__ == '__main__':
    main()

