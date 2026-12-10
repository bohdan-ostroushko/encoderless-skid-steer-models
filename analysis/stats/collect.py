import os
import sys, json, inspect, math
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "code")))
import rover_paper as P
calls = []
orig = P.cmp
def rec(a, b):
    f = inspect.currentframe().f_back
    L = f.f_locals
    calls.append({"line": f.f_lineno, "k": L.get("k"), "x": L.get("x"), "y": L.get("y"), "n": L.get("n"),
                  "a": [abs(v) for v in a if v is not None], "b": [abs(v) for v in b if v is not None],
                  "src_cal": (L.get("src") is L.get("cal")) if "src" in L else None})
    return orig(a, b)
P.cmp = rec
P.build(os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "data", "runs")), out_root=os.path.join(__import__("tempfile").gettempdir(), "statbuild"), exclude=set(), surfaces_conf={}, log=lambda *a: None)
json.dump(calls, open("calls.json", "w"), ensure_ascii=False)
for c in calls:
    print(c["line"], c["k"], c["x"], c["y"], (c["n"] or "")[:20], len(c["a"]), len(c["b"]), c["src_cal"])
