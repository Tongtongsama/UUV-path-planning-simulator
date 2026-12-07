import json
p=r"C:\Users\Songyuan\uuv_simulator\artifacts\twin_axial_g12_matrix\python_20261110_01\matrix.json"
d=json.load(open(p))
print("keys:", list(d.keys())[:20])
for k,v in d.items():
    if isinstance(v,(str,int,float,bool)): print(k, "=", v)
    elif isinstance(v,list): print(k, "list len", len(v), "first keys", list(v[0].keys())[:12] if v and isinstance(v[0],dict) else v[:3])
    elif isinstance(v,dict): print(k, "dict keys", list(v.keys())[:12])
