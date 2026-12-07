import json
p=r"C:\Users\Songyuan\uuv_simulator\artifacts\twin_axial_g12_matrix\python_20261110_01\matrix.json"
d=json.load(open(p))
for k,v in d["groups"].items():
    print(k, v)
    break
print("--- one run ---")
k=next(iter(d["runs"])); print(k, d["runs"][k])
