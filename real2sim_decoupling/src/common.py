from pathlib import Path
import csv, json
import numpy as np

O = Path(__file__).resolve().parents[1]
D, Q = O / "data", O / "audit"
for folder in (D, Q):
    folder.mkdir(exist_ok=True)

def read(p):
    with p.open(encoding='utf-8',newline='') as f:return list(csv.DictReader(f))
def write(p,data):
    with p.open('w',encoding='utf-8',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(data[0]));w.writeheader();w.writerows(data)
def save(p,x):p.write_text(json.dumps(x,indent=2,ensure_ascii=False,allow_nan=False)+'\n',encoding='utf8')
def col(rows,k):return np.array([float(r[k]) for r in rows])
def near(a,b,tol=1e-6):assert abs(float(a)-float(b))<tol,(a,b)
