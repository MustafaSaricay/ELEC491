import pickle, sys, re, subprocess, os
from render import render

def square(svg):
    m = re.search(r'width="(\d+)" height="(\d+)" viewBox="0 0 (\d+) (\d+)"', svg)
    w, h = int(m.group(1)), int(m.group(2)); s = max(w, h)
    return svg.replace(m.group(0), f'width="{s}" height="{s}" viewBox="0 0 {s} {s}"', 1)

def topng(svg_text, name, size=1600):
    os.makedirs("png", exist_ok=True)
    p = f"png/{name}.svg"
    open(p, "w").write(square(svg_text))
    subprocess.run(["qlmanage", "-t", "-s", str(size), "-o", "png", p], capture_output=True)
    return p + ".png"

if __name__ == "__main__":
    b = pickle.load(open(f"best_{sys.argv[1]}.pkl","rb"))
    print(topng(render(b, "preview", [], [], [("#4d9de0","top copper")]), "prev_" + sys.argv[1]))
