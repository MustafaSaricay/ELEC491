import pickle
import random
import sys
import time

import boards

CLASS_RANK = {"big": 0, "coil": 1, "sig": 2, "pwr": 3, "thin": 3}


def order_default(b):
    ids = [i for i, n in enumerate(b.nets) if len(n["pins"]) >= 2]
    return sorted(ids, key=lambda i: (CLASS_RANK[b.nets[i]["cls"]], len(b.nets[i]["pins"])))


def attempt(make, order):
    b = make()
    fails = []
    for nid in order:
        if not b.route_net(nid):
            fails.append(b.nets[nid]["name"])
    length = sum(len(p[1]) for p in b.paths)
    score = (len(fails) * 1000 + len(b.jumpers) * 50 + len(b.vias) * (0 if b.mode == "1L" else 2) + length / 100)
    return score, b, fails


def main(which, tries, seed=1):
    make = boards.board_1l if which == "1L" else boards.board_2l
    base = order_default(make())
    rnd = random.Random(seed)
    best = None
    for t in range(tries):
        order = list(base)
        if t:
            # shuffle inside classes, and sometimes promote one net
            groups = {}
            b0 = make()
            for i in order:
                groups.setdefault(CLASS_RANK[b0.nets[i]["cls"]], []).append(i)
            order = []
            ranks = sorted(groups)
            if rnd.random() < 0.5:
                ranks = [3] + [k for k in ranks if k != 3]   # power nets first
            for k in ranks:
                g = groups[k]
                rnd.shuffle(g)
                order += g
            if rnd.random() < 0.5:
                i = rnd.randrange(len(order))
                order.insert(0, order.pop(i))
        boards.FLIP = set(n for n in boards.FLIPPABLE if t and rnd.random() < 0.5)
        flips = set(boards.FLIP)
        t0 = time.time()
        score, b, fails = attempt(make, order)
        names = [b.nets[i]["name"] for i in order]
        print(f"try {t}: score {score:.1f} jumpers {len(b.jumpers)} vias {len(b.vias)} fails {fails} "
              f"({time.time() - t0:.1f}s)", flush=True)
        b.flips = flips
        if best is None or score < best[0]:
            best = (score, b, names)
    score, b, names = best
    jn = [b.nets[n]["name"] for n, _ in b.jumpers]
    print("best", score, "jumper nets", jn, "flips", sorted(b.flips), "failed", getattr(b, "failed", []))
    print("order", names)
    with open(f"best_{which}.pkl", "wb") as f:
        pickle.dump(b, f)


if __name__ == "__main__":
    main(sys.argv[1], int(sys.argv[2]), int(sys.argv[3]) if len(sys.argv) > 3 else 1)
