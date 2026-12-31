"""
Remove the pointless buffer chains OpenROAD's timing repair can leave behind.

repair_timing -setup (OpenROAD dcf36133, LibreLane 3.1.0.dev4) sometimes puts
dozens of small rebuffer* cells in series between two cells that sit next to
each other: up to 49 buffers and 800 um of wire for a gap of 40 um, several ns
on a critical path. Later repair steps do not undo them.

A run is removed only if every buffer in it is a rebuffer* cell that drives
nothing but the next one, it has at least --min-length buffers, and it walks
more than --detour times the straight distance to its farthest load. Runs that
cover real distance stay. The loads move to the net that drove the first buffer.
"""
import click
from reader import click_odb


def center(inst):
    b = inst.getBBox()
    return (b.xMin() + b.xMax()) // 2, (b.yMin() + b.yMax()) // 2


def dist(a, b):
    (x, y), (u, v) = center(a), center(b)
    return abs(x - u) + abs(y - v)


@click.command()
@click.option("--buffer-prefix", required=True, help="master name prefix of the buffers")
@click.option("--min-length", type=int, default=3)
@click.option("--detour", type=float, default=1.5)
@click_odb
def main(reader, buffer_prefix, min_length, detour):
    bufs = {}
    for i in reader.block.getInsts():
        if i.getName().startswith("rebuffer") and i.getMaster().getName().startswith(buffer_prefix):
            a, x = i.findITerm("A").getNet(), i.findITerm("X").getNet()
            if a is not None and x is not None:
                bufs[i.getName()] = (i, a, x)

    def following(name):
        inst, _, out = bufs[name]
        loads = [t for t in out.getITerms() if t.getInst().getName() != name]
        if len(loads) == 1 and not out.getBTerms() and loads[0].getInst().getName() in bufs:
            return loads[0].getInst().getName()
        return None

    follow = {n: following(n) for n in bufs}
    second = set(follow.values())
    removed = runs = 0
    for head in sorted(bufs):
        if head in second:
            continue
        run = [head]
        while follow[run[-1]]:
            run.append(follow[run[-1]])
        source, out = bufs[head][1], bufs[run[-1]][2]
        driver = source.getFirstOutput()
        loads = [t for t in out.getITerms() if t.getInst().getName() != run[-1]]
        if len(run) < min_length or driver is None or out.getBTerms() or not loads:
            continue
        cells = [driver.getInst()] + [bufs[n][0] for n in run]
        walked = sum(dist(a, b) for a, b in zip(cells, cells[1:])) + max(dist(cells[-1], t.getInst()) for t in loads)
        straight = max(dist(cells[0], t.getInst()) for t in loads)
        if walked <= detour * straight:
            continue
        nets = [bufs[n][2] for n in run]
        for t in loads:
            t.disconnect()
            t.connect(source)
        for inst in cells[1:]:
            type(inst).destroy(inst)
        for net in nets:
            type(net).destroy(net)
        runs, removed = runs + 1, removed + len(run)
        print(f"[INFO] removed {len(run)} buffers {run[0]}..{run[-1]} on {source.getName()}: "
              f"{walked / reader.dbunits:.0f} um walked for {straight / reader.dbunits:.0f} um")
    print(f"[INFO] {runs} buffer chains, {removed} buffers removed")


if __name__ == "__main__":
    main()
