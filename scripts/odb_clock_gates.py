"""
Reconnect clock gates that OpenROAD's clock tree synthesis left without a clock.

OpenROAD dcf36133 (LibreLane 3.1.0.dev4) drops one of the 82 clock gate and SRAM
sinks of net clk in some placements: its CLK pin ends up on no net, the word or
register behind it can never be written, and nothing reports it until the
disconnected-pin check after detailed routing. The tool's clustering settings
do not change it. Each lost gate is put on the clock branch of the nearest gate.

Fails if any other standard-cell input or an SRAM clock is open, or if a gate's clock is not
driven by a clock tree buffer.
"""
import sys

import click
from reader import click_odb


def center(inst):
    b = inst.getBBox()
    return (b.xMin() + b.xMax()) // 2, (b.yMin() + b.yMax()) // 2


@click.command()
@click.option("--gate-prefix", required=True, help="master name prefix of the clock gates")
@click.option("--clock-pin", required=True)
@click_odb
def main(reader, gate_prefix, clock_pin):
    insts = [i for i in reader.block.getInsts() if not i.getMaster().isBlock()]
    gates = [i for i in insts if i.getMaster().getName().startswith(gate_prefix)]
    good = [g for g in gates if g.findITerm(clock_pin).getNet() is not None]
    lost = [g for g in gates if g.findITerm(clock_pin).getNet() is None]
    for g in lost:
        x, y = center(g)
        dist = lambda o: abs(center(o)[0] - x) + abs(center(o)[1] - y)  # noqa: E731
        near = min(good, key=dist)
        net = near.findITerm(clock_pin).getNet()
        g.findITerm(clock_pin).connect(net)
        print(f"[INFO] {g.getName()}/{clock_pin} was open: connected to {net.getName()} "
              f"of {near.getName()}, {dist(near) / reader.dbunits:.1f} um away")
    bad = 0
    for g in gates:
        net = g.findITerm(clock_pin).getNet()
        drv = net.getFirstOutput()
        if drv is None or not drv.getInst().getName().startswith(("clkbuf", "delaybuf")):
            print(f"[ERROR] {g.getName()}/{clock_pin} on {net.getName()} is not driven by a clock tree buffer")
            bad += 1
    for i in insts:
        for t in i.getITerms():
            if t.isInputSignal() and t.getNet() is None:
                print(f"[ERROR] open input {i.getName()}/{t.getMTerm().getName()}")
                bad += 1
    for i in reader.block.getInsts():
        for t in i.getITerms():
            if i.getMaster().isBlock() and t.getMTerm().getName().endswith("CLK") and "BIST" not in t.getMTerm().getName() and t.getNet() is None:
                print(f"[ERROR] open macro clock {i.getName()}/{t.getMTerm().getName()}")
                bad += 1
    print(f"[INFO] {len(gates)} clock gates, {len(lost)} reconnected, {bad} errors")
    if bad:
        sys.exit(1)


if __name__ == "__main__":
    main()
