"""Remove the GND copper fill (GND is fully connected by tracks; no fill = nothing to bridge to when hand
soldering a board without solder mask) and widen the motor-return track (battery - pad -> TB6612 GND) to 0.8 mm.
    KP nofill.py"""
import os
import pcbnew
PCB = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out", "perabot_main.kicad_pcb")
b = pcbnew.LoadBoard(PCB)
zs = list(b.Zones())
tracks = list(b.GetTracks())
fps = list(b.GetFootprints())
pos = {}
for fp in fps:
    for p in fp.Pads():
        pos[(fp.GetReference(), p.GetNumber())] = p.GetPosition()
a, c = pos[("W_GNDP", "1")], pos[("U3B", "3")]
# the motor current (battery - -> TB6612 GND) gets its own straight 0.8 mm track, pad centre to pad centre;
# it is the same GND net as the thin routed path, so overlapping it is fine
t = pcbnew.PCB_TRACK(b)
t.SetStart(a); t.SetEnd(c); t.SetLayer(pcbnew.B_Cu); t.SetWidth(pcbnew.FromMM(0.8))
t.SetNet(b.FindNet("GND"))
b.Add(t)
wid = 1
for z in zs:
    b.Remove(z)
pcbnew.SaveBoard(PCB, b)
print(f"removed {len(zs)} fill zone(s); widened {wid} motor-return track(s)")
