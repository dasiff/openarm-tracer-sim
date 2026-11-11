import csv, sys
import numpy as np
rows = list(csv.DictReader(open(sys.argv[1])))
C = [r for r in rows if "PICK: CLOSE" in r["phase"]]
if not C:
    print("no CLOSE rows"); sys.exit()
F = lambda r, c: float(r[c])
a, b = C[0], C[-1]
print(f"CLOSE t {F(a,'t'):.2f}-{F(b,'t'):.2f} s, {len(C)} rows")
pad0 = np.array([F(a, "pad_x"), F(a, "pad_y"), F(a, "pad_z")]); bx0 = np.array([F(a, "beaker_x"), F(a, "beaker_y"), F(a, "beaker_z")])
pad1 = np.array([F(b, "pad_x"), F(b, "pad_y"), F(b, "pad_z")]); bx1 = np.array([F(b, "beaker_x"), F(b, "beaker_y"), F(b, "beaker_z")])
d0 = (pad0 - bx0) * 1000
print(f"pad minus beaker centre at CLOSE start (mm): dx {d0[0]:+.1f}, dy {d0[1]:+.1f}, dz {d0[2]:+.1f} (the grasp: pad on the beaker axis at 0.5 H = +52.5 mm above base)")
print(f"beaker start {np.round(bx0,4).tolist()} tilt {F(a,'tilt_deg'):.2f} deg; end {np.round(bx1,4).tolist()} tilt {F(b,'tilt_deg'):.2f} deg; moved {1000*np.linalg.norm(bx1-bx0):.1f} mm")
print(f"finger1 start {1000*F(a,'finger1_m'):.1f} mm end {1000*F(b,'finger1_m'):.1f} mm; finger2 start {1000*F(a,'finger2_m'):.1f} end {1000*F(b,'finger2_m'):.1f}")
print(f"gripper ctrl start {F(a,'gripper_ctrl'):.4f} end {F(b,'gripper_ctrl'):.4f}; actuator force start {F(a,'gripper_actuator_force_N'):.2f} end {F(b,'gripper_actuator_force_N'):.2f} N; applied gripper {1000*F(a,'applied_gripper_m'):.1f}->{1000*F(b,'applied_gripper_m'):.1f} mm; applied grip force cap {F(a,'applied_gripper_force_N'):.1f}->{F(b,'applied_gripper_force_N'):.1f} N")
for k in (0, len(C)//5, 2*len(C)//5, 3*len(C)//5, 4*len(C)//5, len(C)-1):
    r = C[k]
    print(f"  t {F(r,'t'):6.2f} f1 {1000*F(r,'finger1_m'):5.1f} f2 {1000*F(r,'finger2_m'):5.1f} ctrl {F(r,'gripper_ctrl'):7.4f} act_F {F(r,'gripper_actuator_force_N'):7.2f} | F_beaker {F(r,'f_beaker_N'):6.2f} F_hotplate {F(r,'f_hotplate_N'):5.2f} F_bench {F(r,'f_bench_N'):5.2f} F_other {F(r,'f_other_N'):5.2f} | beaker z {F(r,'beaker_z'):.4f} tilt {F(r,'tilt_deg'):.2f}")
print(f"max finger-beaker force {max(F(r,'f_beaker_N') for r in C):.2f} N; max other {max(F(r,'f_other_N') for r in C):.2f} N; max hotplate {max(F(r,'f_hotplate_N') for r in C):.2f}; max bench {max(F(r,'f_bench_N') for r in C):.2f}")
pre = [r for r in rows if F(r,'t') < F(a,'t') and F(r,'t') > F(a,'t') - 1.0]
if pre:
    d = np.array([[F(r,'pad_x')-F(r,'beaker_x'), F(r,'pad_y')-F(r,'beaker_y'), F(r,'pad_z')-F(r,'beaker_z')] for r in pre]) * 1000
    print(f"1 s before CLOSE: pad minus beaker mean (mm) {np.round(d.mean(axis=0),1).tolist()}")
