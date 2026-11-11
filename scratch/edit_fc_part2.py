P = "src/full_check.py"
s = open(P).read()
marker = "    # ------------------------------------------------------------------ the check\n"
assert s.count(marker) == 1
head = s[: s.index(marker)]
tail = open("scratch/fc_tail_new.py").read()
open(P, "w").write(head + tail)
print("part2 ok")
