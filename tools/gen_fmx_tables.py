# SPDX-License-Identifier: GPL-3.0-only
# FRACTURE FM-X: 2026 LCF Industries
# FM-X DIST tables (dm_fmx.c): per algorithm and drive level, the shaper's gain A (Q12) and the clean signal's B (Q12):
#   out = (A * shape(G * x) + B * x) >> 12
# chosen so that a full-scale sine keeps at least its fundamental (a folder's fundamental passes through zero and turns
# negative as the drive rises: B adds back what the shaper took) and its clean RMS.
import math
N = 16
XOV_T = 9830
def shape(a, u):
    s = -1 if u < 0 else 1; u = abs(u)
    if a == 0:
        if u >= 32768: return s * 32767
        u2 = (u * u) >> 15; u3 = (u2 * u) >> 15
        return s * ((3 * u) // 2 - u3 // 2)
    if a == 1: return s * min(32767, u)
    if a == 2: return s * min(32767, max(u - XOV_T, 0))
    w = (u + 32768) & 0x1FFFF
    return s * min(32767, 32768 - abs(w - 65536))
gain = [round(256 * 2 ** (l / 4)) for l in range(N)]
M = 4096
X = [int(round(32767 * math.sin(2 * math.pi * i / M))) for i in range(M)]
S = [math.sin(2 * math.pi * i / M) for i in range(M)]
A, B = [], []
for a in range(4):
    ra, rb = [], []
    for g in gain:
        y = [shape(a, (x * g) >> 8) / 32767 for x in X]
        f = 2 / M * sum(yi * si for yi, si in zip(y, S))      # the shaper's fundamental (sine in, amplitude 1)
        r = max(0.0, 1 - f)                                    # the clean share that restores it (never taken away)
        z = [yi + r * si for yi, si in zip(y, S)]
        n = math.sqrt(0.5) / math.sqrt(sum(zi * zi for zi in z) / M)
        ra.append(round(4096 * n)); rb.append(round(4096 * n * r))
    A.append(ra); B.append(rb)
print("gain", gain)
print("A"); [print(r) for r in A]
print("B"); [print(r) for r in B]
for a in range(4):
    out=[]
    for l,g in enumerate(gain):
        z=[(A[a][l]*shape(a,(x*g)>>8)+B[a][l]*x)/4096/32767 for x in X]
        out.append((round(2/M*sum(zi*si for zi,si in zip(z,S)),2), round(max(abs(v) for v in z),2)))
    print(a, out)
