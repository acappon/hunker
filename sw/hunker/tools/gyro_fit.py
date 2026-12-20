#!/usr/bin/env python3
"""Fit a 3x3 gyro correction matrix from a raw IMU recording (tools/imu_record.py).

The recording is split into still periods and moves. For each move, the accelerometer gives
"up" (in the IMU frame) just before and just after. Propagating the before-up with the
corrected gyro  w' = M @ (w - bias)  should land on the after-up. M (9 numbers) is fitted by
least squares over all moves (Gauss-Newton with numeric derivatives); the gyro bias comes
from the still periods.

Usage: python3 -I gyro_fit.py recording.csv
"""
import csv
import math
import sys

STILL_RATE = math.radians(4.0)   # |gyro - bias| below this = (hand-)still
STILL_MIN = 0.7                  # s of stillness needed on each side of a move
FIT_ACCEL_OFFSETS = False       # 6 poses can't pin offsets down (overfits)
EDGE = 0.5                       # s averaged for the accel "up" at each end


def load(path):
    rows = []
    with open(path) as f:
        r = csv.reader(f)
        next(r)
        for x in r:
            rows.append([float(v) for v in x])
    return rows


def norm(v):
    n = math.sqrt(sum(c * c for c in v))
    return [c / n for c in v]


def matvec(M, v):
    return [sum(M[i][j] * v[j] for j in range(3)) for i in range(3)]


def propagate(u, gyro, dts, M, bias):
    u = list(u)
    for w, dt in zip(gyro, dts):
        wc = matvec(M, [w[k] - bias[k] for k in range(3)])
        c = [u[1] * wc[2] - u[2] * wc[1], u[2] * wc[0] - u[0] * wc[2], u[0] * wc[1] - u[1] * wc[0]]
        u = norm([u[k] + c[k] * dt for k in range(3)])
    return u


def angle_deg(a, b):
    return math.degrees(math.acos(max(-1.0, min(1.0, sum(x * y for x, y in zip(a, b))))))


def main():
    rows = load(sys.argv[1])
    t = [r[0] for r in rows]
    g = [r[1:4] for r in rows]
    a = [r[4:7] for r in rows]

    # Bias: median-ish of samples with small rate, first pass with zero bias.
    quiet = [w for w in g if math.sqrt(sum(c * c for c in w)) < STILL_RATE]
    bias = [sum(w[k] for w in quiet) / len(quiet) for k in range(3)]
    print("samples %d, %.0f s; gyro bias %s deg/s (from %d still samples)"
          % (len(rows), t[-1] - t[0], ["%.3f" % math.degrees(b) for b in bias], len(quiet)))

    still = [math.sqrt(sum((w[k] - bias[k]) ** 2 for k in range(3))) < STILL_RATE for w in g]

    # Accelerometer calibration: per-axis scale s and offset o so |(a - o) * s| = 9.81 in
    # every still pose. Poses = 0.5 s averages of still samples.
    poses = []
    k = 0
    while k < len(rows):
        if still[k]:
            j = k
            while j < len(rows) and still[j] and t[j] - t[k] < 0.5:
                j += 1
            if t[j - 1] - t[k] >= 0.45:
                poses.append([sum(a[m][c] for m in range(k, j)) / (j - k) for c in range(3)])
            k = j
        else:
            k += 1
    # bin poses by direction so the many kickstand poses don't dominate
    bins = {}
    for pz in poses:
        d = norm(pz)
        key = tuple(round(c * 6) for c in d)
        bins.setdefault(key, []).append(pz)
    reps = [[sum(p[c] for p in v) / len(v) for c in range(3)] for v in bins.values()]
    print("accel poses: %d still windows, %d distinct directions" % (len(poses), len(reps)))
    par = [1.0 / 1.3, 1.0 / 1.3, 1.0 / 1.3, 0.0, 0.0, 0.0]
    def ares(par):
        return [math.sqrt(sum(((p[c] - par[3 + c]) * par[c]) ** 2 for c in range(3))) - 9.81 for p in reps]
    for it in range(30):
        r0 = ares(par)
        J = []
        for q in range(6):
            pp = par[:]
            pp[q] += 1e-5
            J.append([(x - y) / 1e-5 for x, y in zip(ares(pp), r0)])
        A = [[sum(J[i][m] * J[j][m] for m in range(len(r0))) + (1e-3 if i == j else 0) for j in range(6)] for i in range(6)]
        bb = [-sum(J[i][m] * r0[m] for m in range(len(r0))) for i in range(6)]
        Mx = [A[i] + [bb[i]] for i in range(6)]
        for c in range(6):
            piv = max(range(c, 6), key=lambda rr: abs(Mx[rr][c]))
            Mx[c], Mx[piv] = Mx[piv], Mx[c]
            for rr in range(6):
                if rr != c:
                    f = Mx[rr][c] / Mx[c][c]
                    for cc in range(c, 7):
                        Mx[rr][cc] -= f * Mx[c][cc]
        dx = [Mx[i][6] / Mx[i][i] for i in range(6)]
        if not FIT_ACCEL_OFFSETS:
            dx[3] = dx[4] = dx[5] = 0.0
        par = [x + d for x, d in zip(par, dx)]
    r = ares(par)
    print("accel: reads x%.3f y%.3f z%.3f, offsets %.2f %.2f %.2f m/s2; |a| error after: rms %.3f max %.3f"
          % (1 / par[0], 1 / par[1], 1 / par[2], par[3], par[4], par[5],
             math.sqrt(sum(x * x for x in r) / len(r)), max(abs(x) for x in r)))
    a = [[(v[c] - par[3 + c]) * par[c] for c in range(3)] for v in a]

    # Segment into still runs.
    runs = []
    i = 0
    while i < len(rows):
        if still[i]:
            j = i
            while j < len(rows) and still[j]:
                j += 1
            if t[j - 1] - t[i] >= STILL_MIN:
                runs.append((i, j))
            i = j
        else:
            i += 1

    moves = []
    for (s0, e0), (s1, e1) in zip(runs, runs[1:]):
        def up_avg(lo, hi):
            v = [0.0, 0.0, 0.0]
            n = 0
            for k in range(lo, hi):
                for c in range(3):
                    v[c] += a[k][c]
                n += 1
            return norm(v)
        # accel up averaged over the last EDGE s before and the first EDGE s after
        lo0 = e0 - 1
        while lo0 > s0 and t[e0 - 1] - t[lo0] < EDGE:
            lo0 -= 1
        hi1 = s1 + 1
        while hi1 < e1 and t[hi1] - t[s1] < EDGE:
            hi1 += 1
        up0 = up_avg(lo0, e0)
        up1 = up_avg(s1, hi1)
        gyro = g[e0:s1]
        dts = [min(max(t[k + 1] - t[k], 0.0), 0.02) for k in range(e0, s1)]
        rot = sum(math.sqrt(sum((w[c] - bias[c]) ** 2 for c in range(3))) * dt for w, dt in zip(gyro, dts))
        if math.degrees(rot) < 10:
            continue
        moves.append((up0, up1, gyro, dts, math.degrees(rot), t[e0] - t[0]))

    I = [[1.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0]]

    def residuals(M):
        res = []
        for up0, up1, gyro, dts, _, _ in moves:
            p = propagate(up0, gyro, dts, M, bias)
            res += [p[k] - up1[k] for k in range(3)]
        return res

    def report(M, label):
        errs = []
        for up0, up1, gyro, dts, rot, tt in moves:
            p = propagate(up0, gyro, dts, M, bias)
            errs.append(angle_deg(p, up1))
        print("%s: mean error %.2f deg, max %.2f deg over %d moves" % (label, sum(errs) / len(errs), max(errs), len(errs)))
        return errs

    print("%d moves found" % len(moves))
    import os
    holdout = os.environ.get("HOLDOUT")   # "even" or "odd": fit on the other half, report both
    all_moves = moves
    if holdout:
        keep = 1 if holdout == "even" else 0
        test_moves = [m for i, m in enumerate(all_moves) if i % 2 != keep]
        moves = [m for i, m in enumerate(all_moves) if i % 2 == keep]
        print("fitting on %d moves, testing on %d held-out moves" % (len(moves), len(test_moves)))
    e_before = report(I, "uncorrected")

    M = [row[:] for row in I]
    for it in range(8):
        r0 = residuals(M)
        J = []
        h = 1e-4
        for p in range(9):
            Mp = [row[:] for row in M]
            Mp[p // 3][p % 3] += h
            rp = residuals(Mp)
            J.append([(x - y) / h for x, y in zip(rp, r0)])
        # normal equations (9x9) with a little damping
        A = [[sum(J[i][k] * J[j][k] for k in range(len(r0))) + (1e-6 if i == j else 0) for j in range(9)] for i in range(9)]
        b = [-sum(J[i][k] * r0[k] for k in range(len(r0))) for i in range(9)]
        # solve
        n = 9
        Mx = [A[i] + [b[i]] for i in range(n)]
        for c in range(n):
            piv = max(range(c, n), key=lambda rr: abs(Mx[rr][c]))
            Mx[c], Mx[piv] = Mx[piv], Mx[c]
            for rr in range(n):
                if rr != c:
                    f = Mx[rr][c] / Mx[c][c]
                    for cc in range(c, n + 1):
                        Mx[rr][cc] -= f * Mx[c][cc]
        dx = [Mx[i][n] / Mx[i][i] for i in range(n)]
        for p in range(9):
            M[p // 3][p % 3] += dx[p]
        if max(abs(x) for x in dx) < 1e-6:
            break

    e_after = report(M, "corrected  ")
    if holdout:
        moves = test_moves
        report([[1.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0]], "HELD-OUT uncorrected")
        report(M, "HELD-OUT corrected  ")
        moves = all_moves
        e_before = report([[1.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0]], "all uncorrected")
        e_after = report(M, "all corrected  ")
    print("\nper move (time s, rotation deg): error before -> after")
    for (up0, up1, gyro, dts, rot, tt), eb, ea in zip(moves, e_before, e_after):
        print("  t=%6.1f rot %6.1f: %5.2f -> %5.2f" % (tt, rot, eb, ea))
    print("\nM =")
    for row in M:
        print("  [%+.5f, %+.5f, %+.5f]" % tuple(row))


if __name__ == "__main__":
    main()
