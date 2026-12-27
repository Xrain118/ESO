"""Extra cases for the private C2-I replay runner. No publishers on import."""


def establish(run, check):
    # Try fresh data with no synchronization, then only one exchange. Neither
    # should seed the watermarks or make the cold-stale test trivially pass.
    for label, mode in (("no_sync", "off"), ("one_sync", "once")):
        rows = run(label, .24, sync=mode)
        check(all(not r[7] and not r[8] and r[9] & 64 and not any(r[12:20]) for r in rows),
              label + " admitted data before time was trusted")
    rows = run("second_sync", .18, skip=range(8), sync="once")
    check(not rows[-1][9] & 64 and not rows[-1][8], "Missing trusted clock before cold replay")


def exercise(names, run, healthy, check, us):
    for j, name in enumerate(names):
        # A future message must neither poison the high-water mark nor get
        # accepted as a new VehicleStatus epoch. Recovery uses smaller stamps.
        prev = healthy("pre_future_" + name, .18)
        stamp = us() + 7_000_000
        rows = run("future_" + name, .18, skip=(j,), special=(j, stamp, False))
        check(len(rows) >= 6 and all(x[12+j] != stamp and x[10] == prev[10] for x in rows)
              and all(not x[7] and (x[9] & 64) and not x[8] & (1 << j) for x in rows[-4:]),
              "Future stamp admitted: " + name)
        good = healthy("recover_future_" + name, .2)
        check(prev[12+j] < good[12+j] < stamp, "Future high-water poisoning: " + name)

    # Stop all channels long enough to inject strictly advancing but old samples.
    # Use new publication stamps on the five sampled streams.
    healthy("before_all_gap")
    # Last 100 Hz samples can be in flight at the final 50 Hz status.
    # Compare against the drained, stable pre-injection echo.
    gap = run("all_gap", 1.15, skip=range(8))
    prev = gap[-1]
    check(all(x[12:20] == prev[12:20] and not x[8] and x[9] == 62 for x in gap[-5:]),
          "No stable baseline after draining input queues")
    rows = run("advancing_old", .24, offset_us=-950000, new_publication=True)
    check(all(not x[7] and not x[8] and x[12:20] == prev[12:20] and
              x[10] == prev[10] for x in rows) and rows[-1][9] & 64,
          "Old samples after gap replaced the last accepted inputs")
    prev = healthy("recover_all")
    rows = run("stale_vehicle_rollback", .18, skip=(3,), special=(3, us()-7_000_000, False))
    check(all(x[15] == prev[15] and x[10] == prev[10] for x in rows) and
          all(not x[7] and x[9] & 64 and x[9] & 16 for x in rows[-4:]),
          "Old VehicleStatus started a false epoch")
    healthy("recover_status")

    # A 180 ms old allocator must not receive a new 250 ms lease.
    run("before_late", .36, skip=(4,))
    stamp = us() - 180000
    rows = run("late_inside_limit", .21, skip=(4,), special=(4, stamp, False))
    check(any(x[16] == stamp and x[7] for x in rows) and
          all(x[16] == stamp and not x[7] and x[9] & 32 and not x[8] & 16 for x in rows[-4:]),
          "Incorrect residual source lifetime")
    healthy("after_late")

    # Supply mixed/invalid time evidence while the data remain fresh.
    for defect in ("mavlink", "bad_rtt", "bad_offset", "stale_sync", "off"):
        prev = healthy("pre_" + defect, .14)
        rows = run("lost_" + defect, 2.74 if defect == "off" else .18, sync=defect)
        check(all(not x[7] and not x[8] and x[9] & 64 and not any(x[12:20]) for x in rows[-4:])
              and rows[-1][10] == prev[10]+1, "Did not revoke trust: " + defect)
        first = run("reacquire_one_" + defect, .18, sync="once")
        check(all(not x[7] and not x[8] and x[9] & 64 for x in first), "Early reacquisition")
        if defect == "mavlink":
            # Only 360 ms since loss: still inside the 750 ms status timeout.
            run("reacquire_two_no_status", .12, skip=(3,), sync="once")
            check(0 < us() - prev[15] < 690000, "Old queue control is outside its budget")
            replay = run("pre_epoch_status", .12, skip=(3,), special=(3, prev[15], False), sync="off")
            check(all(not x[7] and x[15] == 0 and x[9] & 64 for x in replay[-3:]),
                  "Reacquisition resurrected a pre-loss status")
        else:
            run("reacquire_two_" + defect, .18, sync="once")
        healthy("recovered_" + defect)
    good = healthy("healthy_control", 2.2)
    check(good[8] == 255, "Final control not fresh")
