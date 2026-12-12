# Aim Table Values

All 12 aim table rows recorded 2026-12-04 (same as `TeamCode/src/main/assets/aimtable-backup.csv`, the only table the robot uses; edit it and redeploy). x, y, heading converted 2026-12-05 to the corrected start heading (90, was 180). No code here: fill in the Limelight table, then tell Claude to sync it into `src/main/assets/aimtable-backup.csv`.

- **x, y, heading:** robot pose from the Pinpoint odometry pods when the shot scored. Inches and degrees, red-alliance frame.
- **Turret:** turret angle the shot needed, relative to robot front. 0 = straight ahead, + = left.
- **Hood:** degrees, 30 to 60.
- **Velocity:** actual flywheel speed (ticks/s) that scored.
- **Limelight:** run "TeleOp Aim Table", read the `Tag` lines: `tx` -> tagTx, `x` -> camX, `z` -> camZ (skip y). Leave a cell blank if that tag shows "not seen".

## Odometry and required aim

| Row | x (in) | y (in) | Heading (deg) | Turret (deg) | Hood (deg) | Velocity (ticks/s) |
|-----|--------|--------|---------------|--------------|------------|--------------------|
| 1 | 13.99 | 10.91 | 90.13 | -44.85 | 50 | 1940 |
| 2 | 37.90 | 10.37 | 90.15 | -27.07 | 45 | 1920 |
| 3 | 62.07 | 10.37 | 89.66 | -1.14 | 45 | 1880 |
| 4 | 85.32 | 11.00 | 90.68 | 23.44 | 45 | 1900 |
| 5 | 109.78 | 9.80 | 90.07 | 43.04 | 45 | 1980 |
| 6 | 133.86 | 9.78 | 88.31 | 55.22 | 45 | 2080 |
| 7 | 13.99 | 25.10 | 90.11 | -57.72 | 46 | 1940 |
| 8 | 37.89 | 24.98 | 89.45 | -32.19 | 33 | 1900 |
| 9 | 61.95 | 24.28 | 89.82 | 2.46 | 31 | 1820 |
| 10 | 86.07 | 24.11 | 89.25 | 37.84 | 31 | 1840 |
| 11 | 109.86 | 23.04 | 89.37 | 54.73 | 35 | 1980 |
| 12 | 133.12 | 22.68 | 90.66 | 65.48 | 40 | 2040 |

## Limelight data (fill in)

Tag 1 = tag 32 on red / 40 on blue (red: NOT the nectar side). Tag 2 = tag 35 on red / 43 on blue (red: nectar side). Fill whichever tag the camera sees at that spot; leave the other blank. Rows match the table above.

Tag 2 (35) is on the FAR red goal. Its columns are NOT needed: the far goal is the near one reflected across y = 72, so the camera reads tag 35 against the Tag 1 data (camX and tx negated). Tag 1 data is synced into the backup.

All 12 rows need camera data: they are all on the y < 72 half and aim at the same red goal. Only past y = 72 does TeleOp Aim Table switch to our other red goal on the hive's far face (aim from these rows with the pose reflected across y = 72, turret negated).

| Row | x (in) | y (in) | Tag 1 camX | Tag 1 camZ | Tag 1 tagTx | Tag 2 camX | Tag 2 camZ | Tag 2 tagTx |
|-----|--------|--------|------------|------------|-------------|------------|------------|-------------|
| 1 | 13.99 | 10.91 | -44        | -55.5      | 1.2         |  |  |  |
| 2 | 37.90 | 10.37 | -20.5      | -54.5      | -1.1        |  |  |  |
| 3 | 62.07 | 10.37 | 0.8        | -53.6      | -5.29       |  |  |  |
| 4 | 85.32 | 11.00 | 23.2       | -54        | -2.34       |  |  |  |
| 5 | 109.78 | 9.80 |            |            |             |  |  |  |
| 6 | 133.86 | 9.78 |            |            |             |  |  |  |
| 7 | 13.99 | 25.10 | -42.8      | -50.3      | -2.79       |  |  |  |
| 8 | 37.89 | 24.98 | -20.5      | -48.1      | -1.46       |  |  |  |
| 9 | 61.95 | 24.28 | -4         | -47.2      | -2.42       |  |  |  |
| 10 | 86.07 | 24.11 | 22         | -48        | -1.2        |  |  |  |
| 11 | 109.86 | 23.04 |            |            |             |  |  |  |
| 12 | 133.12 | 22.68 |            |            |             |  |  |  |
